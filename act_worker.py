"""Run LeRobot ACT inference in the existing training Python environment."""

import argparse
from contextlib import redirect_stdout
import json
import os
from pathlib import Path
import sys
import traceback


SHAPE = (3, 480, 640)
ACT_FPS = 25
IMAGE = "observation.images.wrist"
STATE = "observation.state"
IMAGE_BYTES = SHAPE[0] * SHAPE[1] * SHAPE[2]


def checkpoint_folder(folder):
    if not folder.is_dir():
        raise ValueError(f"ACT model folder does not exist: {folder}")
    nested = folder / "pretrained_model"
    if not (folder / "config.json").is_file() and nested.is_dir():
        folder = nested
    required = {"config.json", "model.safetensors", "policy_preprocessor.json", "policy_postprocessor.json"}
    for name in ("policy_preprocessor.json", "policy_postprocessor.json"):
        if (folder / name).is_file():
            for step in json.loads((folder / name).read_text(encoding="utf-8"))["steps"]:
                state_file = step.get("state_file")
                if state_file:
                    if Path(state_file).name != state_file:
                        raise ValueError(f"Invalid processor state filename: {state_file}")
                    required.add(state_file)
    missing = sorted(name for name in required if not (folder / name).is_file())
    if missing:
        raise ValueError(f"Incomplete ACT checkpoint {folder}; missing: {', '.join(missing)}")
    config = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    expected_inputs = {STATE: (6,), IMAGE: SHAPE}
    for features, expected in (("input_features", expected_inputs), ("output_features", {"action": (6,)})):
        if {key: tuple(feature["shape"]) for key, feature in config[features].items()} != expected:
            raise ValueError(f"Unsupported ACT {features} in {folder}: {config[features]}")
    if config.get("type") != "act":
        raise ValueError(f"Checkpoint policy type must be act: {folder}")
    return folder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkpoint", type=Path)
    parser.add_argument("--device", choices=("cuda", "cpu"), default="cuda")
    parser.add_argument("--chunk-steps", type=int, default=5)
    parser.add_argument("--temporal-ensemble", type=float)
    args = parser.parse_args()
    channel = sys.stdout
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["HF_HUB_DISABLE_TELEMETRY"] = "1"

    def send(**payload):
        print(json.dumps(payload, allow_nan=False), file=channel, flush=True)

    try:
        with redirect_stdout(sys.stderr):
            import numpy as np
            import torch
            from lerobot.policies.act.modeling_act import ACTPolicy
            from lerobot.policies.factory import make_pre_post_processors

            folder = checkpoint_folder(args.checkpoint)
            torch.set_num_threads(min(4, torch.get_num_threads()))
            config = ACTPolicy.config_class.from_pretrained(
                folder, local_files_only=True, cli_overrides=[f"--device={args.device}"]
            )
            if config.device != args.device:
                raise RuntimeError(f"Requested ACT device {args.device} is unavailable")
            # All backbone parameters are restored from the checkpoint.
            config.pretrained_backbone_weights = None
            if args.temporal_ensemble is not None:
                config.temporal_ensemble_coeff = args.temporal_ensemble
                config.n_action_steps = 1
            elif config.temporal_ensemble_coeff is None:
                config.n_action_steps = min(args.chunk_steps, config.chunk_size)
            policy = ACTPolicy.from_pretrained(folder, config=config, local_files_only=True, strict=True)
            pre, post = make_pre_post_processors(
                config, pretrained_path=folder, preprocessor_overrides={"device_processor": {"device": args.device}}
            )
            policy.reset()
        send(ready=True, device=args.device)
        while line := sys.stdin.buffer.readline():
            request = json.loads(line)
            pixels = sys.stdin.buffer.read(IMAGE_BYTES)
            if len(pixels) != IMAGE_BYTES:
                raise ValueError("Incomplete wrist frame")
            rgb = np.frombuffer(pixels, dtype=np.uint8).reshape(SHAPE[1], SHAPE[2], 3).copy()
            with redirect_stdout(sys.stderr), torch.inference_mode():
                observation = {
                    STATE: torch.tensor(request["state"], dtype=torch.float32),
                    IMAGE: torch.as_tensor(rgb, device=args.device).permute(2, 0, 1).to(torch.float32).div_(255),
                }
                prediction = post(policy.select_action(pre(observation))).detach().cpu().reshape(-1)
                if prediction.numel() != 6 or not torch.isfinite(prediction).all().item():
                    raise ValueError("ACT output must contain six finite joint positions")
                send(action=prediction.tolist())
    except Exception as exc:
        traceback.print_exc(file=sys.stderr)
        send(error=str(exc))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
