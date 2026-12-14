"""Prepare local SO-101 data, train LeRobot ACT and publish the final model."""

import argparse
from importlib import metadata
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile


ACT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = ACT_DIR.parent
sys.path.insert(0, str(PROJECT_DIR))

from act_worker import checkpoint_folder
from training_config import CONFIG_PATH, dataset_directory, ensure_dataset, load_dataset, read_metadata


VENV_DIR = PROJECT_DIR / ".venv"
VENV_PYTHON = VENV_DIR / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
MODELS_DIR = PROJECT_DIR / "models" / "act"
VERSIONS = {"lerobot": "0.7.0", "torch": "2.13.0+cu130", "torchvision": "0.28.0+cu130"}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG_PATH, help="Dataset and initialization YAML")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--list-datasets", action="store_true", help="List local dataset folders and archives")
    modes.add_argument("--prepare-only", action="store_true", help="Extract or merge, then validate the dataset")
    parser.add_argument("--steps", type=int, default=20_000, help="Training steps (default: %(default)s)")
    parser.add_argument("--batch-size", type=int, default=16, help="Training batch size (default: %(default)s)")
    parser.add_argument("--num-workers", type=int, default=4, help="Data loading workers (default: %(default)s)")
    parser.add_argument("--output-dir", type=Path,
                        help=f"New training run directory, defaults to {ACT_DIR.name}/runs/<run>")
    parser.add_argument("--model-name", help="Folder name under models/act, defaults to the run folder name")
    parser.add_argument("--no-publish", action="store_true", help="Skip copying the final model to models/act")
    parser.add_argument("--no-archive", action="store_true", help="Skip archiving the final model")
    args = parser.parse_args()
    if args.steps < 1 or args.batch_size < 1 or args.num_workers < 0:
        parser.error("--steps and --batch-size must be positive, and --num-workers must be nonnegative")
    return args


def ensure_environment():
    in_venv = Path(sys.prefix).resolve() == VENV_DIR
    if in_venv:
        try:
            if all(metadata.version(name) == version for name, version in VERSIONS.items()):
                return
        except metadata.PackageNotFoundError:
            pass

    if not VENV_PYTHON.is_file() or in_venv:
        uv = shutil.which("uv")
        if not uv:
            raise SystemExit("Install uv and make it available on PATH to set up the ACT environment.")
        if not VENV_PYTHON.is_file():
            subprocess.run([uv, "venv", "--python", "3.13", str(VENV_DIR)], check=True)
        subprocess.run(
            [uv, "pip", "install", "--python", str(VENV_PYTHON), "--torch-backend", "cu130",
             f"lerobot[training]=={VERSIONS['lerobot']}", f"torch=={VERSIONS['torch']}",
             f"torchvision=={VERSIONS['torchvision']}"],
            check=True,
        )

    try:
        raise SystemExit(subprocess.call([str(VENV_PYTHON), "-u", str(Path(__file__).resolve()), *sys.argv[1:]]))
    except KeyboardInterrupt:
        raise SystemExit(130) from None


def list_datasets(config_path):
    directory = dataset_directory(config_path)
    if not directory.is_dir():
        raise SystemExit(f"Dataset directory does not exist: {directory}")
    available = {}
    for path in sorted(directory.iterdir()):
        if path.is_dir() and (path / "meta" / "info.json").is_file():
            available.setdefault(path.name, []).append("folder")
        elif path.is_file() and path.name.endswith(".tar.gz"):
            available.setdefault(path.name.removesuffix(".tar.gz"), []).append("archive")
    print(f"Dataset directory: {directory}")
    for name, formats in sorted(available.items()):
        print(f"  {name} ({', '.join(formats)})")
    if not available:
        print("  No local datasets found.")


def update_last_checkpoint_windows(checkpoint_dir):
    import _winapi

    last = checkpoint_dir.parent / "last"
    if last.is_symlink():
        last.unlink()
    elif last.is_junction():
        last.rmdir()
    _winapi.CreateJunction(str(checkpoint_dir.resolve()), str(last))


def train(dataset, output_dir, args):
    import torch
    from lerobot.scripts import lerobot_train

    if not torch.cuda.is_available():
        raise SystemExit("PyTorch could not access the NVIDIA GPU for ACT training.")
    print(f"Training ACT on {torch.cuda.get_device_name(0)}", flush=True)
    if os.name == "nt":
        # LeRobot's default symlink requires extra privileges on Windows.
        lerobot_train.update_last_checkpoint = update_last_checkpoint_windows

    policy_args = ["--policy.type=act"]
    if dataset.init_from:
        policy_args = [f"--policy.path={dataset.init_from}", "--policy.pretrained_backbone_weights=null"]
    sys.argv = [
        "lerobot-train",
        f"--dataset.repo_id={dataset.repo_id}",
        f"--dataset.root={dataset.root}",
        "--dataset.video_backend=pyav",
        *policy_args,
        "--policy.device=cuda",
        "--policy.push_to_hub=false",
        f"--batch_size={args.batch_size}",
        f"--num_workers={args.num_workers}",
        "--policy.optimizer_lr=3e-5",
        "--policy.optimizer_lr_backbone=1e-5",
        f"--steps={args.steps}",
        "--save_freq=1000",
        "--log_freq=200",
        f"--output_dir={output_dir}",
    ]
    lerobot_train.main()


def package_model(model_dir, archive):
    with tempfile.TemporaryDirectory(prefix=".model-", dir=archive.parent) as folder:
        staged_archive = Path(folder) / archive.name
        with tarfile.open(staged_archive, "w:gz", compresslevel=3) as destination:
            destination.add(model_dir, arcname="last/pretrained_model")
        require_new(archive)
        staged_archive.rename(archive)
    print(f"Saved {archive}", flush=True)


def publish_model(model_dir, destination):
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".act-model-", dir=destination.parent.parent) as folder:
        staged_model = Path(folder) / "pretrained_model"
        shutil.copytree(model_dir, staged_model)
        require_new(destination)
        staged_model.rename(destination)
    print(f"Published {destination}", flush=True)


def require_new(path):
    if path.exists() or path.is_symlink():
        raise SystemExit(f"Already exists: {path}. Choose a new output directory or model name.")


def checked_model(folder):
    try:
        return checkpoint_folder(folder)
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise SystemExit(f"Cannot use ACT checkpoint {folder}: {error}") from None


def main():
    args = parse_args()
    ensure_environment()
    if args.list_datasets:
        list_datasets(args.config)
        return

    dataset = load_dataset("act", args.config)
    if dataset.init_from:
        print(f"Fine-tuning from: {dataset.init_from}", flush=True)
    root = ensure_dataset(dataset)
    info = read_metadata(root)
    print(f"ACT dataset: {dataset.repo_id} ({root})", flush=True)
    print(f"{info['total_episodes']} episodes, {info['total_frames']} frames, {info['fps']} Hz", flush=True)
    if args.prepare_only:
        return

    output_dir = (args.output_dir or ACT_DIR / "runs" / dataset.run_name("act")).resolve()
    archive = output_dir.with_name(f"{output_dir.name}_model.tar.gz")
    name = args.model_name if args.model_name is not None else output_dir.name
    if not args.no_publish and (not name or name in (".", "..") or Path(name).name != name
                                or (os.name == "nt" and os.path.isreserved(name))):
        raise SystemExit("--model-name must be a single folder name inside models/act.")
    destination = MODELS_DIR / name
    require_new(output_dir)
    if not args.no_archive:
        require_new(archive)
    if not args.no_publish:
        require_new(destination)

    train(dataset, output_dir, args)
    model_dir = checked_model(output_dir / "checkpoints" / "last" / "pretrained_model")
    if not args.no_publish:
        publish_model(model_dir, destination)
    if not args.no_archive:
        package_model(model_dir, archive)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nRun interrupted (Ctrl+C).", file=sys.stderr)
        raise SystemExit(130) from None
