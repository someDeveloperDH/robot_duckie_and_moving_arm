"""Download the pinned Hugging Face artifacts for the SO-101 ACT project."""

import argparse
import filecmp
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

from huggingface_hub import snapshot_download
from huggingface_hub.errors import HfHubHTTPError


PROJECT = Path(__file__).resolve().parent.parent
DATA_REPO = "kiliky/so101-demo-data"
DATA_REVISION = "41d84b3474fd2d8a733cd79733c54ee2f3dcdd88"
DATA_FILES = ("data1_10.tar.gz", "data2_20.tar.gz", "data3_10.tar.gz")
MODEL_REPO = "kiliky/so101-act-final"
MODEL_REVISION = "6972ac49ab26c53dfa923888b00f13f5eb34976e"
MODEL_NAME = "data3_10_act_ft_data2_10_act_ft_data1_10_act-020000"
MODEL_FILES = (
    "config.json",
    "model.safetensors",
    "policy_preprocessor.json",
    "policy_preprocessor_step_3_normalizer_processor.safetensors",
    "policy_postprocessor.json",
    "policy_postprocessor_step_0_unnormalizer_processor.safetensors",
    "train_config.json",
)


def download(repo_id, kind, revision, names):
    try:
        snapshot = Path(snapshot_download(
            repo_id, repo_type=kind, revision=revision, allow_patterns=names, token=False,
        ))
    except HfHubHTTPError as error:
        if error.response is not None and error.response.status_code in (401, 403, 404):
            raise SystemExit(f"Cannot read {repo_id} at {revision}. Check that the repository is public.") from None
        raise
    missing = [name for name in names if not (snapshot / name).is_file()]
    if missing:
        raise SystemExit(f"{repo_id} at {revision} is missing: {', '.join(missing)}")
    return snapshot


def install_files(snapshot, destination, names):
    destination.mkdir(parents=True, exist_ok=True)
    pending = []
    for name in names:
        source, target = snapshot / name, destination / name
        if target.is_symlink() or (
            target.exists() and (not target.is_file() or not filecmp.cmp(source, target, shallow=False))
        ):
            raise SystemExit(f"Existing file differs from the pinned Hub artifact: {target}")
        if not target.exists():
            pending.append(name)

    with TemporaryDirectory(prefix=".hub-", dir=destination) as folder:
        staging = Path(folder)
        for name in pending:
            shutil.copyfile(snapshot / name, staging / name)
        for name in pending:
            (staging / name).rename(destination / name)
    print(f"{destination} ({len(names)} files)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, default=PROJECT,
                        help="Project directory containing datasets/ and models/act/")
    args = parser.parse_args()
    root = args.output_root.expanduser().resolve()
    data = download(DATA_REPO, "dataset", DATA_REVISION, DATA_FILES)
    model = download(MODEL_REPO, "model", MODEL_REVISION, MODEL_FILES)
    install_files(data, root / "datasets", DATA_FILES)
    install_files(model, root / "models" / "act" / MODEL_NAME, MODEL_FILES)


if __name__ == "__main__":
    main()
