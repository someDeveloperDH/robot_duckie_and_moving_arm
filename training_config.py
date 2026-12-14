"""Resolve and prepare local LeRobot datasets for ACT training."""

from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import tarfile
import tempfile

from act_worker import ACT_FPS, IMAGE, SHAPE, STATE, checkpoint_folder


CONFIG_PATH = Path(__file__).resolve().with_name("training.yaml")
INFO_PATH = Path("meta/info.json")
MERGE_RECORD = "merged_from.json"
LEGACY_DATASET = "so101_pick_g8"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")


@dataclass(frozen=True)
class DatasetSelection:
    name: str
    root: Path
    sources: tuple[str, ...] = ()
    init_from: Path | None = None

    @property
    def repo_id(self) -> str:
        return f"local/{self.name}"

    def run_name(self, policy: str) -> str:
        name = f"{policy}_g8" if self.name == LEGACY_DATASET else f"{self.name}_{policy}"
        if self.init_from is None:
            return name
        folder = self.init_from
        if folder.name == "pretrained_model" and folder.parent.parent.name == "checkpoints":
            folder = folder.parent.parent.parent
        elif folder.name == "pretrained_model":
            folder = folder.parent
        return f"{name}_ft_{folder.name}"


def _read_config(config_path: Path) -> dict:
    import yaml

    try:
        config = yaml.safe_load(config_path.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise SystemExit(f"Cannot read training config {config_path}: {error}") from None
    if not isinstance(config, dict):
        raise SystemExit(f"Expected a YAML mapping in {config_path}")
    return config


def _dataset_directory(config: dict, config_path: Path) -> Path:
    directory = config.get("dataset_dir")
    if not isinstance(directory, str) or not directory.strip():
        raise SystemExit(f"Set dataset_dir to a directory in {config_path}")
    return (config_path.parent / Path(directory).expanduser()).resolve()


def dataset_directory(config_path: Path = CONFIG_PATH) -> Path:
    config_path = Path(config_path).expanduser().resolve()
    return _dataset_directory(_read_config(config_path), config_path)


def _check_name(name, field: str, config_path: Path) -> None:
    if (
        not isinstance(name, str)
        or not re.fullmatch(r"[a-zA-Z0-9_](?:[a-zA-Z0-9_.-]*[a-zA-Z0-9_])?", name)
        or ".." in name
        or "--" in name
        or name.casefold().endswith(".tar.gz")
        or (os.name == "nt" and os.path.isreserved(name))
    ):
        raise SystemExit(f"Set {field} to a dataset folder name without an archive extension in {config_path}")


def load_dataset(policy: str, config_path: Path = CONFIG_PATH) -> DatasetSelection:
    config_path = Path(config_path).expanduser().resolve()
    config = _read_config(config_path)
    directory = _dataset_directory(config, config_path)
    section = config.get(policy)
    if not isinstance(section, dict):
        raise SystemExit(f"Set {policy}.dataset in {config_path}")

    name = section.get("dataset")
    sources = ()
    if isinstance(name, list):
        sources = tuple(name)
        for source in sources:
            _check_name(source, f"{policy}.dataset", config_path)
        if len(sources) < 2 or len({source.casefold() for source in sources}) != len(sources):
            raise SystemExit(f"{policy}.dataset needs at least two different dataset names in {config_path}")
        name = section.get("name") or "_".join(sources)
        _check_name(name, f"{policy}.name", config_path)
        if name.casefold() in {source.casefold() for source in sources}:
            raise SystemExit(f"{policy}.name must differ from the datasets it merges in {config_path}")
    else:
        _check_name(name, f"{policy}.dataset", config_path)
        if section.get("name") is not None:
            raise SystemExit(f"{policy}.name is only used when {policy}.dataset is a list in {config_path}")

    init_from = section.get("init_from")
    if init_from is not None:
        if policy != "act" or not isinstance(init_from, str) or not init_from.strip():
            raise SystemExit(f"Set act.init_from to an ACT model folder in {config_path}")
        init_from = (config_path.parent / Path(init_from).expanduser()).resolve()
        try:
            init_from = checkpoint_folder(init_from)
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise SystemExit(f"Cannot use act.init_from: {error}") from None

    return DatasetSelection(name, directory / name, sources, init_from)


def read_metadata(root: Path) -> dict:
    path = root / INFO_PATH
    try:
        info = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as error:
        raise SystemExit(f"Cannot read LeRobot metadata {path}: {error}") from None
    if not isinstance(info, dict):
        raise SystemExit(f"Expected a JSON object in {path}")
    return info


def _validate_features(features: dict) -> None:
    if not isinstance(features, dict) or any(not isinstance(spec, dict) for spec in features.values()):
        raise ValueError("invalid features metadata")
    policy_features = {
        name for name, spec in features.items()
        if name.startswith(("observation", "action")) or spec.get("dtype") in ("image", "video")
    }
    if policy_features != {STATE, "action", IMAGE}:
        raise ValueError(f"expected only {STATE}, action and {IMAGE} as policy features")

    for key in (STATE, "action"):
        spec = features[key]
        if spec.get("dtype") != "float32" or spec.get("shape") != [len(JOINTS)]:
            raise ValueError(f"expected {key} to contain six float32 SO-101 joint positions")
        names = spec.get("names")
        if names is not None and (
            not isinstance(names, list)
            or not all(isinstance(name, str) for name in names)
            or tuple(name.removesuffix(".pos") for name in names) != JOINTS
        ):
            raise ValueError(f"expected {key} joint order: {', '.join(JOINTS)}")

    image = features[IMAGE]
    channels, height, width = SHAPE
    names, shape = image.get("names"), image.get("shape")
    if image.get("dtype") not in ("image", "video") or not isinstance(names, list) or len(names) != 3:
        raise ValueError(f"expected a wrist image or video feature named {IMAGE}")
    if names[-1] in ("channels", "channel"):
        valid_shape = shape == [height, width, channels]
    else:
        valid_shape = shape == [channels, height, width]
    if not valid_shape:
        raise ValueError(f"expected wrist RGB frames of {width}×{height}")
    image_info = image.get("info")
    if isinstance(image_info, dict) and image_info.get("video.fps", ACT_FPS) not in (None, ACT_FPS):
        raise ValueError(f"expected wrist video at {ACT_FPS} fps")


def _check_file(root: Path, path: Path) -> None:
    if not path.resolve().is_relative_to(root) or not path.is_file() or path.stat().st_size == 0:
        raise ValueError(f"missing, empty or out-of-directory dataset file {path}")


def _validate_shards(root: Path, info: dict) -> None:
    from pyarrow import parquet

    root = root.resolve()
    for name in ("stats.json", "tasks.parquet"):
        _check_file(root, root / "meta" / name)
    prefixes = {"data": info["data_path"]}
    if info["features"][IMAGE]["dtype"] == "video":
        prefixes[f"videos/{IMAGE}"] = info["video_path"]
    shard_indices = {prefix: set() for prefix in prefixes}
    columns = [f"{prefix}/{index}" for prefix in prefixes for index in ("chunk_index", "file_index")]
    count = 0
    for path in sorted((root / "meta/episodes").glob("chunk-*/file-*.parquet")):
        _check_file(root, path)
        episodes = parquet.ParquetFile(path).read(columns=columns)
        count += episodes.num_rows
        for prefix, indices in shard_indices.items():
            chunks = episodes[f"{prefix}/chunk_index"].to_pylist()
            files = episodes[f"{prefix}/file_index"].to_pylist()
            indices.update(zip(chunks, files, strict=True))
    if count != info["total_episodes"]:
        raise ValueError(f"episode metadata contains {count} rows, expected {info['total_episodes']}")

    frames = 0
    for prefix, indices in shard_indices.items():
        template = prefixes[prefix]
        if not isinstance(template, str):
            raise ValueError(f"missing shard path template for {prefix}")
        for chunk_index, file_index in indices:
            path = root / template.format(chunk_index=chunk_index, file_index=file_index, video_key=IMAGE)
            _check_file(root, path)
            if prefix == "data":
                frames += parquet.ParquetFile(path).metadata.num_rows
    if frames != info["total_frames"]:
        raise ValueError(f"data shards contain {frames} frames, expected {info['total_frames']}")


def validate_metadata(root: Path) -> dict:
    try:
        _check_file(root.resolve(), root / INFO_PATH)
        info = read_metadata(root)
        if not re.fullmatch(r"v3\.\d+", str(info.get("codebase_version"))):
            raise ValueError("expected LeRobot dataset format v3")
        if info.get("fps") != ACT_FPS:
            raise ValueError(f"expected {ACT_FPS} fps for Isaac Sim ACT")
        for key in ("total_episodes", "total_frames"):
            if type(info.get(key)) is not int or info[key] < 1:
                raise ValueError(f"expected positive integer {key}")
        _validate_features(info["features"])
        _validate_shards(root, info)
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise SystemExit(f"Invalid ACT dataset at {root}: {error}") from None
    return info


def _publish_staged(staged: Path, root: Path) -> None:
    try:
        staged.rename(root)
    except OSError:
        # A concurrent preparation may have published a complete dataset first.
        if not (root / INFO_PATH).is_file():
            raise


def _needs_preparation(root: Path) -> bool:
    if root.exists() or root.is_symlink() or root.is_junction():
        if (root / INFO_PATH).is_file():
            return False
        raise SystemExit(f"Dataset directory is missing {INFO_PATH.as_posix()}: {root}")
    return True


def _extract_dataset(selection: DatasetSelection) -> None:
    root = selection.root
    if not _needs_preparation(root):
        return
    archive = root.with_name(f"{selection.name}.tar.gz")
    if not archive.is_file():
        raise SystemExit(f"Add a LeRobot dataset at {root} or {archive}")

    print(f"Extracting {archive.name} into {root.parent}", flush=True)
    with tempfile.TemporaryDirectory(prefix=".dataset-", dir=root.parent) as temporary:
        staging = Path(temporary) / "extract"
        staging.mkdir()
        try:
            with tarfile.open(archive, "r:gz") as source:
                source.extractall(staging, filter="data")
        except (tarfile.TarError, OSError) as error:
            raise SystemExit(f"Cannot extract {archive}: {error}") from None

        extracted = staging
        if not (extracted / INFO_PATH).is_file():
            candidates = [path.parent.parent for path in staging.rglob("meta/info.json") if path.is_file()]
            if len(candidates) != 1:
                raise SystemExit(f"Archive {archive} must contain one dataset with {INFO_PATH.as_posix()}")
            extracted = candidates[0]
        validate_metadata(extracted)
        _publish_staged(extracted, root)


def _check_merge_record(selection: DatasetSelection) -> None:
    try:
        record = json.loads((selection.root / MERGE_RECORD).read_text(encoding="utf-8"))
        saved = [entry["name"] for entry in record["sources"]]
    except (OSError, ValueError, KeyError, TypeError):
        saved = None
    if saved != list(selection.sources):
        raise SystemExit(
            f"{selection.root} was built from {saved}, but the config lists {list(selection.sources)}. "
            "Set a different merge name."
        )


def merge_sources(selection: DatasetSelection) -> None:
    root = selection.root
    if _needs_preparation(root):
        parts = [DatasetSelection(name, root.parent / name) for name in selection.sources]
        paths = [ensure_dataset(part) for part in parts]
        metadata = [read_metadata(path) for path in paths]
        counts = [info["total_episodes"] for info in metadata]
        total_frames = sum(info["total_frames"] for info in metadata)
        print(f"Merging {', '.join(selection.sources)} into {root.name}", flush=True)

        from lerobot.datasets.aggregate import aggregate_datasets

        with tempfile.TemporaryDirectory(prefix=".dataset-", dir=root.parent) as temporary:
            staging = Path(temporary) / root.name
            try:
                aggregate_datasets(
                    repo_ids=[part.repo_id for part in parts],
                    aggr_repo_id=selection.repo_id,
                    roots=paths,
                    aggr_root=staging,
                    concatenate_videos=False,
                )
            except (OSError, ValueError) as error:
                raise SystemExit(f"Cannot merge ACT datasets into {root}: {error}") from None
            merged = validate_metadata(staging)
            if merged["total_episodes"] != sum(counts) or merged["total_frames"] != total_frames:
                raise SystemExit(f"Merged episode or frame count does not match source datasets: {root}")

            records = []
            start = 0
            for name, count in zip(selection.sources, counts, strict=True):
                records.append({
                    "name": name,
                    "episodes": count,
                    "first_episode_index": start,
                    "last_episode_index": start + count - 1,
                })
                start += count
            (staging / MERGE_RECORD).write_text(
                json.dumps({"total_episodes": start, "total_frames": total_frames, "sources": records}, indent=2) + "\n",
                encoding="utf-8",
            )
            _publish_staged(staging, root)
    _check_merge_record(selection)


def ensure_dataset(selection: DatasetSelection) -> Path:
    if selection.sources:
        merge_sources(selection)
    else:
        _extract_dataset(selection)
    validate_metadata(selection.root)
    return selection.root
