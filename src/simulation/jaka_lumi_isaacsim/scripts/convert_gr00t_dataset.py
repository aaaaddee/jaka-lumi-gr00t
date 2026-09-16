#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Convert captured JAKA Lumi episodes to a GR00T/LeRobot-style dataset."""

import argparse
import json
import shutil
from pathlib import Path

import numpy as np


NUMERIC_VECTOR_KEYS = ("action", "observation.state")
SCALAR_KEYS = ("timestamp",)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def read_jsonl(path):
    if not path.exists():
        return []
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            rows.append(json.loads(line))
    return rows


def write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")


def require_pandas_for_parquet():
    try:
        import pandas as pd
    except ImportError as exc:
        raise SystemExit("需要 pandas 才能写 parquet；请在 GR00T uv 环境安装 pandas/pyarrow。") from exc

    try:
        import pyarrow  # noqa: F401
    except ImportError:
        try:
            import fastparquet  # noqa: F401
        except ImportError as exc:
            raise SystemExit(
                "当前环境没有 pyarrow 或 fastparquet，不能写 parquet。"
                "请在 GR00T uv 环境执行：uv add pyarrow pandas，或用 uv run 运行本脚本。"
            ) from exc
    return pd


def read_records(path):
    if path.suffix == ".jsonl":
        return read_jsonl(path)
    if path.suffix == ".parquet":
        try:
            import pandas as pd
        except ImportError as exc:
            raise SystemExit("读取 parquet 需要 pandas。") from exc
        return pd.read_parquet(path).to_dict(orient="records")
    raise SystemExit(f"不支持的数据文件格式: {path}")


def normalize_record(record, new_episode_index, frame_index, global_index, fps):
    item = dict(record)
    item["index"] = int(global_index)
    item["episode_index"] = int(new_episode_index)
    item["frame_index"] = int(frame_index)
    if "timestamp" not in item:
        item["timestamp"] = float(frame_index) / float(fps)
    item["timestamp"] = float(item["timestamp"])
    item["task_index"] = int(item.get("task_index", 0))
    for key in NUMERIC_VECTOR_KEYS:
        if key in item:
            item[key] = np.asarray(item[key], dtype=np.float32).tolist()
    return item


def action_motion_count(records, eps):
    count = 0
    for record in records:
        action = np.asarray(record.get("action", []), dtype=np.float32)
        if action.size >= 6 and float(np.linalg.norm(action[:6])) > eps:
            count += 1
    return count


def gripper_range(records):
    values = []
    for record in records:
        action = np.asarray(record.get("action", []), dtype=np.float32)
        state = np.asarray(record.get("observation.state", []), dtype=np.float32)
        if action.size >= 7:
            values.append(float(action[6]))
        if state.size >= 13:
            values.append(float(state[12]))
    if not values:
        return 0.0
    return float(np.max(values) - np.min(values))


def stats_for_array(array):
    if array.ndim == 1:
        array = array.reshape(-1, 1)
    return {
        "mean": np.mean(array, axis=0).astype(float).tolist(),
        "std": np.std(array, axis=0).astype(float).tolist(),
        "min": np.min(array, axis=0).astype(float).tolist(),
        "max": np.max(array, axis=0).astype(float).tolist(),
        "q01": np.quantile(array, 0.01, axis=0).astype(float).tolist(),
        "q99": np.quantile(array, 0.99, axis=0).astype(float).tolist(),
    }


def compute_stats(records):
    stats = {}
    for key in NUMERIC_VECTOR_KEYS:
        values = [np.asarray(record[key], dtype=np.float32) for record in records if key in record]
        if values:
            stats[key] = stats_for_array(np.vstack(values))
    for key in SCALAR_KEYS:
        values = [float(record[key]) for record in records if key in record]
        if values:
            stats[key] = stats_for_array(np.asarray(values, dtype=np.float32).reshape(-1, 1))
    return stats


def compute_relative_stats(records, action_key="eef_delta", action_slice=(0, 6), horizons=range(1, 17)):
    action_vectors = [np.asarray(record.get("action", []), dtype=np.float32) for record in records]
    action_vectors = [action for action in action_vectors if action.size]
    if not action_vectors:
        return {}
    start, end = action_slice
    action_matrix = np.vstack([action[start:end] for action in action_vectors])
    stats_by_name = {name: [] for name in ("min", "max", "q01", "q99", "mean", "std")}
    for horizon in horizons:
        if action_matrix.shape[0] < horizon:
            window = action_matrix
        else:
            window = np.vstack([
                np.sum(action_matrix[i:i + horizon], axis=0)
                for i in range(0, action_matrix.shape[0] - horizon + 1)
            ])
        window_stats = stats_for_array(window)
        for name in stats_by_name:
            stats_by_name[name].append(window_stats[name])
    return {
        action_key: {
            **stats_by_name,
            "horizons": list(horizons),
            "source": "cumulative_action",
        }
    }


def align_observed_actions(records):
    if len(records) < 2:
        return records
    aligned = [dict(record) for record in records]
    old_actions = [np.asarray(record.get("action", []), dtype=np.float32) for record in records]
    for index in range(len(aligned) - 1):
        aligned[index]["action"] = old_actions[index + 1].tolist()
    final_action = np.zeros_like(old_actions[-1])
    if final_action.size >= 7:
        state = np.asarray(aligned[-1].get("observation.state", []), dtype=np.float32)
        final_action[6] = state[12] if state.size >= 13 else old_actions[-1][6]
    aligned[-1]["action"] = final_action.tolist()
    return aligned


def video_feature_keys(info):
    features = info.get("features", {})
    return [key for key, value in features.items() if value.get("dtype") == "video"]


def copy_episode_videos(source_dir, output_dir, video_keys, old_episode_index, new_episode_index):
    copied = 0
    for key in video_keys:
        src = source_dir / "videos" / "chunk-000" / key / f"episode_{old_episode_index:06d}.mp4"
        dst = output_dir / "videos" / "chunk-000" / key / f"episode_{new_episode_index:06d}.mp4"
        if not src.exists():
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        copied += 1
    return copied


def resolve_data_path(source_dir, episode):
    if episode.get("data_path"):
        path = source_dir / episode["data_path"]
        if path.exists():
            return path
    episode_index = int(episode["episode_index"])
    parquet_path = source_dir / "data" / "chunk-000" / f"episode_{episode_index:06d}.parquet"
    jsonl_path = source_dir / "data" / "chunk-000" / f"episode_{episode_index:06d}.jsonl"
    if parquet_path.exists():
        return parquet_path
    if jsonl_path.exists():
        return jsonl_path
    raise SystemExit(f"找不到 episode {episode_index:06d} 的数据文件")


def write_records(path, records, output_format, pandas_module):
    path.parent.mkdir(parents=True, exist_ok=True)
    if output_format == "jsonl":
        write_jsonl(path, records)
        return
    pandas_module.DataFrame(records).to_parquet(path, index=False)


def prepare_output_dir(path, force):
    if path.exists():
        if not force:
            raise SystemExit(f"输出目录已存在：{path}；确认覆盖请加 --force")
        shutil.rmtree(path)
    path.mkdir(parents=True, exist_ok=True)


def copy_meta_file(source_dir, output_dir, name):
    src = source_dir / "meta" / name
    if src.exists():
        dst = output_dir / "meta" / name
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)


def update_info(source_info, output_format, total_episodes, total_frames, total_videos):
    info = dict(source_info)
    info["codebase_version"] = "v2.1"
    info["total_episodes"] = int(total_episodes)
    info["total_frames"] = int(total_frames)
    info["total_videos"] = int(total_videos)
    info["action_alignment"] = "observation_t_to_observation_t_plus_1"
    info["total_chunks"] = 1 if total_episodes else 0
    info["splits"] = {"train": f"0:{total_episodes}"}
    info["data_path"] = f"data/chunk-{{episode_chunk:03d}}/episode_{{episode_index:06d}}.{output_format}"
    features = dict(info.get("features", {}))
    if "index" not in features:
        features["index"] = {"dtype": "int64", "shape": [1], "names": None}
    info["features"] = features
    return info


def convert_dataset(args):
    source_dir = Path(args.source_dataset).expanduser().resolve()
    output_dir = Path(args.output_dataset).expanduser().resolve() if args.output_dataset else source_dir.with_name(source_dir.name + "_parquet")
    if source_dir == output_dir:
        raise SystemExit("请输出到一个新目录，避免原始采集数据被覆盖。")
    if not source_dir.exists():
        raise SystemExit(f"源数据集不存在：{source_dir}")

    info_path = source_dir / "meta" / "info.json"
    episodes_path = source_dir / "meta" / "episodes.jsonl"
    if not info_path.exists() or not episodes_path.exists():
        raise SystemExit("源数据集缺少 meta/info.json 或 meta/episodes.jsonl")

    pandas_module = require_pandas_for_parquet() if args.output_format == "parquet" else None
    source_info = read_json(info_path)
    episodes = read_jsonl(episodes_path)
    video_keys = video_feature_keys(source_info)
    prepare_output_dir(output_dir, args.force)
    copy_meta_file(source_dir, output_dir, "tasks.jsonl")
    copy_meta_file(source_dir, output_dir, "modality.json")

    kept_episodes = []
    all_records = []
    global_index = 0
    copied_videos = 0
    dropped = []
    gripper_warnings = []

    for episode in episodes:
        old_episode_index = int(episode["episode_index"])
        if args.include_episodes and old_episode_index not in args.include_episodes:
            dropped.append({"episode_index": old_episode_index, "reason": "not_included"})
            continue
        if old_episode_index in args.exclude_episodes:
            dropped.append({"episode_index": old_episode_index, "reason": "explicitly_excluded"})
            continue
        if args.success_only and not bool(episode.get("success", True)):
            dropped.append({"episode_index": old_episode_index, "reason": "marked_failure"})
            continue
        records = read_records(resolve_data_path(source_dir, episode))
        if args.shift_observed_actions and source_info.get("action_alignment") != "observation_t_to_observation_t_plus_1":
            records = align_observed_actions(records)
        nonzero_actions = action_motion_count(records, args.action_eps)
        if nonzero_actions < args.min_nonzero_action_frames:
            dropped.append({
                "episode_index": old_episode_index,
                "reason": "static_action",
                "nonzero_action_frames": nonzero_actions,
            })
            continue

        new_episode_index = len(kept_episodes)
        normalized = [
            normalize_record(record, new_episode_index, frame_index, global_index + frame_index, source_info.get("fps", 10))
            for frame_index, record in enumerate(records)
        ]
        data_ext = "parquet" if args.output_format == "parquet" else "jsonl"
        data_rel = Path("data") / "chunk-000" / f"episode_{new_episode_index:06d}.{data_ext}"
        write_records(output_dir / data_rel, normalized, args.output_format, pandas_module)
        copied_videos += copy_episode_videos(source_dir, output_dir, video_keys, old_episode_index, new_episode_index)

        kept_episodes.append({
            "episode_index": new_episode_index,
            "tasks": episode.get("tasks", [0]),
            "length": len(normalized),
            "success": bool(episode.get("success", True)),
            "data_path": str(data_rel),
        })
        if gripper_range(normalized) <= args.gripper_eps:
            gripper_warnings.append(new_episode_index)
        all_records.extend(normalized)
        global_index += len(normalized)

    if not kept_episodes:
        raise SystemExit("没有可保留的 episode；可降低 --min-nonzero-action-frames 或检查采集数据。")

    write_jsonl(output_dir / "meta" / "episodes.jsonl", kept_episodes)
    info = update_info(
        source_info,
        args.output_format,
        total_episodes=len(kept_episodes),
        total_frames=len(all_records),
        total_videos=copied_videos,
    )
    write_json(output_dir / "meta" / "info.json", info)
    write_json(output_dir / "metadata.json", info)
    write_json(output_dir / "meta" / "stats.json", compute_stats(all_records))
    write_json(output_dir / "meta" / "relative_stats.json", compute_relative_stats(all_records))
    write_json(output_dir / "meta" / "conversion_report.json", {
        "source_dataset": str(source_dir),
        "output_dataset": str(output_dir),
        "output_format": args.output_format,
        "kept_episodes": len(kept_episodes),
        "dropped_episodes": dropped,
        "gripper_constant_episodes": gripper_warnings,
        "total_frames": len(all_records),
        "copied_videos": copied_videos,
    })

    print(f"OK: wrote {output_dir}")
    print(f"episodes kept: {len(kept_episodes)} / {len(episodes)}, frames: {len(all_records)}, videos: {copied_videos}")
    if dropped:
        print(f"dropped static episodes: {[item['episode_index'] for item in dropped]}")
    if gripper_warnings:
        print(f"warning: gripper did not change in converted episodes: {gripper_warnings}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source_dataset")
    parser.add_argument("output_dataset", nargs="?")
    parser.add_argument("--output-format", choices=["parquet", "jsonl"], default="parquet")
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--min-nonzero-action-frames", type=int, default=3)
    parser.add_argument("--action-eps", type=float, default=1e-5)
    parser.add_argument("--gripper-eps", type=float, default=1e-5)
    parser.add_argument("--success-only", action="store_true")
    parser.add_argument("--include-episodes", type=int, nargs="*", default=[])
    parser.add_argument("--exclude-episodes", type=int, nargs="*", default=[])
    parser.add_argument(
        "--shift-observed-actions",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="align legacy observed deltas with the observation that precedes them",
    )
    args = parser.parse_args()
    convert_dataset(args)


if __name__ == "__main__":
    main()
