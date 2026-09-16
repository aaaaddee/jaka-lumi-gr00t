#!/usr/bin/env python3

import argparse
import json
from pathlib import Path

import cv2


def read_episode_records(path):
    if path.suffix == ".parquet":
        import pandas as pd

        df = pd.read_parquet(path)
        return df.to_dict(orient="records")
    if path.suffix == ".jsonl":
        return [
            json.loads(line)
            for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
    raise SystemExit("unsupported data file %s" % path)


def count_video_frames(path):
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        return -1
    frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    return frames


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("dataset_dir")
    args = parser.parse_args()

    dataset_dir = Path(args.dataset_dir)
    info_path = dataset_dir / "meta" / "info.json"
    modality_path = dataset_dir / "meta" / "modality.json"
    episodes_path = dataset_dir / "meta" / "episodes.jsonl"
    for path in [info_path, modality_path, episodes_path]:
        if not path.exists():
            raise SystemExit("missing %s" % path)

    info = json.loads(info_path.read_text(encoding="utf-8"))
    modality = json.loads(modality_path.read_text(encoding="utf-8"))
    episodes = [
        json.loads(line)
        for line in episodes_path.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]

    if not episodes:
        raise SystemExit("no episodes recorded")
    if "state" not in modality or "action" not in modality or "video" not in modality:
        raise SystemExit("modality.json must contain state/action/video sections")

    total_frames = 0
    for episode in episodes:
        idx = int(episode["episode_index"])
        expected_len = int(episode["length"])
        data_rel = episode.get("data_path")
        if data_rel:
            data_path = dataset_dir / data_rel
        else:
            parquet_path = dataset_dir / "data" / "chunk-000" / f"episode_{idx:06d}.parquet"
            jsonl_path = dataset_dir / "data" / "chunk-000" / f"episode_{idx:06d}.jsonl"
            data_path = parquet_path if parquet_path.exists() else jsonl_path
        rgb_path = dataset_dir / "videos" / "chunk-000" / "observation.images.cam_high" / f"episode_{idx:06d}.mp4"
        if not data_path.exists():
            raise SystemExit("missing %s" % data_path)
        if not rgb_path.exists():
            raise SystemExit("missing %s" % rgb_path)

        records = read_episode_records(data_path)
        if len(records) != expected_len:
            raise SystemExit("episode %d data length mismatch" % idx)
        if "observation.state" not in records[0] or "action" not in records[0]:
            raise SystemExit("episode %d missing state/action columns" % idx)
        state_len = len(records[0]["observation.state"])
        action_len = len(records[0]["action"])
        if state_len != 13:
            raise SystemExit("episode %d state length is %d, expected 13" % (idx, state_len))
        if action_len != 7:
            raise SystemExit("episode %d action length is %d, expected 7" % (idx, action_len))
        video_frames = count_video_frames(rgb_path)
        if video_frames > 0 and abs(video_frames - expected_len) > 2:
            raise SystemExit("episode %d RGB video/data frame mismatch" % idx)
        total_frames += len(records)

    if total_frames != info.get("total_frames"):
        raise SystemExit("info total_frames mismatch")
    print("OK: %d episodes, %d frames" % (len(episodes), total_frames))


if __name__ == "__main__":
    main()
