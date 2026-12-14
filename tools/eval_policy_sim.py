"""Evaluate a trained policy closed-loop in the simulated workcell (core/sim_policy.py).

    python tools/eval_policy_sim.py outputs/train/act-sort/checkpoints/last/pretrained_model --episodes 20

Each episode is a fresh random scene (seeds the training data never used), one object, the
instruction naming it. Success is judged from the physics: the object rests in the bin its TRUE
width calls for. Also reported: in ANY bin (did it do the task at all) and, among those, the
share sorted correctly - the metrology part. --videos saves each rollout's top + wrist views.
Results go to <out>/eval.json.

Needs OpenGL for the camera renders (the same as tools/generate_sim_dataset.py).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from core.robot_profiles import PROFILES  # noqa: E402
from core.sim_expert import SIZE_THRESHOLD_MM, EpisodeCameras, pickable_targets  # noqa: E402
from core.sim_policy import LoadedPolicy, run_policy  # noqa: E402
from core.sim_robot import SimRobot  # noqa: E402
from core.sim_scene import CAMERA_NAME, WRIST_CAMERA_NAME, build_scene  # noqa: E402

PROFILE = PROFILES["rebot_b601_dm"]
EVAL_SEED_BASE = 9_000_000          # far from the generator's seeds (seed * 100000 + n)


def write_video(path: Path, frames: list[np.ndarray], fps: int = 30) -> None:
    import cv2

    height, width = frames[0].shape[:2]
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
    for frame in frames:
        writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
    writer.release()


def evaluate(checkpoint: str, episodes: int, objects: int, seed: int, threshold_mm: float, size: tuple[int, int],
             out: Path, videos: bool, with_task: bool, device: str | None, log=print) -> dict:
    policy = LoadedPolicy(checkpoint, device)
    log(f"policy: {policy.type} on {policy.device}; cameras {policy.image_keys}")
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    results = []
    started = time.perf_counter()
    for i in range(episodes):
        scene_seed = EVAL_SEED_BASE + seed * 1000 + i
        model, info = build_scene(seed=scene_seed, object_count=objects)
        targets = pickable_targets(info)
        target = targets[int(rng.integers(len(targets)))]
        robot = SimRobot(model, PROFILE)
        cameras = EpisodeCameras(info.xml_path, size)
        frames: list[np.ndarray] = []
        try:
            result = run_policy(
                policy, robot, info, target, cameras, threshold_mm, with_task=with_task,
                on_frame=(lambda im, sink=frames: sink.append(
                    np.hstack([im[CAMERA_NAME], im[WRIST_CAMERA_NAME]]).copy())) if videos else None)
        finally:
            cameras.close()
        results.append({**result.labels(), "scene_seed": scene_seed})
        if videos and frames:
            write_video(out / f"rollout_{i:03d}_{'ok' if result.success else 'fail'}.mp4", frames)
        log(f"episode {i + 1}/{episodes}: W {result.true_width_mm:5.1f} mm  -> "
            f"{result.placed_in or 'no bin':6s} (should be {result.bin_correct}) "
            f"{'OK' if result.success else 'FAIL'}  {result.seconds:4.1f} s")
    n = len(results)
    in_bin = [r for r in results if r["in_any_bin"]]
    summary = {
        "checkpoint": checkpoint, "policy": policy.type, "episodes": n, "threshold_mm": threshold_mm,
        "success_rate": sum(r["success"] for r in results) / n,
        "in_any_bin_rate": len(in_bin) / n,
        "sorted_correctly_given_in_bin": (sum(r["success"] for r in in_bin) / len(in_bin)) if in_bin else None,
        "homed_rate": sum(r["homed"] for r in results) / n,
        "seconds": round(time.perf_counter() - started, 1),
    }
    (out / "eval.json").write_text(json.dumps({"summary": summary, "episodes": results}, indent=2), encoding="utf-8")
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("checkpoint", help="a pretrained_model folder (from lerobot-train)")
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--objects", type=int, default=1, help="objects per scene (match the training data)")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--threshold-mm", type=float, default=SIZE_THRESHOLD_MM)
    parser.add_argument("--size", default="320x240", help="camera resolution, WxH (match the training data)")
    parser.add_argument("--out", type=Path, default=Path("outputs/eval"))
    parser.add_argument("--videos", action="store_true")
    parser.add_argument("--no-task", action="store_true", help="do not pass the language instruction")
    parser.add_argument("--device", default=None)
    args = parser.parse_args()
    width, height = (int(v) for v in args.size.lower().split("x"))
    summary = evaluate(args.checkpoint, args.episodes, args.objects, args.seed, args.threshold_mm, (width, height),
                       args.out, args.videos, not args.no_task, args.device)
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
