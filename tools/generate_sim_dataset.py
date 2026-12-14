"""Generate measure-and-sort demonstrations in the simulator with the scripted expert.

Each episode: a new random scene, one object named by colour and shape, the expert measures
its width (camera, then the gripper gauge) and sorts it into a bin by that width. Episodes are
written in the GUI Recorder's format (core/recorder.py), with the top and wrist cameras and
per-episode labels (true / camera / gauge size, bin chosen vs correct) in meta.json. Turn
them into a LeRobotDataset with tools/export_lerobot.py.

    python tools/generate_sim_dataset.py --episodes 50 --name sim-measure-sort
    python tools/export_lerobot.py recordings/sim-measure-sort --repo-id local/sim-measure-sort

Failed episodes are not kept (their count is reported). The gripper gauge is calibrated once
on simulated reference blocks first, the way the real one is. --no-video skips rendering
(no OpenGL needed) - state, action and labels only.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from core.recorder import Dataset, EpisodeRecorder  # noqa: E402
from core.robot_profiles import PROFILES  # noqa: E402
from core.sim_expert import (  # noqa: E402
    DEFAULT_FPS,
    SIZE_THRESHOLD_MM,
    EpisodeCameras,
    MeasureSortExpert,
    instruction,
    pickable_targets,
)
from core.sim_robot import SimRobot  # noqa: E402
from core.sim_scene import (  # noqa: E402
    CAMERA_NAME,
    WRIST_CAMERA_NAME,
    build_scene,
    prune_scene_dir,
    reference_blocks,
)
from core.sim_skills import SimArm, calibrate_gauge  # noqa: E402

PROFILE = PROFILES["rebot_b601_dm"]


def calibrate(out_dir: str | None):
    model, info = build_scene(seed=0, objects=reference_blocks(), out_dir=out_dir)
    robot = SimRobot(model, PROFILE)
    robot.set_torque(True)
    robot.set_speed_percent(80)
    arm = SimArm(robot, info.physics_xml_path)
    arm.go_ready()
    return calibrate_gauge(arm, info.objects)


def generate(root: str, name: str, episodes: int, seed: int, threshold_mm: float, video: bool,
             size: tuple[int, int], scene_dir: str | None = None, log=print, objects: int = 3) -> dict:
    calibration = calibrate(scene_dir)
    slope, intercept = calibration.fit()
    log(f"gauge calibrated: width = {intercept:.2f} {slope:+.4f} x reading "
        f"(max residual {calibration.max_residual_mm():.3f} mm)")
    dataset = Dataset(root, name, list(PROFILE.joint_order), DEFAULT_FPS,
                      camera_key=CAMERA_NAME if video else None, robot_type=PROFILE.key,
                      extra_camera_keys=(WRIST_CAMERA_NAME,) if video else ())
    recorder = EpisodeRecorder(dataset)
    rng = np.random.default_rng(seed)
    kept, failed, wrong_bin = 0, 0, 0
    attempt = 0
    started = time.perf_counter()
    while kept < episodes:
        scene_seed = seed * 100_000 + attempt
        attempt += 1
        model, info = build_scene(seed=scene_seed, object_count=objects, out_dir=scene_dir)
        targets = pickable_targets(info)
        if not targets:
            continue
        target = targets[int(rng.integers(len(targets)))]
        robot = SimRobot(model, PROFILE)
        expert = MeasureSortExpert(robot, info, calibration, threshold_mm)
        cameras = EpisodeCameras(info.xml_path, size) if video else None
        recorder.start(instruction(target, threshold_mm))

        def tick(state, action, _cameras=cameras, _robot=robot):
            frames = _cameras.render(_robot.qpos()) if _cameras is not None else {}
            recorder.add_sample(state, action, frames.get(CAMERA_NAME),
                                extra_frames={k: v for k, v in frames.items() if k != CAMERA_NAME})

        try:
            result = expert.run(target, on_tick=tick)
        finally:
            if cameras is not None:
                cameras.close()
        if not result.success:
            recorder.discard()
            failed += 1
            log(f"  scene {scene_seed}: failed - {result.message}")
            continue
        labels = result.labels()
        labels["scene_seed"] = scene_seed
        recorder.finish(labels=labels)
        kept += 1
        wrong_bin += result.bin_chosen != result.bin_correct
        log(f"episode {kept}/{episodes}: {result.instruction}  W true {result.true_size_mm[1]:.1f}, "
            f"gauge {result.gauge_width_mm:.2f} mm -> {result.bin_chosen} bin ({result.frames} frames)")
        if attempt % 20 == 0:
            prune_scene_dir()
    summary = {"dataset": dataset.path, "episodes": kept, "failed": failed,
               "sorted_differently_from_truth": wrong_bin, "seconds": round(time.perf_counter() - started, 1)}
    with open(os.path.join(dataset.path, "generation.json"), "w", encoding="utf-8") as f:
        json.dump({**summary, "seed": seed, "threshold_mm": threshold_mm, "objects_per_scene": objects,
                   "gauge_calibration": calibration.to_dict()}, f, indent=2)
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--name", default="sim-measure-sort")
    parser.add_argument("--root", default="recordings")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--threshold-mm", type=float, default=SIZE_THRESHOLD_MM)
    parser.add_argument("--size", default="320x240", help="camera resolution, WxH")
    parser.add_argument("--objects", type=int, default=3,
                        help="objects per scene. 1 = nothing to choose between (for ACT, which takes no language "
                             "instruction); 3 = the instruction names one (for a language-conditioned VLA)")
    parser.add_argument("--no-video", action="store_true", help="no rendering: state, action and labels only")
    args = parser.parse_args()
    width, height = (int(v) for v in args.size.lower().split("x"))
    summary = generate(args.root, args.name, args.episodes, args.seed, args.threshold_mm,
                       not args.no_video, (width, height), objects=args.objects)
    print(json.dumps(summary, indent=2))
    return 0 if summary["episodes"] else 1


if __name__ == "__main__":
    sys.exit(main())
