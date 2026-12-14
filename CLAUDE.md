# Project memo for Claude Code

SO-101 Control Station: a PySide6 + MuJoCo GUI for the SO-101 and reBot B601-DM arms. Open source and aimed at
beginners. The owner writes in Indonesian (casual); reply in Indonesian unless asked otherwise.

## Where the work stands (updated 2026-12-14)

Active goal: **train in simulation before the real robot, for the reBot B601-DM** - pick-and-place plus measuring
objects in mm, as a demo and research case: a **VLA / ACT policy for metrology** (the policy operates; a calibrated
camera and gripper gauge produce the numbers). Phase plan:

| Phase | What | State |
| --- | --- | --- |
| 1 | Simulation mode in the app (MuJoCo workcell, top camera) | merged (PR #4) |
| 2 | Measuring in sim: depth camera L x W x H, gripper gauge | merged (PR #5) |
| 3 | Scripted expert + dataset generator, wrist camera, Recorder extra cameras | merged (PR #6) |
| 4 | Dataset, training (ACT, then SmolVLA), policy runner | **in progress** - PR #7 has the tooling |
| 5 | Policy runner inside the GUI | not started (`core/sim_policy.py` is the headless version) |
| 6 | Real robot (RealSense, gauge blocks) | not started |

**Do next, in this order:**

1. `git pull` (PR #7, branch `claude/sim-train`, may still be open: merge or check it first).
2. `pip install "lerobot[dataset]" "lerobot[training]"` and check `torch.cuda.is_available()` (the office machine has
   an RTX 4090 laptop GPU; the home one a 4 GB GTX 1650).
3. Follow `docs/TRAINING.md`: generate (`tools/generate_sim_dataset.py`), export (`tools/export_lerobot.py`), train
   (`lerobot-train`), evaluate (`tools/eval_policy_sim.py`). Datasets and `outputs/` are not in git - regenerate
   (~12 min for 100 episodes; needs OpenGL).
4. **Nothing has been trained yet.** The `lerobot-train` flags in `docs/TRAINING.md` are untested: the one attempt
   stopped on a missing package. Run a ~60-step smoke test first, fix the guide where it is wrong, then train.
5. For SmolVLA the instruction must matter: the threshold is fixed at 40 mm, so a policy can ignore the words.
   Randomise it in `core/sim_expert.py` / the generator, generate with `--objects 3`, train `--policy.type=smolvla`
   (from `lerobot/smolvla_base`), evaluate with `--objects 3`.
6. Research direction and related work (FRAME, arXiv 2609.14219, is close prior work): `docs/RESEARCH_PLAN.md`.
   The owner wants to publish; the literature check so far is one quick pass, not a review.

## Facts that are easy to get wrong

- **Units.** Arm joints in degrees. Gripper 0..100 where 0 = open, 100 = closed; in the simulator 1 unit = 1 mm of
  jaw closure (100 mm gap fully open).
- **The simulator flatters everything.** Measured against ground truth: camera L/W ~0.5 mm mean error with
  stereo-like noise, gripper gauge ~0.1 mm after a 4-block calibration. Real numbers will be worse; do not present
  sim accuracy as a result about the real arm.
- **ACT takes no language.** Use `--objects 1` for ACT data. With 3 objects it cannot know which to take.
- **The expert measures, then sorts by the *measured* width** (gripper gauge), not the true one; labels in each
  episode's `meta.json` record true, camera and gauge size and the bin chosen vs correct.
- **The simulated arm touches objects only**: it passes through the table, bins and itself (its coarse collision
  hulls otherwise locked joint 1). Anything driving it must keep clear.
- **Jaw orientation**: jaws are symmetric (angle and angle + 180 deg grip the same). The expert picks the one that
  keeps joint 6 away from its +-180 deg stops; a fixed choice fails near the base.
- **Camera frames**: MuJoCo cameras look along -z with y up; `core/measure.py` uses the optical frame (x right,
  y down, z forward). `core/sim_camera.py` converts. A MuJoCo camera does not see geom group 4 (objects) unless the
  scene option enables it; the robot's collision hulls are group 3 and are hidden.
- **MuJoCo versions**: 3.11 locally, 3.17 on CI. `core/measure.py` deliberately does not use an edge correction
  (it made the bias worse; see its docstring).

## Working rules in this repo

- **Tests**: `python -m pytest -q` (about 490 tests, a few minutes). `tests/conftest.py` pins the Qt platform and
  `MUJOCO_GL=disable`, so tests never render; anything needing OpenGL is a script under `tools/`, not a test.
  `python -m ruff check .` must pass (CI runs lint, a smoke job and tests on Ubuntu and Windows, Python 3.10 and 3.12).
- **PySide memory leaks**: a lambda or closure that captures `self` and is stored in a worker's connection forms a
  cycle the garbage collector cannot see (it ran a CI runner out of memory once). Connect bound methods and
  disconnect after use. Heavy MuJoCo models: load them without visuals (`core/mjcf.py: load_without_visuals`).
- **Tests that open a window** must not trigger a modal dialog (it hangs); patch `QMessageBox` to fail fast, as
  `tests/test_sim_worker.py` does.
- **Git**: branch from `master`, open a PR, wait for CI. Merge the base branch in to resolve conflicts (never
  rebase or force-push). Do not commit datasets, `recordings/`, `outputs/` or anything with secrets.
- **Docs move with code**: README (user-facing), `CHANGELOG.md` (Unreleased), `docs/ARCHITECTURE.md` (module map).
- Inline Python in a shell that turns `\n` into a real newline (seen on the owner's Windows machine) breaks string
  literals: write a script file instead of a long `python -c`.

## Map of the simulation code

`core/sim_scene.py` (workcell, MjSpec) - `core/sim_robot.py` (physics in app units) - `core/sim_worker.py` (Qt
workers) - `core/measure.py` + `core/sim_camera.py` (depth to mm) - `core/sim_skills.py` (IK moves, gauge) -
`core/sim_expert.py` (the scripted demonstrator) - `core/sim_policy.py` (run a trained policy) - `core/recorder.py`
(episode format) - `tools/generate_sim_dataset.py`, `tools/export_lerobot.py`, `tools/eval_policy_sim.py`.
Full module map: `docs/ARCHITECTURE.md`.
