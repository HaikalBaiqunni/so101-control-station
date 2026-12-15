# Training a policy on the simulated measure-and-sort task

Step by step, from an empty checkout to a trained policy evaluated in the simulator. Written so it can be picked
up on another machine (e.g. the office RTX 4090 laptop). Nothing here touches the real robot.

The task: *measure the width of the object and sort it - under 40 mm into the blue bin, otherwise into the orange
bin.* A scripted expert (`core/sim_expert.py`) demonstrates it; the policy learns from those demonstrations.

> **Status:** steps 1 and 2 were run end to end (100 episodes generated and exported, loads back in LeRobot);
> step 4's runner is tested by replaying expert actions. **Training itself has not been run yet** - the first
> attempt stopped for a missing package (now in step 0), so the flags in step 3 are untested. Check them
> against `lerobot-train --help` for your LeRobot version, and expect to adjust.

## 0. Setup (once)

```powershell
pip install -r requirements.txt
pip install "lerobot[dataset]" "lerobot[training]"
```

`lerobot[training]` (it brings `accelerate`) is only needed to train; `lerobot-train` stops at start-up without it.

LeRobot needs a CUDA build of PyTorch to use the GPU (`python -c "import torch; print(torch.cuda.is_available())"`).
Rendering the cameras needs OpenGL, so run the generator and the evaluation on a machine with a display or a
GPU driver, not on a bare CI runner. On Windows, `torchcodec` may fail to load; LeRobot then falls back to PyAV
by itself - the message is harmless.

Datasets and training outputs are **not** in git (`recordings/` and `outputs/` are ignored). Regenerate them as
below, or copy the folders over.

## 1. Generate demonstrations

```powershell
python tools/generate_sim_dataset.py --episodes 100 --objects 1 --name sim-sort-1obj --seed 11
```

About 7 s per episode (~12 min for 100). `--objects 1` leaves nothing to choose between, which suits ACT (it takes
no language instruction). Use `--objects 3` for a scene where the instruction names one object - for a
language-conditioned policy such as SmolVLA. Failed episodes are dropped and counted in `generation.json`.

## 2. Convert to a LeRobotDataset

```powershell
python tools/export_lerobot.py recordings/sim-sort-1obj --repo-id local/sim-sort-1obj --root outputs/lerobot/sim-sort-1obj
```

Result (checked): 100 episodes, 50,263 frames at 30 fps, observations `state` (7), images `top` and `wrist` (240 x 320),
action (7), and the instruction as the task.

## 3. Train ACT

```powershell
lerobot-train --dataset.repo_id=local/sim-sort-1obj --dataset.root=outputs/lerobot/sim-sort-1obj --policy.type=act --policy.device=cuda --policy.push_to_hub=false --batch_size=8 --steps=30000 --save_freq=5000 --num_workers=2 --output_dir=outputs/train/act-sort --job_name=act-sort --wandb.enable=false
```

Sizing: on a 4 GB GTX 1650 keep `--batch_size` at 8 or below; on a 16 GB RTX 4090 laptop use 32 or more and raise
`--num_workers`. Checkpoints land in `outputs/train/act-sort/checkpoints/<step>/pretrained_model`. Resume with
`--resume=true --config_path=outputs/train/act-sort/checkpoints/last/pretrained_model/train_config.json`.

## 4. Evaluate in the simulator

```powershell
python tools/eval_policy_sim.py outputs/train/act-sort/checkpoints/last/pretrained_model --episodes 20 --objects 1 --videos --out outputs/eval/act-sort
```

Each episode is a fresh scene (seeds the generator never uses). Success is judged from the physics. Reported:
`success_rate` (object in the bin its true width calls for), `in_any_bin_rate` (did the task at all) and
`sorted_correctly_given_in_bin` (the metrology part). `--videos` saves top + wrist rollouts next to `eval.json`.

To watch a policy instead, run it in the app: **Policy** task, Simulation mode (README, *Run a trained policy*).
Start the app from the Python you trained in, so it has PyTorch and LeRobot.

## 5. Next: a language-conditioned policy

For SmolVLA the instruction must matter. The threshold is fixed at 40 mm today, so a policy can ignore the words.
Randomise the threshold in the instruction, generate with `--objects 3`, then train `--policy.type=smolvla` (start
from the pretrained `lerobot/smolvla_base`) on the larger GPU, and evaluate with `--objects 3`. See
`docs/RESEARCH_PLAN.md` for why and for the experiments that follow.

## Known limits

- The simulator flatters the measurement (see the README's accuracy table); a policy that works here is a
  necessary step, not evidence for the real arm.
- The expert is deterministic, so demonstrations are unusually clean; a real-teleoperation dataset will be noisier.
- ACT never sees the instruction: with `--objects 3` it cannot know which object to take. Use one object per scene.
