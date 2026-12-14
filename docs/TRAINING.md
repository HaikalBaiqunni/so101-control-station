# Training a policy on the simulated measure-and-sort task

Step by step, from an empty checkout to a trained policy evaluated in the simulator. Written so it can be picked
up on another machine (e.g. the office RTX 4090 laptop). Nothing here touches the real robot.

The task: *measure the width of the object and sort it - under 40 mm into the blue bin, otherwise into the orange
bin.* A scripted expert (`core/sim_expert.py`) demonstrates it; the policy learns from those demonstrations.

> **Status:** steps 1 and 2 were run end to end (100 episodes generated and exported, loads back in LeRobot);
> step 4's runner is tested by replaying expert actions. On 2026-12-14 a 60-step smoke run went through every
> step (generate, export, train, evaluate) on the office RTX 4090 laptop with LeRobot 0.7.1; the step 3 command
> below is the one that ran. The first full ACT run (30k steps) followed the same day: **50% success** in the
> simulator - see "First full run" under step 4.

## 0. Setup (once)

```powershell
pip install -r requirements.txt
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu126
pip install "lerobot[dataset,training]" --extra-index-url https://download.pytorch.org/whl/cu126
```

`lerobot[training]` (it brings `accelerate`) is only needed to train; `lerobot-train` stops at start-up without it.

LeRobot needs a CUDA build of PyTorch to use the GPU (`python -c "import torch; print(torch.cuda.is_available())"`).
A plain `pip install lerobot` on Windows brings the CPU build, hence the CUDA index above. Checked on the office
machine (2026-12-14) in a separate conda env cloned from the GUI env: torch 2.14.1+cu126, LeRobot 0.7.1,
`cuda True` on the RTX 4090 laptop GPU.

**Laptops with two GPUs (Windows):** MuJoCo renders with whatever GPU Windows gives `python.exe`, by default the
integrated one. On the office laptop that was the Intel iGPU: about 80 ms per frame, so the generator took ~78 s
per episode instead of ~7 s (profiled: `mjr_render` + `mjr_readPixels` were 97% of the time; physics ~2 s).
Setting `python.exe` to High performance in Windows Settings > Display > Graphics did **not** change it there. What
worked is NVIDIA's Optimus override, set in the shell before running the generator or the evaluation:

```powershell
$env:SHIM_MCCOMPAT = "0x800000001"
```

With it the renderer reports `NVIDIA GeForce RTX 4090 Laptop GPU` and one episode takes 2.5 s instead of 73 s,
with identical output for the same seed.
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
lerobot-train --dataset.repo_id=local/sim-sort-1obj --dataset.root=outputs/lerobot/sim-sort-1obj --policy.type=act --policy.device=cuda --policy.push_to_hub=false --batch_size=8 --steps=30000 --save_freq=5000 --num_workers=2 --output_dir=outputs/train/act-sort --job_name=act-sort
```

Smoke-tested on LeRobot 0.7.1 (2026-12-14, 5 episodes, 60 steps, batch 8): about 11 steps/s on the RTX 4090
laptop GPU, 1.5 GB of GPU memory, loss 40 -> 5.3, checkpoint written and loaded back by step 4. Two things found:

- `--wandb.enable` no longer exists in 0.7.1 (logging moved to `--trackio.*`, off by default): leave it out.
- **Windows:** after saving a checkpoint LeRobot links `checkpoints/last` with a symlink, which needs Developer Mode
  (Settings > System > For developers) or an administrator shell. Without it the run stops with
  `WinError 1314` right after the first checkpoint - the checkpoint itself is saved. Where Developer Mode is locked
  (company laptops), run `python tools/lerobot_train_win.py` with the same arguments instead of `lerobot-train`: it
  keeps the symlink where allowed and otherwise copies the checkpoint to `checkpoints/last` (tested: two
  checkpoints, `last` written, run exits cleanly).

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

### First full run (2026-12-14, office RTX 4090 laptop)

Trained with `tools/lerobot_train_win.py`, the step 3 flags plus `--batch_size=32 --num_workers=4 --log_freq=500`,
on the 100-episode dataset (50,262 frames). 30,000 steps took 2 h 9 min (~4 steps/s, 4 GB GPU memory); loss
fell to 0.036 (L1 0.035). Data loading took about as long per step as the update (0.12 s vs 0.14 s), so more
`--num_workers` may help.

Evaluation, 20 episodes, `last` checkpoint: **success 0.50**, in any bin 0.60, sorted correctly given in a bin 0.83,
returned home 0.50. The 10 failures: 8 episodes where the object never reached a bin within 30 s, and 2 mis-sorts,
both near the 40 mm threshold (44.9 mm into blue, 36.7 mm into orange). Not yet looked into: watching the failure
videos, evaluating earlier checkpoints, more demonstrations.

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
