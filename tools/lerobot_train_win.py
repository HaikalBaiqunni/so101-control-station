"""Run `lerobot-train` on Windows without symlink rights.

After each checkpoint LeRobot points `checkpoints/last` at it with a symlink. Windows only allows that with
Developer Mode or an administrator shell (often locked on company laptops); otherwise the run stops with
WinError 1314 right after the first checkpoint. This wrapper keeps the symlink where it works and falls back to
a plain copy of the checkpoint folder, so `checkpoints/last/pretrained_model` (evaluation, `--resume`) still exists.

Usage: the same arguments as `lerobot-train`, e.g.
    python tools/lerobot_train_win.py --dataset.repo_id=local/x --policy.type=act ...
"""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

from lerobot.common import train_utils
from lerobot.scripts import lerobot_train


def update_last_checkpoint(checkpoint_dir: Path) -> None:
    try:
        train_utils.update_last_checkpoint(checkpoint_dir)
        return
    except OSError:
        pass  # no symlink rights: copy instead
    last = checkpoint_dir.parent / "last"
    if last.is_symlink() or last.is_file():
        last.unlink()
    elif last.exists():
        shutil.rmtree(last)
    shutil.copytree(checkpoint_dir, last)


lerobot_train.update_last_checkpoint = update_last_checkpoint

if __name__ == "__main__":
    sys.exit(lerobot_train.main())
