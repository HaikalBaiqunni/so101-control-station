"""
One lock around every OpenGL call the app makes (creating, rendering with and closing a
mujoco.Renderer).

The twin, each simulated camera and the policy runner render from their own threads, each with
its own GL context. On Windows with the NVIDIA driver, contexts being destroyed on two threads
while a third rendered deadlocked the whole app (seen on Disconnect after a policy run: the GUI
thread then blocked as well, "Not Responding"). Serialising the GL calls costs little - one GPU
does them one at a time anyway - and removes that interleaving.
"""
from __future__ import annotations

import threading

GL_LOCK = threading.RLock()
