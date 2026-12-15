"""
Qt workers for the simulated reBot B601-DM.

SimRobotWorker is a drop-in for DmRobotWorker: the same signals
(positions_updated / telemetry_updated / error / connection_changed) and the same
request_* methods, so MainWindow holds it in self.robot_worker and every existing
control path - jog, Cartesian jog, teaching playback, the leader relay, the recorder -
drives the simulation without knowing it is one. It owns the physics (core/sim_robot.py)
and runs it in real time on its own thread.

SimCameraWorker is a drop-in for the camera workers: it renders the scene's fixed
overhead camera from the simulator's latest state, in its own thread with its own
GL context, so the Camera panel can show it and the Recorder can film it.

SimRobotWorker can also hand the arm to a trained policy (request_run_policy): the scene goes
back to its start, and the policy drives the arm one control tick at a time, in real time when
inference keeps up, while the twin and the cameras show it. PolicyLoader loads the checkpoint
(torch, slow) off the GUI thread.

Each generated scene is written to an XML file (core/sim_scene.py); the twin and the
camera load that same file, and follow the simulator through snapshot().
"""
from __future__ import annotations

import queue
import threading
import time

import mujoco
import numpy as np
from PySide6.QtCore import QThread, Signal

from .gl_lock import GL_LOCK
from .robot_profiles import RobotProfile
from .sim_expert import SIZE_THRESHOLD_MM, EpisodeCameras, pickable_targets
from .sim_policy import DEFAULT_IMAGE_SIZE, MAX_EPISODE_S, PolicyRollout
from .sim_robot import HOME_APP, SimRobot
from .sim_scene import (
    CAMERA_NAME,
    CAMERA_SIZE,
    OBJECT_GROUP,
    WRIST_CAMERA_NAME,
    SceneInfo,
    build_scene,
    prune_scene_dir,
)

SIM_PORT = "sim"                 # what MainWindow passes as the "port" of a simulated follower
SIM_CAMERA_SOURCE = "sim:top"    # the Camera panel's source id for the overhead sim camera
SIM_WRIST_CAMERA_SOURCE = "sim:wrist"
SIM_CAMERA_SOURCES = {SIM_CAMERA_SOURCE: CAMERA_NAME, SIM_WRIST_CAMERA_SOURCE: WRIST_CAMERA_NAME}

POSITIONS_HZ = 60
TELEMETRY_HZ = 10
MAX_CATCH_UP_S = 0.1             # a stalled thread must not try to simulate a huge backlog at once


class SimBus:
    """The few things MainWindow reads from robot_worker.bus."""

    def __init__(self, ranges: dict[str, tuple[float, float]]):
        self._ranges = ranges
        self.calibration: dict = {}

    def deg_limits(self, name: str) -> tuple[float, float]:
        return self._ranges.get(name, (-180.0, 180.0))


class SimRobotWorker(QThread):
    positions_updated = Signal(dict)
    telemetry_updated = Signal(dict)
    error = Signal(str)
    connection_changed = Signal(bool)
    scene_ready = Signal(object)        # SceneInfo, each time a scene is (re)built
    policy_started = Signal(dict)       # {"target", "width_mm", "task"}
    policy_progress = Signal(float)     # simulated seconds into the episode
    policy_finished = Signal(object, str)   # RolloutResult (None if it did not finish), a message

    def __init__(self, profile: RobotProfile, seed: int | None = None, object_count: int = 3, parent=None):
        super().__init__(parent)
        self.profile = profile
        self.port = SIM_PORT
        self.bus: SimBus | None = None
        self.last_goals: dict[str, float] = {}
        self._seed = seed
        self._object_count = object_count
        self._commands: queue.Queue = queue.Queue()
        self._goals_lock = threading.Lock()
        self._pending_goals: dict[str, float] = {}
        self._snapshot_lock = threading.Lock()
        self._snapshot: tuple[int, str, np.ndarray] | None = None
        self._scene_id = 0
        self.scene: SceneInfo | None = None
        self._stop_requested = False
        self._rollout: PolicyRollout | None = None
        self._rollout_cameras = None
        self._rollout_speed = 0.0
        self.make_cameras = EpisodeCameras   # (xml path, (w, h)) -> cameras; tests swap in blank ones

    @property
    def policy_running(self) -> bool:
        return self._rollout is not None

    # -- thread-safe public API (call from the GUI thread) --------------------
    def request_goal(self, name: str, degrees: float) -> None:
        with self._goals_lock:
            self._pending_goals[name] = degrees
            self.last_goals[name] = degrees

    def request_torque(self, enabled: bool, name: str | None = None) -> None:
        self._commands.put(("torque", enabled))

    def request_speed_percent(self, percent: float) -> None:
        self._commands.put(("speed", float(percent)))

    def request_range(self, name: str, lo: float, hi: float) -> None:
        self._commands.put(("range", (name, float(lo), float(hi))))

    def request_new_scene(self, seed: int | None = None, object_count: int | None = None) -> None:
        if object_count is not None:
            self._commands.put(("objects", int(object_count)))
        self._commands.put(("scene", seed))

    def request_run_policy(self, policy, target_name: str | None = None, threshold_mm: float = SIZE_THRESHOLD_MM,
                           max_seconds: float = MAX_EPISODE_S, with_task: bool = True) -> None:
        """Reset the scene to its start (arm home, objects where they were placed) and let
        `policy` (core.sim_policy.LoadedPolicy) drive until it is done. Goals sent meanwhile are
        ignored; torque off, a new scene or request_stop_policy() end it early."""
        self._commands.put(("policy", (policy, target_name, threshold_mm, max_seconds, with_task)))

    def request_stop_policy(self) -> None:
        self._commands.put(("policy_stop", None))

    def snapshot(self) -> tuple[int, str, np.ndarray] | None:
        """(scene id, scene XML path, full qpos) of the latest simulated state - robot AND
        objects - for the twin and the camera to draw. None before the first scene."""
        with self._snapshot_lock:
            return self._snapshot

    def stop(self) -> None:
        self._stop_requested = True

    # -- worker thread body ----------------------------------------------------
    def _build(self, seed: int | None, keep_pose: dict[str, float] | None, torque: bool, speed: float):
        model, info = build_scene(seed=seed, object_count=self._object_count)
        prune_scene_dir()
        robot = SimRobot(model, self.profile, home=keep_pose)
        robot.set_speed_percent(speed)
        robot.set_torque(torque)
        self._scene_id += 1
        self.scene = info
        with self._goals_lock:
            self._pending_goals.clear()
            self.last_goals = robot.goals() if torque else {}
        self.scene_ready.emit(info)
        return robot

    def _start_policy(self, robot: SimRobot, args) -> None:
        policy, target_name, threshold_mm, max_seconds, with_task = args
        self._end_policy(robot, None, "")
        targets = pickable_targets(self.scene) or list(self.scene.objects)
        target = next((o for o in targets if o.name == target_name), targets[0] if targets else None)
        if target is None:
            self.policy_finished.emit(None, "the scene has no object to work on")
            return
        try:
            cameras = self.make_cameras(self.scene.xml_path, getattr(policy, "image_size", DEFAULT_IMAGE_SIZE))
        except Exception as exc:
            self.policy_finished.emit(None, f"the policy's cameras could not render: {exc}")
            return
        self._rollout_speed = robot.speed_percent
        robot.reset(HOME_APP)
        with self._goals_lock:
            self._pending_goals.clear()
        self._rollout_cameras = cameras
        self._rollout = PolicyRollout(policy, robot, target, cameras, threshold_mm,
                                      max_seconds=max_seconds, with_task=with_task)
        self.policy_started.emit({"target": target.name, "width_mm": target.width_mm, "task": self._rollout.task})

    def _end_policy(self, robot: SimRobot, result, message: str) -> None:
        if self._rollout is None:
            return
        self._rollout = None
        if self._rollout_cameras is not None:
            try:
                self._rollout_cameras.close()
            except Exception:
                pass
            self._rollout_cameras = None
        robot.set_speed_percent(self._rollout_speed)
        with self._goals_lock:
            self._pending_goals.clear()
            self.last_goals = robot.goals() if robot.torque_on else {}
        self.policy_finished.emit(result, message)

    def _publish(self, robot: SimRobot) -> None:
        with self._snapshot_lock:
            self._snapshot = (self._scene_id, self.scene.xml_path, robot.qpos())

    def run(self) -> None:
        try:
            robot = self._build(self._seed, None, torque=False, speed=30.0)
        except Exception as exc:   # a broken model must not take the GUI with it
            self.error.emit(f"simulation could not start: {exc}")
            self.connection_changed.emit(False)
            return
        self.bus = SimBus(dict(robot.app_ranges))
        self._publish(robot)
        self.connection_changed.emit(True)

        last = time.perf_counter()
        next_positions = next_telemetry = last
        while not self._stop_requested:
            while True:
                try:
                    kind, value = self._commands.get_nowait()
                except queue.Empty:
                    break
                if kind == "torque":
                    if not value:
                        self._end_policy(robot, None, "stopped: torque off")
                    robot.set_torque(value)
                    if value:
                        with self._goals_lock:
                            self.last_goals = robot.goals()
                elif kind == "speed":
                    if self._rollout is not None:
                        self._rollout_speed = value   # the policy runs at full speed; restored after
                    else:
                        robot.set_speed_percent(value)
                elif kind == "range":
                    robot.set_range(*value)
                    self.bus = SimBus(dict(robot.app_ranges))
                elif kind == "objects":
                    self._object_count = max(1, value)
                elif kind == "policy":
                    self._start_policy(robot, value)
                    last = time.perf_counter()
                elif kind == "policy_stop":
                    self._end_policy(robot, None, "stopped")
                elif kind == "scene":
                    self._end_policy(robot, None, "stopped: new scene")
                    try:
                        robot = self._build(value, robot.positions(), robot.torque_on, robot.speed_percent)
                    except Exception as exc:
                        self.error.emit(f"new scene failed: {exc}")
            with self._goals_lock:
                goals, self._pending_goals = self._pending_goals, {}
            if goals and robot.torque_on and self._rollout is None:
                robot.set_goals(goals)

            now = time.perf_counter()
            if self._rollout is not None:
                # one control tick per 1/fps of wall time; slower if inference cannot keep up
                if now - last >= self._rollout.dt:
                    last = now
                    try:
                        done = self._rollout.step()
                    except Exception as exc:
                        self._end_policy(robot, None, f"the policy failed: {exc}")
                    else:
                        self.policy_progress.emit(self._rollout.seconds)
                        if done:
                            self._end_policy(robot, self._rollout.result(), "")
            else:
                elapsed = min(MAX_CATCH_UP_S, now - last)
                last = now
                if elapsed > 0:
                    robot.step(elapsed)
            self._publish(robot)

            if now >= next_positions:
                next_positions = now + 1.0 / POSITIONS_HZ
                self.positions_updated.emit(robot.positions())
            if now >= next_telemetry:
                next_telemetry = now + 1.0 / TELEMETRY_HZ
                self.telemetry_updated.emit(robot.telemetry())
            time.sleep(0.002)

        self._end_policy(robot, None, "stopped: simulation closed")
        self.connection_changed.emit(False)


class PolicyLoader(QThread):
    """Loads a LeRobot checkpoint (core.sim_policy.LoadedPolicy) off the GUI thread: importing
    torch and moving the weights to the GPU takes seconds."""

    loaded = Signal(object)
    failed = Signal(str)

    def __init__(self, checkpoint: str, device: str | None = None, parent=None):
        super().__init__(parent)
        self.checkpoint = checkpoint
        self.device = device

    def run(self) -> None:
        try:
            from .sim_policy import ThreadBoundPolicy

            policy = ThreadBoundPolicy(self.checkpoint, self.device)
        except ImportError as exc:
            self.failed.emit(f"needs PyTorch and LeRobot in this Python ({exc.name or exc}); "
                             "see docs/TRAINING.md, step 0")
        except Exception as exc:
            self.failed.emit(f"could not load {self.checkpoint}: {exc}")
        else:
            self.loaded.emit(policy)


class SimCameraWorker(QThread):
    """A camera of the running simulation (the overhead one by default, or the wrist's), as a camera source."""

    frame_ready = Signal(np.ndarray)   # RGB uint8 HxWx3
    error = Signal(str)
    started_ok = Signal()

    def __init__(self, sim: SimRobotWorker, fps: int = 30, parent=None, camera: str = CAMERA_NAME):
        super().__init__(parent)
        self.sim = sim
        self.camera = camera
        self.fps = fps
        self._stop_requested = False

    def stop(self) -> None:
        self._stop_requested = True

    def run(self) -> None:
        model = data = renderer = None
        option = mujoco.MjvOption()
        mujoco.mjv_defaultOption(option)
        option.geomgroup[3] = 0               # the robot's coarse collision hulls
        option.geomgroup[OBJECT_GROUP] = 1    # the objects
        scene_id = None
        period = 1.0 / max(1, self.fps)
        announced = False
        try:
            while not self._stop_requested:
                t0 = time.perf_counter()
                snap = self.sim.snapshot()
                if snap is not None:
                    sid, path, qpos = snap
                    if sid != scene_id:
                        if renderer is not None:
                            with GL_LOCK:
                                renderer.close()
                        model = mujoco.MjModel.from_xml_path(path)
                        data = mujoco.MjData(model)
                        width, height = CAMERA_SIZE
                        with GL_LOCK:
                            renderer = mujoco.Renderer(model, height=height, width=width)
                        scene_id = sid
                    if qpos.shape[0] == model.nq:
                        data.qpos[:] = qpos
                        mujoco.mj_forward(model, data)
                        with GL_LOCK:
                            renderer.update_scene(data, camera=self.camera, scene_option=option)
                            frame = renderer.render().copy()
                        self.frame_ready.emit(frame)
                        if not announced:
                            self.started_ok.emit()
                            announced = True
                time.sleep(max(0.0, period - (time.perf_counter() - t0)))
        except Exception as exc:
            self.error.emit(f"simulation camera: {exc}")
        finally:
            if renderer is not None:
                with GL_LOCK:
                    renderer.close()
