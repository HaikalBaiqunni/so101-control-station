# Architecture

For contributors, and for anyone wanting to reuse a piece of this in their own
tooling. For a narrative engineering write-up with diagrams, see
[technical-report.html](technical-report.html) (bilingual EN/JA).

## Design constraint that shaped everything

**No LeRobot dependency.** The register map, sign-magnitude encoding and
calibration algorithm were verified directly against LeRobot's own
`lerobot/motors/motors_bus.py`, `lerobot/motors/feetech/{tables.py,feetech.py}`
and `lerobot/robots/so_follower/so_follower.py` (Apache-2.0), then
**re-implemented standalone** rather than imported.

The reason is the target audience: someone learning physical AI on a bare
machine. `pip install lerobot` pulls PyTorch and a full dataset/training
stack. This app installs in a couple of minutes and needs
`feetech-servo-sdk` + `pyserial` to talk to hardware.

The cost is that upstream register-table changes don't propagate
automatically. That trade is deliberate. Calibration files stay
byte-compatible in both directions, which is the interop that actually
matters.

## Module map

```
core/
  servo_bus.py         Feetech STS3215 register-level driver. Register table,
                       sign-magnitude codec, GroupSyncRead/Write batching,
                       degree<->tick conversion, the safety clamp, the
                       calibration primitives, and first-time id/baud setup.
  workers.py           RobotWorker (60 Hz control loop), CameraWorker,
                       GamepadWorker.
  calibration_worker.py  The reset -> homing -> record -> write sequence,
                       driven step-by-step by the GUI instead of blocking
                       input() prompts.
  setup_worker.py      Bus scanning and servo id/baudrate assignment - the
                       in-GUI equivalent of lerobot-setup-motors.
  gl_lock.py           GL_LOCK: one lock around every mujoco.Renderer create /
                       render / close, on any thread (an NVIDIA deadlock otherwise).
  digital_twin.py      MuJoCo model/render wrapper. Degree- AND fraction-based
                       joint setters (see CALIBRATION.md for why both).
  twin_worker.py       The twin's render loop on its own QThread, 15 fps.
  camera_enum.py       Human-readable camera names (pygrabber, cv2 fallback).
  session_logger.py    Timestamped markdown debug log under logs/.
  kinematics.py        Cartesian kinematics on the twin's MJCF: TCP pose, Jacobian,
                       resolved-rate jog step in the World or Tool frame,
                       per-axis reachability, goal-seeking pose IK.
                       Private MjModel, no GL.
  sim_scene.py         The simulated B601-DM workcell (MjSpec): table, random
                       objects with ground-truth sizes, bins, overhead camera,
                       finger pads, gravity compensation. Written to an XML the
                       twin and the sim camera load too.
  sim_robot.py         Physics of that scene in the app's units (the twin's
                       fraction mapping), POS_VEL-style speed cap, torque on/off.
  sim_worker.py        SimRobotWorker (a drop-in for DmRobotWorker; also runs a
                       policy rollout live), SimCameraWorker (a camera source
                       rendering the top camera), PolicyLoader (checkpoint, off
                       the GUI thread).
  measure.py           L x W x H in mm of every object on a table from one overhead
                       depth image: RANSAC table plane, height mask, blobs,
                       footprint rectangle. Knows nothing of where the depth
                       came from (simulator now, RealSense later).
  sim_camera.py        GPU-free depth from a MuJoCo camera by ray casting
                       (mj_multiRay), a stereo-like noise model, and
                       SimDepthCamera for measuring a snapshot of the running sim.
  sim_skills.py        Scripted top-down motions on SimRobot (IK moves, straight
                       descents) and the app's GripperGauge run against the
                       physics; gauge calibration on reference blocks.
  sim_expert.py        The scripted measure-and-sort expert (look, reach, gauge,
                       grip, sort, home) at a fixed control rate, for training
                       demonstrations; optional top + wrist RGB via OpenGL.

ui/
  main_window.py       Wires everything together. Owns control-source
                       arbitration, the teach/playback state machine, the
                       telemetry CSV writer and the calibration guidance
                       dialog.
  setup_panel.py       Setup › Motors and ids (SO-101). Also exports describe_ports() and the port-combo
                       helpers used by every other port dropdown.
  calibration_panel.py Setup › Calibration (SO-101). Sequential step gating + live min/pos/max table.
  connection_panel.py  Connection card: port/calibration/connect/torque.
  control_source_panel.py  Manual/Gamepad/Leader/Keyboard selector.
  jog_panel.py         The JAKA-style Jog panel: Joint/World/Tool selector,
                       speed and step, the Cartesian page (pose readout,
                       per-axis reachability). Emits (mode, axis, direction).
  joint_panel.py       The joint page inside the Jog panel: hold-to-jog rows,
                       typed entry that commits on Enter.
  teaching_panel.py    Waypoint list + record/reorder/play/save.
  keyboard_jog_panel.py  Key-cap layout that lights up while keys are held.
  gamepad_panel.py     Gamepad status + mapping legend.
  telemetry_panel.py   Telemetry drawer. Table/Graph tabs, unit conversion, CSV toggle.
  twin_panel.py        Twin display.
  camera_panel.py      Camera display + device picker.
  camera_measure_panel.py  "Size from camera" in the Measure task: annotated
                       depth picture and a measured-vs-true table.
  policy_panel.py      Policy task: load a checkpoint, run it on the simulated
                       arm, table of runs.
  style.py             Dark QSS theme (palette, pill buttons, floating-card look).
  top_bar.py           Floating top bar (robot picker, chips, drawers, Stop) and ShellHost.
  stage_view.py        The stage: full-bleed twin + floating cards (drag, minimise to
                       tabs, overlap resolution, saved layout).
  setup_hub.py         Setup hub: section list + pages (per-robot Calibration etc.).
  dm_setup_panel.py    B601-DM CAN-id workflow. dm_calibration_page.py: its sweep cards.
  dm_tune_panel.py     Tune drawer: mode, MIT kp/kd, presets, tracking, nudge.
  tracking_chart.py    Commanded-vs-measured chart and step-response metrics.
  data_logs_page.py    Setup › Data and logs.
  command_palette.py   Ctrl+K palette (navigation/view/source/calibration only).
  about_dialog.py      Creator, version, tech stack.
  icons.py             Line icons drawn with QPainter (no image assets).
  toggle_switch.py     QCheckBox drawn as a switch.

tests/                 Pure-logic tests: encoding, unit conversion, waypoint
                       validation, kinematics, and the jog panel/engine (driven by a
                       fake clock). No hardware required.
```

## Threading model

**Every piece of blocking I/O runs on its own `QThread`.** The GUI thread never
waits on a servo, a camera or a render.

```
RobotWorker (follower)  ──positions_updated (60 Hz)──┐
RobotWorker (leader)    ──positions_updated (60 Hz)──┤
                                                     ├──> MainWindow.current_positions
                                                     │        (cheap dict merge only)
                                                     │
                    QTimer @ 30 Hz ──_refresh_ui()───┘
                                          │
                                          ├──> JointPanel widgets
                                          └──> TwinWorker.set_fractions()

TwinWorker   ──frame_ready (15 fps)──> TwinPanel
CameraWorker ──frame_ready (20 fps)──> CameraPanel
RobotWorker  ──telemetry_updated (10 Hz)──> TelemetryPanel + CSV
```

### Why the rates are what they are

| Loop | Rate | Reason |
|---|---|---|
| Robot poll/write | 60 Hz | Matches `lerobot-teleoperate`. Only achievable because reads/writes are batched into single `GroupSyncRead`/`GroupSyncWrite` transactions; one round trip per joint at 20 Hz was the visible lag against the CLI. |
| UI refresh | 30 Hz | The custom-styled sliders make each `setValue()` a real repaint (~5 ms for all six). Decoupling "data arrives" from "widgets repaint" is what stops the main thread falling behind with both a leader and a follower streaming. |
| Twin render | 15 fps | A single `render()` costs 40–90 ms. On the main thread it would stall the event loop and make everything feel laggy even though the control loop is fine. |
| Telemetry | 10 Hz | Diagnostics. Its two extra bus transactions have no business competing with the control loop. |
| Playback tick | 30 Hz | One interpolated goal per tick, quintic minimum-jerk eased. |

### Worker shutdown

Stopping a worker only flips a flag; the OS thread stays alive briefly after.
Dropping the last Python reference to a still-running `QThread` makes PySide6
destroy it out from under itself — a hard Qt abort. `MainWindow._retire_worker()`
holds a reference in `_shutting_down_workers` until `finished` actually fires.

It never calls `wait()` while the app is running: on a flaky USB connection a
read can sit blocked inside the SDK until it times out, and waiting for that
on the GUI thread is a freeze. **Except at shutdown** — `closeEvent()` does
wait, because there's no event loop left to deliver the `finished` signals
that would otherwise release the references.

## Control-source arbitration

Four sources can command the arm: manual (the Jog panel), gamepad, keyboard jog,
leader arm. **Exactly one is live at a time**, selected by radio button, so
inputs can never fight each other.

They funnel into one place, `MainWindow.current_positions`, which is also what
the twin, the telemetry watch and waypoint recording read from. That's why
"record a waypoint" doesn't care how the arm got to the pose.

Playback locks out all four while a sequence runs.

## Safety layers

1. **Connect refuses to run without a calibration file.** No "just
   let me move it" escape hatch.
2. **`write_goals_deg()` clamps** every commanded position to the calibrated
   `range_min`/`range_max`, in raw ticks, before anything reaches a servo.
3. **Jog accumulators clamp too**, so holding a key against a limit doesn't
   build a phantom offset.
4. **Torque-on seeds `Goal_Position` with the current measured pose** first,
   so re-enabling torque holds still instead of lurching toward a stale target
   at the servo firmware's own uncontrolled max speed.
5. **Id assignment requires exactly one servo on the bus**, enforced by the UI.
6. **Calibration steps are gated in order**, and `finish` refuses to run
   without a completed recording pass.

## Adding a control source

1. Add it to `SOURCES` in `ui/control_source_panel.py` and give it a radio
   button.
2. Feed positions through `MainWindow._drive_joint_programmatically()` — it
   handles clamping, state update and the widget echo.
3. Gate your tick on `self.control_source == "<yours>"` **and**
   `self._playback_index is None`.

`_keyboard_jog_tick()` is the smallest complete example.

## Running the tests

```bash
pip install -r requirements-dev.txt
python -m pytest
```

They cover encoding/scaling maths, telemetry unit conversion and waypoint
validation — everything that's easy to get subtly wrong and impossible to
notice from the GUI. No hardware needed; `tests/conftest.py` pins Qt to the
offscreen platform.

Anything requiring a real servo is out of scope for CI and has to be verified
by hand on an arm.
