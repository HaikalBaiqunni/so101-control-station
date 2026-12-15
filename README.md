# SO-101 Control Station

[![CI](https://github.com/HaikalBaiqunni/so101-control-station/actions/workflows/ci.yml/badge.svg)](https://github.com/HaikalBaiqunni/so101-control-station/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/downloads/)

**One desktop app to set up, calibrate, jog and teleoperate two robot arms, with a live MuJoCo digital twin.**
It takes a Feetech **SO-101 / SO-ARM100** from *"I just opened the box"* to *"it's moving"*, and
drives the Damiao-based **reBot B601-DM** (with Seeed's Star Arm 102 leader) from the same window. Both are
real-hardware drivers, not simulations: the B601-DM follower, its gravity compensation, the Star Arm 102 leader relay
and the gripper caliper have all been run on a physical arm. No PyTorch, no `lerobot` install.

![The Workspace layout: a task rail, the MuJoCo digital twin and camera tiles, and the Operate panel with Connection, Control source and Jog](docs/screenshot_control.png)

*The Workspace layout on the SO-101: task rail, twin and camera tiles, and the Operate panel. No hardware connected in this shot.*

**The problem it solves:** getting a new SO-101 running normally means several terminal tools, a
calibration procedure driven by blocking `input()` prompts, and a full LeRobot + PyTorch install, all
before the arm has moved once. That is a lot of yak-shaving between a beginner and their first taste of
physical AI. This app collapses it into one workspace plus a Setup hub.

## Contents

[Tour](#tour) · [Quick start](#quick-start) · [Supported robots](#supported-robots) · [The layout](#the-layout) ·
[Driving a robot](#driving-a-robot) · [The reBot B601-DM](#the-rebot-b601-dm) ·
[Simulation](#simulation-rebot-b601-dm) · [Cameras](#cameras) ·
[Safety](#safety) · [Requirements](#requirements) · [Documentation](#documentation) ·
[Relationship to LeRobot](#relationship-to-lerobot) · [Known limitations](#known-limitations)

---

## Tour

Scripted tours of the layout. Only these recordings and screenshots were made without hardware (the poses and the
"online" chips in them are simulated); the app itself drives real robots.

**SO-101**: the Operate task with the twin following joint motion, the leader arm on standby with the ghost and
the alignment gate, the Teach, Record and Telemetry tasks (with Jog folded out underneath), two cameras side by
side and the twin expanded, then the Setup hub with the bus scan, guarded id assignment and the five-step
calibration wizard.

![Tour of the layout on the SO-101](docs/layout_tour_so101.gif)

**reBot B601-DM**: the same layout, plus the Measure task (the gripper as a live caliper: the big reading, the
green *Holding* latch, the Measure / Normal relay speed), the Tune task (MIT gains, presets, tracking chart,
nudge) and its own Setup hub with CAN-id assignment and the gripper and leader sweeps.

![Tour of the layout on the reBot B601-DM](docs/layout_tour_b601_dm.gif)

Want every screen walked through, in English or Japanese? See the illustrated
**[User Manual](https://haikalbaiqunni.github.io/so101-control-station/MANUAL.html)** (served via GitHub
Pages; the source is [docs/MANUAL.html](docs/MANUAL.html), which GitHub only shows as raw HTML).

---

## Quick start

```bash
git clone https://github.com/HaikalBaiqunni/so101-control-station.git
cd so101-control-station
python -m venv venv
```

Activate the environment (Windows, then Linux / macOS):

```bash
venv\Scripts\activate
```

```bash
source venv/bin/activate
```

```bash
pip install -r requirements.txt
python main.py
```

The digital twin loads by itself: models for both robots are bundled. **New to this? Read
[docs/GETTING_STARTED.md](docs/GETTING_STARTED.md)**, which walks the whole path from an unopened kit to a
moving arm and explains what each stage is for.

---

## Supported robots

Pick the robot in the top-left corner; everything else in the app follows.

| | **SO-101 / SO-ARM100** | **reBot B601-DM** |
|---|---|---|
| Motors | Feetech STS3215 on a serial bus | Damiao CAN motors (J4340P base, DM4310 wrist) |
| Leader for teleoperation | A second SO-101 (own port + calibration file) | Seeed Star Arm 102 (FashionStar UART servos, own USB port) |
| Setup | Bus scan, guarded id assignment, baudrate repair | CAN-id probe, assign and *Verify All*, motor state and PID |
| Calibration | Five-step LeRobot-compatible wizard | Read-only sweeps: follower gripper range, leader range |
| Motion control | Position goals | POS_VEL (default) or MIT with live-tunable kp / kd |
| Extras | Torque_Limit / Dead_Zone register writes | Tune task, gravity compensation |

The two are genuinely **different buses, protocols and vendor toolchains** end to end; only the GUI, the
twin and the jog engine are shared.

---

## The layout

Two layouts hold the same panels; no feature exists in only one of them.

**Workspace (default)**: nothing floats over the pictures.

| | |
|---|---|
| **Top bar** | Robot picker, status chips, the gripper width readout, search (**Ctrl+K**), About and **Stop**. |
| **Task rail** (left) | **Operate**, **Measure** (Gauge, B601-DM), **Teach** (Waypoints), **Record**, **Policy** (B601-DM simulation), **Tune** (B601-DM), **Telemetry**, **Setup**. One task at a time. |
| **Tiles** (middle) | The **Digital twin** and the **Cameras** side by side, with a draggable divider. **Expand** gives one tile (the twin, or a single camera) the whole middle; **Esc** or **Restore** brings the rest back. **View options** on the twin holds Ghost target, Axes, HUD overlay, the Camera tile switch, Reset View and the model file. |
| **Right panel** | Only what the task needs. Operate shows **Connection**, **Control source** and **Jog**; every other task shows its own tool, with **Jog** as a fold-out underneath so you can still move the arm while measuring, teaching or recording. Wide tools (Telemetry) widen the panel. |

**Classic**: the twin fills the window and the tools sit on it as floating cards, with drawers on the right
(described below). Switch with **Classic layout** at the bottom of the rail, or **Ctrl+K**, *Layout: switch to ...*;
the choice is saved and applies after a restart (the app offers to restart itself).

| | |
|---|---|
| **Top bar** | Robot picker, Follower / Leader / Torque / source chips, search (**Ctrl+K**), Waypoints, Telemetry, Tune and Gauge (B601-DM), Record, Setup, About, and a red **Stop** (follower torque off and back to Manual; **Ctrl+Shift+Space**). |
| **Floating cards** | **View** (Ghost target, Axes, HUD overlay, Camera, Reset View, model file), **Jog**, **Connection** + **Control source**, **Camera**. Drag by the handle, minimise to a tab with the **-** button, resize the camera from its corner. Cards never overlap each other or the top bar; if a small window leaves no room, View and Camera fold into their tab by themselves. Positions are saved; *Reset layout* restores them. |
| **Drawers** | **Waypoints**, **Telemetry**, **Tune**, **Record**, **Gauge**, **Policy** open on the right, one at a time. Below 1600 px wide the top-bar buttons show icons only. |
| **Setup hub** | **Motors and ids**, **Calibration**, **Inputs**, **Data and logs**, per robot. |
| **Command palette** | **Ctrl+K**: navigation, view toggles, control-source choice and the calibration dialogs. Nothing in it moves an arm. |
| **About** | Creator, version, licence and the tech stack with the versions installed on your machine. |

---

## Driving a robot

### Setting up an SO-101

**Motors and ids: give each servo an id.** Every STS3215 leaves the factory answering to **id 1**. Six of them
on one bus are electrically fine but logically identical, so nothing works until each has its own address.

![Setup hub, Motors and ids: bus scan, arm status checklist, guarded id assignment](docs/screenshot_setup.png)

- **Bus scan** across all eight Feetech baudrates and ids 0-20 (plus an opt-in 0-253 deep scan), so a servo
  someone previously reconfigured still turns up.
- **Arm status checklist**: which joints are present, missing, or on the wrong baudrate.
- **Guarded id assignment**: enabled only when the scan sees *exactly one* servo, because with several attached
  they would all take the new id at once. **Baudrate repair** for a servo left at something other than 1 Mbps.

This is the in-GUI equivalent of `lerobot-setup-motors`.

**Calibration: record what "middle" and "as far as it goes" mean.** Reproduces `lerobot-calibrate`'s exact
sequence (reset, half-turn homing, record range of motion, `wrist_roll` as a full continuous turn, write
limits) as **five step buttons that unlock in order**, with a live Min/Pos/Max table and a hint saying what to
do next. *Set middle* first shows the twin's own zero pose as a reference. It saves a `.json` in LeRobot's format
(by default in LeRobot's own folder), so files are interchangeable **both ways** with `lerobot-teleoperate` and
`lerobot-record`; see [docs/CALIBRATION.md](docs/CALIBRATION.md). It works for either **Follower** or **Leader** role.

### Control sources

Four interchangeable sources, so only one drives the arm at a time and inputs never fight:

- **Manual**: the Jog panel (below).
- **Keyboard**: hold `Q`/`A`, `W`/`S`, `E`/`D`, `R`/`F`, `T`/`G`, `Y`/`H`; on-screen keycaps light up while held. Keys
  held when the window loses focus release automatically, so nothing runs away.
- **Gamepad**: a standard Xbox-style controller.
- **Leader arm**: a second arm you move by hand drives the follower, like `lerobot-teleoperate`. The two arms are
  calibrated independently, so the relay maps by *fraction of each arm's own range*, not raw degrees.

**Engage teleop.** Choosing *Leader arm* only puts it on **standby**, and the leader's pose is drawn as the ghost.
The follower tracks the leader after an explicit **Engage**, allowed only when both arms are live, follower torque is
on and every arm joint is within a tolerance (default 10 degrees). Stop, torque off, a source change or either arm
disconnecting ends it. A gripper-invert switch and a per-joint **Relay trim** cover what a swept range can never say
on its own.

### Jog

Pick a mode, then **hold a button** to move; let go and it stops.

| Mode | The buttons move... |
|---|---|
| **Joint** | one joint at a time, with a typed-entry box for an exact angle |
| **World** | the tool centre point along **X / Y / Z** and about **Rx / Ry / Rz**, in directions fixed to the robot base |
| **Tool** | the same six in the *gripper's own* frame, so **+Z is always "along the approach axis"** |

- **Speed** (a deliberately slow 30 % by default) is one slider. It scales jog speed and, on the B601-DM, also caps
  how fast the follower chases any target (POS_VEL: 30 % = 0.3 rad/s, never above 0.8 rad/s; MIT: how fast the
  setpoint ramps), so teleop and waypoint playback slow down with it. **Step**: *Continuous*, or one fixed move per press.
- Every joint row has a **range bar** (blue = position inside the calibrated range, cyan tick = the commanded target),
  and Joint mode shows the live **TCP pose** in the world frame.
- **Cartesian jogging is built on the twin's own MJCF** (MuJoCo Jacobian, damped least squares), so World / Tool need
  a twin loaded; Joint mode always works. Held against a joint limit, the arm slides along the workspace boundary
  instead of stalling, and near a singularity the speed is reduced and the panel says so.
- **A 5-joint arm cannot do every direction.** The SO-101 has five joints that place the tool, so at any pose at least
  one of the six directions is only partly reachable. Those buttons are drawn **dashed** with a tooltip; pressing one
  still does the best the arm can. The 6-joint reBot has no such limit away from singularities.

> **Cartesian distances are measured on the twin model.** Each joint is mapped through "fraction of its own
> calibrated range" onto the model (see [docs/CALIBRATION.md](docs/CALIBRATION.md)), so if a real joint's span differs
> from the model's, real-world distances scale with it. Joint jogging is unaffected. Treat the mm readout as the
> twin's, and check the first Cartesian moves at low speed.

### Digital twin, teaching, telemetry

- **Digital twin**: a MuJoCo render mirroring the live pose, on its own thread so a slow render never lags the control
  loop, and rendered at the window's own resolution. **Mouse-orbitable**: left-drag orbits, right-drag (or
  Shift+left) pans, scroll zooms, double-click or *Reset View* returns to the default. Options in **View options** (twin tile):
  - **Ghost target**: a translucent copy of the arm at where it is *heading* (the playing or selected waypoint, a jog
    target, or the leader's pose on standby). Hidden when it would sit on top of the real arm.
  - **Axes**: the **World** triad at the base and the **Tool** triad on the gripper tip; the frame the jog acts in is
    drawn thick.
  - **HUD overlay**: load and temperature bars per joint painted on the render.
- **Teach** (the Waypoints drawer in Classic): record the current pose however it got there (hand-guided with torque off, leader-driven, or
  jogged), reorder, and play back at a capped, quintic-eased speed. **Record Grip** records the gripper at its
  calibrated limit instead of the contact position, so a holding waypoint has real closing force behind it. Per-waypoint
  delays, loop, and `.json` save / load.
- **Telemetry** (a drawer in Classic): current, load, velocity, voltage and temperature per joint at about 10 Hz, as a table or a
  live graph, with CSV capture and a live cross-check that differentiates `Present_Position` against the reported
  `Present_Velocity`, so you can confirm the unit on *your* hardware instead of trusting a datasheet.
- **Record** (the Recorder drawer in Classic): records demonstration **episodes** for imitation learning while you teleoperate. Name a
  dataset, type the task, press **Record episode**; at 30 fps it samples the follower's measured joints (`state`),
  the commanded goals (`action`) and the running camera, and saves on **Stop and save** or at the chosen maximum
  length. **Discard** drops the take; so do Stop, a follower disconnect or stopping the camera mid-take. Frames the
  camera failed to deliver in time are counted and flagged per episode. Recording is read-only: it never moves a
  robot. Episodes land in `recordings/<dataset>/episode_NNNNNN/` (`data.npz`, `meta.json`, `front.mp4`); turn them
  into a real LeRobot v3 dataset in an environment that has `lerobot[dataset]`:

  ```bash
  python tools/export_lerobot.py recordings/my-dataset --repo-id local/my-dataset
  ```

  A dataset keeps one robot, one frame rate and one camera setup, and the Recorder refuses to mix them. One camera
  per take for now.
- **Gripper gauge** (the Measure task, B601-DM; the Gauge drawer in Classic): uses the linear-slide gripper as a rough caliper. Calibrate once: measure the
  closed jaws (0 mm) and one or more gauge blocks; the app fits `width = a + b x angle` and shows how far each block
  misses the line. Then put an object between the jaws and press **Measure object**: the jaws creep shut at 12 deg/s,
  stop on contact (the jaw stalls while the target keeps leading), read the angle, release, and repeat for the chosen
  number of passes, always approaching from the same side. The result is a width with the spread between passes.
  The force is capped by construction: the target never leads the jaw by more than the **Preload** angle, so in MIT
  mode the push is at most `kp x Preload` (shown in N*m, and refused above 1.5 N*m). It runs only with torque ON, in
  MIT mode, with the control source on Manual, after the gripper range was calibrated; Stop, torque off, a disconnect,
  stale position feedback or changing the control source abort it, and nothing else can command the gripper meanwhile.
  Passes that disagree by more than 1 deg are rejected (friction fooled the contact detector), and a run where the
  jaws close all the way is reported as "nothing between the jaws", not as 0 mm. Expect roughly 0.5 to 1 mm with
  good references; backlash, a springy object or a tilted one all add error, and the accuracy has not yet been
  measured on a real gripper.
- **Session log**: every connect, disconnect, error and mode change plus a throttled position feed, to a timestamped
  markdown file under `logs/` (Setup, *Data and logs* opens the folder).

---

## The reBot B601-DM

Switch the Robot picker to **reBot B601-DM**: the app swaps the twin's MJCF, rebuilds Jog for the new joint
set and reconfigures Setup for Damiao's CAN-id workflow. The jog engine, twin and everything in the previous section
work the same, because the Damiao worker exposes the identical `request_goal` / `request_torque` interface.

### Follower

- **Setup, Motors and ids**: connect one motor at a time over the same USB-serial adapter Damiao's own DM_Tools uses,
  *Probe* it, give it a unique id and master id (saved to flash), then **Verify All** confirms every motor answers with
  the whole arm wired. Every Damiao motor ships with the same default id, so several on one bus can't be addressed
  until each has its own. No hot-plugging: cut power before touching the XT30 connectors.
- **Torque on / off** seeds each motor with its own measured position before arming, so re-enabling holds still.
- **Gripper range calibration** (*Calibrate gripper range...*, Connection panel, or Setup, Calibration): sweep the real
  jaw's open / closed travel by hand with torque off. It replaces an assumed default that once let a held jog drive the
  motor past its real stop until a fuse blew, and refuses to run while torque is on.
- **Auto-measure gripper range** (Setup, Calibration): with torque ON, MIT mode and Control source Manual, the
  gripper creeps to one end, then the other, by itself. The push is capped at kp x Preload (the Gripper gauge tab's
  setting, 1.5 N*m ceiling) and a jaw that stops moving while the target runs ahead counts as the end of travel.
  It looks at most 360 deg either way, fails rather than pushes on, and saves and applies the range it found.
  Stop, torque off, Cancel or a disconnect abort it and leave the saved range untouched.
- **Gripper as a live caliper.** Once the Gripper gauge is calibrated, the jaw opening is shown in mm in large type
  in the top bar (and in the Gauge tab) all the time, so you can measure by driving the gripper with the leader.
  - *Contact latch:* when the leader keeps squeezing (more than 3 deg past the jaw) but the jaw has stopped (under
    4 deg/s for 0.2 s), the width is latched as the object size, the readout turns green ("Holding") and the app beeps
    once (checkbox in the Gauge tab). It releases when you back off or the jaw opens.
  - *Speed mode* (Gauge tab): **Measure** (default) is the gentle behaviour below; **Normal** follows the leader at
    full speed with no slowing on contact (the setpoint lead is only capped at 8 N*m / kp), for ordinary pick-and-place.
  - *Squeeze limit (Measure mode):* the relay follows the leader at full speed while the jaws move freely (target lead up to
    4 N*m / kp). Once the jaw slows down, the lead shrinks toward the Break-away push, never above 1.5 N*m, so
    closing the leader fully cannot crush the object.
  - *Accuracy:* the reading is the encoder angle converted with the gauge-block fit, pad to pad. A rough engineering
    estimate is a few tenths of a mm accuracy and about 0.1 mm repeatability with a consistent approach; this has not
    been measured on a real gripper yet. It is a coarse caliper, not a replacement for a scale-equipped measuring
    gripper (those reach micrometres).

### Motion control and the Tune task

Two modes, chosen in the **Tune** task (the mode applies on the next Connect):

- **POS_VEL** (default): the motor's own position / velocity loop. The safe choice.
- **MIT**: stiffness and damping (`kp`, `kd`) sent with every command. More responsive and compliant, but the gains
  have to be tuned on the real arm. **kp / kd retune the arm live**, with no reconnect and no torque cycling.

Everything for tuning MIT lives in the Tune task:

- **Gain presets**: save, load and delete named kp / kd sets. Built in: *Gentle start* (default, safe) and *Holding
  start* (stiffer, a first guess for joints that carry load; **not validated on every arm**, so load it with the arm
  supported and a hand near Stop).
- **Tracking chart**: commanded vs measured position for a chosen joint over the last 10 s, with peak error, settle time
  and overshoot of the latest step. It only reads data.
- **Nudge +/-5 degrees**: enabled only with the follower connected, torque on, Manual control and no teleop or playback.
- **Setpoint ramp**: in MIT the commanded setpoint moves toward a target at the Speed-slider rate (30 % = 90 deg/s)
  instead of jumping, so a far target is approached smoothly. The gripper is exempt.
- **Gravity compensation**: in MIT the motor only receives kp / kd, so a loaded joint sags by about *torque / kp*. This
  sends the arm's own weight, computed from the MuJoCo model, as feed-forward torque instead. It is **off at every
  start** and unlocks only after **Check gravity model** shows the model's holding torques agree in sign and rough size
  with the motors' own torque feedback (a flipped sign convention keeps it locked). It ramps in over a few seconds, is
  capped per joint (12 N*m for joints 1-3, 4 N*m for joints 4-6, none for the gripper), applies only to joints the check
  verified, and switches itself off on Stop, torque off or a disconnect. Tried on a real B601-DM: with it on, the loaded
  joints no longer sag.

### Leader: Star Arm 102

The B601-DM's matched leader is a *completely different* device from the follower: UART FashionStar smart servos
(`motorbridge-smart-servo`), not Damiao CAN.

- It connects over its own USB-serial port and needs **no calibration file**: its zero lives in the servo's own flash
  after a one-time `set_origin_point()` (the equivalent of `lerobot-calibrate`'s step for this leader).
- **Calibrate leader...** sweeps every joint's real range by hand. The vendor defaults turned out to be wrong for the
  real unit (up to about 1.75x off on `wrist_roll`), and LeRobot's own calibration CLI never measures this either.
- It is relayed by *fraction of each arm's own calibrated range*, with the same **Engage teleop** gate, a gripper-invert
  switch for the one thing a swept range can't say (which extreme is open), and **Relay trim**.

---

## Simulation (reBot B601-DM)

A MuJoCo copy of the B601-DM on a table, for trying things - and, next, for generating training data - without
the real arm. On the Connection card, turn on **Simulation (MuJoCo, no hardware)** and press **Connect**.

- **The same app, a simulated follower.** The simulator sits behind the same interface as the real Damiao worker,
  so Jog (Joint / World / Tool), teaching playback, the leader relay and the Recorder all drive it unchanged. It
  speaks the real arm's units and directions (gripper 0 = open, 100 = closed) and approaches goals at the Speed
  slider's velocity cap, like the motors' POS_VEL mode.
- **A workcell to pick in.** A table, three objects of random shape (boxes, cylinders), size and colour, and two
  bins. **New scene** re-randomises the objects and keeps the arm's pose. The card lists each object's true size
  (length x width x height, mm) - the ground truth a measurement can be checked against.
- **An overhead camera and a wrist camera.** In the Camera panel pick **Simulation - top camera** (fixed, 70 cm
  above the table, looking straight down) or **Simulation - wrist camera** (on the gripper, looking between the
  fingers). Started in the first camera, it is what the Recorder films.
- **Real physics, not a preview.** Objects rest, slide and are grasped. A scripted top-down grasp lifts every object
  of several random scenes in the test suite.
- **Measuring sizes in mm.** In **Measure**, *Size from camera* measures every object on the table from the overhead
  depth camera - length x width (the footprint's smallest enclosing rectangle, so a cylinder reads its diameter
  twice) and height above the table - and lists them next to the scene's true sizes. No camera-to-robot
  calibration is needed for this: sizes come from the depth geometry alone (`core/measure.py`, written for a
  RealSense-style depth frame; the simulator's depth comes from ray casting, no GPU needed).

How accurate, checked against ground truth (90 objects in 30 random scenes, 640 x 480, camera 70 cm up):

| Method | Error, mean | Error, worst |
| --- | --- | --- |
| Camera, L and W, no noise | 0.2-0.4 mm | 1.6 mm |
| Camera, L and W, stereo-like depth noise | 0.5-0.7 mm | 3.0 mm |
| Camera, H, with noise | 0.5 mm | 0.7 mm |
| Gripper gauge (W), calibrated on 4 reference blocks | 0.1 mm | 0.3 mm |

The gripper gauge is the app's own (`core/gripper_gauge.py`) driven against the physics by `core/sim_skills.py`,
calibrated the way you would with real gauge blocks. The simulator flatters both: real depth noise, reflections and
real gripper compliance will make the real numbers worse - which is why the table is there to compare against.

### Demonstrations for ACT / VLA training: measure and sort

`tools/generate_sim_dataset.py` runs a scripted expert (`core/sim_expert.py`) that does a small metrology task the way
a careful operator would, and records it as training episodes:

> *Measure the width of the green cylinder and sort it: under 40 mm into the blue bin, otherwise into the orange bin.*

1. **Look** - the overhead depth camera finds the object and a rough size.
2. **Reach** - above the object, jaws across its width, opened to the rough width + 15 mm.
3. **Gauge** - straight down; the gripper gauge closes gently until the jaws stop: the precise width.
4. **Grip, sort** - squeeze, lift over the bin walls, carry to the bin the *measured* width calls for, release.
5. **Home** - back to the camera-clear pose.

```
python tools/generate_sim_dataset.py --episodes 50 --name sim-measure-sort
python tools/export_lerobot.py recordings/sim-measure-sort --repo-id local/sim-measure-sort
```

Episodes are in the Recorder's format (30 fps, state = joint angles, action = commanded goals, `top` and `wrist`
videos at 320 x 240), so the existing exporter turns them into a LeRobotDataset (`pip install "lerobot[dataset]"`).
Each episode's `meta.json` also carries labels: the object's true size, the camera's and the gauge's measurement,
the bin chosen and the bin the true width calls for. While the gripper holds the object its reading *is* the width,
so a policy sees the measurement in its own state. About 9 s of compute per 15-20 s episode with video; the gauge is
calibrated once on simulated reference blocks first. An object within a few tenths of a millimetre of the threshold
can be sorted differently from its true width - the labels record when that happens.

### Run a trained policy (Policy task)

After training (see [docs/TRAINING.md](docs/TRAINING.md)), open **Policy** while the simulated follower is
connected. Pick the checkpoint's `pretrained_model` folder, press **Load** (seconds to a minute: it imports PyTorch),
then **Run policy**. The scene goes back to its start and the policy drives the arm - watch it in the twin and in
the Camera panel (*Simulation - top* / *wrist camera*). Each run lands in a table: the object's true width, the bin it
ended up in and the one it should be in, and the time. **New scene** draws a fresh scene with the chosen number of
objects (ACT was trained on one). **Stop**, the red Stop or torque off end a run; Jog and the leader are ignored
while it runs. The app's Python needs PyTorch and LeRobot for this (the rest of the app does not). With the
simulated cameras open in the Camera panel as well, runs go slower than real time (every render shares one GPU
lock); the result is the same.

What is simulated and what is not:

- The finger pads are simple boxes on the fingers' inner faces (the URDF's finger collision meshes are convex hulls
  that overlap across the jaw, so nothing could be held between them). The pad gap is exactly twice the finger
  slide: 0-100 mm in the model. Measure your real gripper's opening; the model's is not a measurement of it.
- The arm's links are gravity-compensated and its motors are the MJCF's generic position servos (kp 200), not an
  identified model of the real Damiao motors. Expect real dynamics to differ.
- The arm touches objects only: **it passes through the table, the bins and itself** (its coarse collision hulls
  otherwise locked joint 1 against the base). Anything driving it has to keep clear of them.
- Contacts are soft: a gripper squeezing an object stops 2-3 mm short of its true width.
- Torque OFF makes the simulated arm limp but, being gravity-compensated, it floats where it is.

---

## Cameras

The **Cameras** tile shows cameras next to the twin, handy for comparing it with the real arm. Pick the device in the
tile and press Start. **+ Add camera** adds another view (up to three, two per row), each with its own device
picker and Start / Stop, so you can watch, say, a camera on the robot and one observing it at the same time. The
same physical camera cannot be opened twice. The Recorder films the first camera only.

| Camera | How |
|---|---|
| **USB webcam** | Works out of the box through OpenCV, listed by *name* rather than a bare index. |
| **Intel RealSense** (D4xx) | `pip install pyrealsense2`. Listed as `color`, `depth (colormap)` and `color + depth` (depth aligned to the colour image), using the best stream mode the camera can run. A D455 on a USB 2 port streams poorly: use a USB 3 port and cable. |
| **Intel RealSense L515** (LiDAR) | Intel removed the L515 from newer `pyrealsense2`, so it runs through a small helper process with the old SDK (see below). Listed as `Intel RealSense L515 (<serial>)` with `color`, `depth (colormap)` and `color + depth`. |

The RealSense extra is optional (`pip install .[realsense]`); without it nothing else changes.

### RealSense L515 helper

`pyrealsense2` 2.56 and newer no longer see an L515, and the last wheels that do (2.54.x) exist only for Python 3.11
and older. The app therefore starts `core/rs_legacy_helper.py` in a separate Python 3.11 environment and receives the
frames over a pipe. The camera then appears in the picker like any other, and the Recorder can use it. One-time setup:

```bash
conda create -n rs-l515 python=3.11
conda activate rs-l515
pip install pyrealsense2==2.54.2.5684 numpy
```

The app looks for an environment named `rs-l515` (under `~/.conda/envs`, miniconda or anaconda), or for the
interpreter named in `SO101_RS_PYTHON`, or for an `rs_helper.exe` next to the app (`SO101_RS_HELPER` points at one
explicitly). Without any of them the L515 is simply not listed. Use a USB 3 port, and close RealSense Viewer first.
Starting takes about 1 to 3 seconds (the L515 is sometimes slow to start after a stop, so the helper retries) and
stopping about 2 to 3 seconds. Frame rates measured on a USB 3.2 port: colour 1280x720 about 29 fps, depth 1024x768
about 28 fps, colour + depth about 23 fps.

---

## Safety

This app is deliberately opinionated about not moving hardware it doesn't understand:

- **Connect refuses without a calibration file** (SO-101): there is no "just let me move it" mode.
- Every commanded position is **clamped to the calibrated range** before it reaches a motor, so a GUI bug or a wild
  slider drag cannot exceed it.
- **Torque-on seeds the goal with the current measured pose**, so re-enabling torque holds still instead of lurching
  toward a stale target.
- **Stop** (top bar, or Ctrl+Shift+Space) turns follower torque off and returns control to Manual, so a leader that is
  still moving cannot make the arm jump when torque comes back.
- **Teleop needs an explicit, alignment-gated Engage**, and ends by itself on Stop, torque off, a source change or a
  disconnect.
- **Id assignment requires exactly one servo (or motor) on the bus**, and **calibration steps are gated in order**:
  finishing without a completed recording is refused rather than writing garbage limits.
- **Gravity feed-forward is off at every start**, unlocks only after a check against the motors' own torque feedback,
  and is capped per joint.

---

## Requirements

- Python 3.10+
- **SO-101 / SO-ARM100**: Feetech STS3215 servos, a USB serial adapter, and the arm's **5 V power supply** (USB powers the
  adapter, not the servos; this is the single most common "my arm is dead" cause).
- **reBot B601-DM**: a USB-to-CAN adapter for the Damiao follower motors and, for teleoperation, Seeed's Star Arm 102
  leader over its own USB-serial port. Both need the WCH **CH340** driver on Windows if nothing else has installed it.
- Optional: a webcam or a RealSense camera (see [Cameras](#cameras)), a gamepad.

`requirements.txt` installs `PySide6`, `feetech-servo-sdk`, `pyserial`, `motorbridge-smart-servo`, `opencv-python`,
`mujoco`, `numpy` and `pygame`. **No PyTorch, no `lerobot`.** Digital-twin models for both robots are bundled under
`models/` (the SO-101 one is TheRobotStudio's MJCF, Apache-2.0, see `models/so101/NOTICE.md`); use *Browse* in
*View options* (twin tile) for another model.

---

## Documentation

| Document | For |
|---|---|
| [MANUAL.html](https://haikalbaiqunni.github.io/so101-control-station/MANUAL.html) | **Illustrated user manual (EN / 日本語)**: every screen, step by step, with real screenshots. Generated by `tools/make_manual.py`. |
| [GETTING_STARTED.md](docs/GETTING_STARTED.md) | Unboxed kit to moving arm, stage by stage |
| [TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) | Symptom-indexed fixes for what commonly goes wrong |
| [CALIBRATION.md](docs/CALIBRATION.md) | What the calibration numbers mean, and LeRobot interop |
| [ARCHITECTURE.md](docs/ARCHITECTURE.md) | Module map, threading model, how to extend it |
| [technical-report.html](docs/technical-report.html) | Narrative engineering write-up with diagrams (EN / JA) |
| [CONTRIBUTING.md](CONTRIBUTING.md) | How to contribute |
| [CHANGELOG.md](CHANGELOG.md) | What changed when |

---

## Relationship to LeRobot

Built deliberately **independent of the full LeRobot package** (no PyTorch, no dataset or training stack), so it stays
light enough to hand to anyone on a bare machine.

The register map, sign-magnitude encoding and calibration algorithm were verified against LeRobot's own
`lerobot/motors/motors_bus.py`, `lerobot/motors/feetech/{tables.py,feetech.py}` and
`lerobot/robots/so_follower/so_follower.py` (Apache-2.0), then re-implemented standalone rather than imported.
Calibration files remain byte-compatible in both directions: use this app for setup and calibration, then
`lerobot-record` for imitation-learning datasets if that's where you're headed.

---

## Known limitations

- **Teaching is scripted waypoint playback, not learned behaviour**: point-to-point positions only, no recorded
  velocity or force profile, no generalisation to a changed scene. For imitation learning, record episodes with the
  Recorder (or `lerobot-record`).
- **Gamepad mapping is fixed** (edit `DEFAULT_AXIS_MAP` / `DEFAULT_BUTTON_MAP` in `ui/gamepad_panel.py`).
- **Switching a camera's device needs Stop first.** Releasing one physical device and opening a different one
  back-to-back crashes some Windows / OpenCV combinations, so a camera's picker is locked while it runs: Stop,
  switch, Start. Several cameras at once are supported, but two USB cameras on the same hub can exceed its
  bandwidth (a frozen or black view): use separate ports, and note this has not been tried with every camera
  type together. The Recorder films one camera (the first) per take.
- **`Present_Velocity`'s unit is a derived estimate**, not vendor-documented. The Telemetry graph's cross-check lets you
  confirm or refute it on your hardware; it is marked with `*` everywhere.
- **Servo id and baudrate writes are EEPROM writes.** They are bracketed and verified, but permanent until changed again.
- **B601-DM MIT mode still needs per-arm gain tuning.** The default kp / kd are deliberately very gentle (they won't hold
  a loaded joint against gravity); *Holding start* and gravity compensation exist for that, but both are starting points
  to verify on your arm. The gravity model contains only the arm's own mass, so a payload in the gripper is not
  compensated.
- **The Speed slider's velocity cap applies to the Damiao follower only**; the Feetech follower's teleop speed is not
  affected by it.
- **The Damiao library (`core/dm_can.py`) has no software stall or current protection.** POS_VEL's onboard loop keeps
  applying torque toward an unreachable target (this is what blew a follower's fuse before the gripper calibration
  existed): an external fuse sized to the motor is the real safety net, not this app.
- **The simulation is not a model of your arm** (see [Simulation](#simulation-rebot-b601-dm)): generic servo gains,
  gravity-compensated links, no collision between the arm and the furniture, soft contacts. It is for building and
  testing the pipeline; anything learned there still needs checking - and fine-tuning - on the real robot.
- **Joints 1-3's motor model (Seeed's "J4340P") has no exact match** in `dm_can.py`'s `DM_Motor_Type` table; `DM4340` is
  the closest proxy for MIT torque / velocity scaling, flagged in code as unverified against a datasheet.

---

## Contributing

Issues and pull requests are welcome; see [CONTRIBUTING.md](CONTRIBUTING.md). Reports from people setting this up for the
first time are especially valuable, since the whole point is that the first hour shouldn't be painful.

## About

Created by **Haikal Baiqunni**. Built with Python, PySide6 (Qt 6), MuJoCo, NumPy, OpenCV, pySerial, the Feetech servo SDK,
`motorbridge-smart-servo` (FashionStar Star Arm 102), a vendored Damiao CAN driver and pygame. The same information, with the
versions installed on your machine, is in the app under the **About** button (the "i" in the top bar).

## License

[MIT](LICENSE).
