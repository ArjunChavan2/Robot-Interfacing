# RX200 hardware driver for Project 3 — no ROS 2 required

Drive a real Trossen/Interbotix **RX200** arm from your own Project 3 forward-kinematics
runtime, over the same rosbridge TCP/JSON interface the course already uses.

This folder is **standalone**: it needs nothing from the rest of the course repository and
nothing from ROS. Put it next to your submission and run it. It is a **development tool**: it is
not submitted, it is not graded, and no autograder case ever runs it. Your score comes only from
the grader's cases.

You get this as a **zip from the course Google Drive**. Unzip it anywhere — your home directory
is fine, it does not need to be inside your submission. There is nothing to install.

```
your P3 runtime                         this driver                       the arm
───────────────                         ───────────                       ───────
joint_state_publisher ──/joint_states──▶ subscribe
robot_state_publisher                    clamp to limits
robot_world_state_publisher              slew-limit                 USB
                                         sync-write goals ─────────────────▶ servos
                     127.0.0.1:9095                            /dev/ttyUSB0
                     raw TCP, newline JSON                      DYNAMIXEL Protocol 2.0
```

No ROS 1, no ROS 2, no DDS, no `rclpy`, no Interbotix packages, no WebSocket, and no
`pip install`. **Python 3 standard library only.** The driver is an ordinary external client
of port 9095, exactly like the course grader, so it works with a conforming submission in any
of the four languages.

## Why there is no ROS 2 here

The usual way to run an RX200 is `ros2 launch interbotix_xsarm_control xsarm_control.launch.py`,
which needs Ubuntu 22.04, ROS 2 Humble and the whole Interbotix stack. Project 3 already gives
you a working kinematics runtime that speaks a documented JSON protocol, so the only missing
piece is something that turns joint angles into servo commands. That is this folder: about a
thousand lines of standard-library Python that speaks DYNAMIXEL Protocol 2.0 straight down the
USB serial link to the U2D2.

## What you need

| | |
|---|---|
| Arm | Interbotix RX200, with its **12 V supply connected and switched on** |
| Interface | Trossen **U2D2** (an FTDI FT232H), micro-USB to your machine |
| OS | Linux, or Windows via WSL2 (see below) |
| Software | Python 3.10 or newer. Nothing else. |

The 12 V supply is not optional and USB does not replace it. With USB alone the servos do not
power up and the bus stays silent.

## Quick start

```bash
# 1. Is the arm there at all? Read-only: this cannot move the arm.
make scan

# 2. Start your Project 3 submission in another terminal.
cd ~/path/to/your/submission && make run

# 3. Hand-guide the arm; your FK pipeline follows it. Nothing is written to a servo.
make teach

# -- then, once you have a working joint_state_publisher (`make demo`): --

# 4. Connect to both and print what would be commanded. Still no servo writes.
make dry-run

# 5. When step 4 looks right, let the arm mirror your runtime.
make drive
```

`make drive` is the only target that can move the arm. Everything else is read-only or
prints-only. **Always run `make dry-run` first**, every time you change something.

A healthy `make scan` looks like this (this is a real lab arm):

```
port /dev/ttyUSB0 at 1000000 baud, FTDI latency_timer = 16 ms
found 7 servo(s)

 ID  model         fw  mode               torque  err  position
  1  XL430-W250    48  position           off    0x00   2045 ticks = -0.0046 rad
  2  XL430-W250    44  position           off    0x00    870 ticks = -1.8070 rad
  3  XL430-W250    44  position           off    0x00    871 ticks = -1.8055 rad
  4  XL430-W250    48  position           off    0x00   3173 ticks = +1.7257 rad
  5  XL430-W250    48  position           off    0x00   2491 ticks = +0.6796 rad
  6  XL330-M077    48  position           off    0x00   2051 ticks = +0.0046 rad
  7  XL330-M077    48  pwm                off    0x00   3722 ticks = +2.5679 rad
```

## Two modes, because `/joint_states` is not guaranteed

Everything hinges on who publishes `/joint_states`, and **your graded runtime never does**.
`make run` MUST NOT launch anything that publishes it; during grading those messages "come only
from external clients". Nor can you count on `make demo`: it is *recommended but ungraded*, the
required build ABI is only `build`/`run`/`clean`, the autograder never invokes `make demo`, and
the starter ships it as a stub that prints a TODO and exits 1. So there are two modes.

### Teach mode — works with plain `make run`

```bash
cd your-submission && make run      # the only target you are required to have
python3 tools/teach.py              # or: make teach
```

The driver reads the real arm's measured joint positions and **publishes them as
`/joint_states`**. Your `robot_state_publisher` turns them into `/tf` and your
`robot_world_state_publisher` into `/xform_world`, so your kinematics track the physical arm.
Move the arm with your hands and watch your own pipeline follow.

Being that external publisher is exactly what the contract expects, and it is what the course
visualizer's "Direct `/joint_states`" mode does. Teach mode is **read-only on the hardware**: it
never writes a servo and never enables torque. The arm must be limp to be hand-guided, which it
is on power-up.

### Follow mode — the arm mirrors your runtime

```bash
cd your-submission && make demo     # needs your joint_state_publisher
python3 tools/drive.py --enable-torque
```

The driver subscribes `/joint_states` and drives the servos to match, so your
`finite_state_machine` choreography plays on the real arm. This needs *something* to publish
`/joint_states` — your `joint_state_publisher` via `make demo`, or any other external publisher.
If nothing does, the driver says so rather than sitting silent:

```
waiting for /joint_states -- is your runtime publishing it?
`make run` alone does not; use `make demo`.
```

### Running a choreography on the arm

This is the one you want for a demo: your `finite_state_machine` driving the real robot.

**In your submission**, add an `arm` target — your `run` nodes plus `finite_state_machine`, and
**not** `joint_state_publisher`. It is your existing `demo` target minus one node:

```make
# Like `demo`, but without joint_state_publisher: the hardware driver
# publishes /joint_states from the real arm instead.
arm: build
	./run_nodes gateway param_server robot_state_publisher \
	            robot_world_state_publisher finite_state_machine
```

(Spell it however your own `run`/`demo` targets are written — the only requirement is which
nodes start.) Then:

```bash
cd your-submission && make arm     # your nodes, no joint_state_publisher
cd rx200_driver   && make arm      # the driver, closed loop
```

**Why the driver replaces `joint_state_publisher`.** For a choreography to play on a real arm,
the FSM has to wait for the *arm* to arrive at each setpoint. Your `joint_state_publisher`
reports the simulation, which arrives almost instantly, so the FSM advances to the next state
before the real arm has moved and the arm just twitches in place. In this mode the driver takes
setpoints from `/joint_trajectory` and publishes the **measured** arm on `/joint_states`, so the
FSM's arrival test is closed on hardware and each state holds until the arm really gets there.

**Choreographies need a hardware-sized `epsilon`.** The servos use proportional position control,
so a joint carrying weight parks a few hundredths of a radian short of its goal and stays there.
An `epsilon` below about `0.08` is unreachable on this arm, and the FSM will sit in one state
forever. `fsm/rx200_wave.json` uses `0.1`.

A ready-made wave is in `fsm/rx200_wave.json`. Deploy it with `/fsm/update_logic`, or load it in
your own viewer.

### Using your own viewer with it

Yes — and this is the good part. Your viewer is just another client of `127.0.0.1:9095`, and the
gateway fans messages out to every subscriber, so your viewer and the driver coexist happily.
Nothing about the driver changes what your viewer subscribes to.

In `make teach` and `make arm`, `/joint_states` comes from the **real arm**, so your
`robot_state_publisher` and `robot_world_state_publisher` compute `/tf` and `/xform_world` from
the physical robot. Your viewer is then showing the actual arm, not a simulation — which is a far
better portfolio video than either on its own.

One rule, and it is the only one:

> **Your viewer must not publish `/joint_states` while `make teach` or `make arm` is running.**
> The driver owns that topic in those modes. If your viewer has a "publish `/joint_states`
> directly" path for use with a bare `make run`, turn it off.

Instead, have your viewer publish **`/joint_trajectory`** — a one-point
`trajectory_msgs/JointTrajectory`. In `make arm` the driver follows that topic, so dragging a
slider in your own viewer moves the real arm, slew-limited and clamped like everything else. That
is the same topic your `joint_state_publisher` consumes, so the viewer code is identical whether
you are driving the simulation or the hardware.

| your viewer does | with `make arm` | with `make drive` |
|---|---|---|
| subscribe `/xform_world`, `/tf` | shows the real arm | shows the simulation |
| subscribe `/joint_states` | the real arm's measured pose | your joint_state_publisher's output |
| publish `/joint_trajectory` | **moves the real arm** | moves the simulation, which the arm mirrors |
| publish `/joint_states` | **conflicts — don't** | conflicts with your joint_state_publisher |
| publish `/global_pose` | fine, unaffected | fine, unaffected |

### Never run both at once

Teach mode publishes `/joint_states`; a `joint_state_publisher` also publishes it. Each message
*replaces* the whole joint state, so two publishers at ~10 Hz is a last-writer-wins fight, and
any movable joint a message does not name is taken to be at 0. Pick one source.

| command | publishes `/joint_states` | writes servos | your runtime must be |
|---|---|---|---|
| `make teach` | yes | **no** | `make run` |
| `make arm` | yes | yes | `make run` + your FSM, **no** joint_state_publisher |
| `make drive` | no | yes | `make demo` (needs your joint_state_publisher) |
| `make monitor` | no | no | anything, or nothing (`--compare` wants a runtime) |
| `make scan` | no | no | not needed at all |

The first three are mutually exclusive — each either owns `/joint_states` or needs someone else
to. Pick one.

## WSL (Windows) setup

A USB device is **not** visible to Linux under WSL until you attach it. This is the single most
common reason the arm "isn't there", and the driver detects WSL and prints these steps for you.

### WSL2 — the normal case

In an **Administrator** PowerShell on Windows:

```powershell
winget install usbipd                 # once, ever
usbipd list                           # find the U2D2: "FTDI" / VID:PID 0403:6014
usbipd bind   --busid <BUSID>         # once per device
usbipd attach --wsl --busid <BUSID>   # after EVERY replug, reboot or wsl --shutdown
```

Then inside WSL:

```bash
lsusb | grep 0403        # should show the FTDI chip
ls -l /dev/ttyUSB0       # should exist
sudo modprobe ftdi_sio   # only if lsusb shows it but /dev/ttyUSB0 is missing
make scan
```

`usbipd attach` does **not** survive a replug, a Windows reboot, or `wsl --shutdown`. When the
arm stops being found, re-run the `attach` line first.

Two more WSL2 points:

- Run your Project 3 runtime and this driver **in the same WSL distro**. `127.0.0.1:9095` inside
  WSL is not the same `127.0.0.1` as Windows, so a runtime on the Windows side is not reachable
  at the default address.
- `sudo apt install usbutils` if you do not have `lsusb`.

### WSL1 — works, but not recommended

WSL1 has no usbip. It maps Windows COM ports to `/dev/ttyS<N>`, where N is the COM number
(COM4 → `/dev/ttyS4`). Find the U2D2's COM number in Device Manager under *Ports (COM & LPT)*,
then pass it explicitly:

```bash
make scan SERIAL_PORT=/dev/ttyS4
```

WSL1's serial emulation is not reliable at the bus's 1 Mbps, so packets drop. If `make scan`
finds nothing or finds servos intermittently, move to WSL2 (`wsl --set-version <distro> 2`) or
to native Linux. The driver will not try to guess a `/dev/ttyS*` port for you, because a normal
Linux machine has 32 of them whether or not anything is attached.

## Linux setup notes

**Permissions.** `/dev/ttyUSB0` is owned by `root:dialout`, so you must be in `dialout`:

```bash
id -nG | grep dialout || sudo usermod -aG dialout $USER   # then log out and back in
```

The Interbotix udev rules also create a stable `/dev/ttyDXL` symlink. The driver prefers it when
present but does not need it; without the rules it uses `/dev/ttyUSB0`.

**Latency.** The FTDI chip's read-latency timer defaults to 16 ms, which caps how fast a
read-then-reply round trip can go. Driving the arm uses broadcast sync-writes that expect no
reply, so 16 ms is fine for `make drive`. It does slow `make monitor` and `make scan`. To lower
it:

```bash
make latency                                             # show it, and the exact command
echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
```

## The joint map

Confirmed against a real lab arm by reading each servo's control table, not copied from a
catalogue:

| URDF joint | Servo ID | Notes |
|---|---|---|
| `waist` | 1 | |
| `shoulder` | 2 | **ID 3 shadows it.** Never command ID 3 directly. |
| `elbow` | 4 | |
| `wrist_angle` | 5 | |
| `wrist_rotate` | 6 | |
| `gripper` | 7 | PWM/force mode — **not** position-controlled, so the driver leaves it alone |
| `left_finger`, `right_finger` | — | driven by the gripper servo's linkage, not servos of their own |

ID 3 reports *Secondary (Shadow) ID = 2*, which means it also answers packets addressed to ID 2.
Commanding ID 2 therefore moves both shoulder motors together; addressing ID 3 separately makes
the pair fight each other.

Reverse rotation is configured in each servo's own Drive Mode register (IDs 3, 4 and 5 on this
arm), so the firmware applies the sign and the driver's tick conversion stays uniform:
`radians = (ticks − 2048) × 2π / 4096`, for both the XL430 and the XL330.

**Check your own arm with `make scan` before trusting this table.** Lab arms have been
re-motored — the ones here are XL430/XL330 where the catalogue RX200 ships XM430-W350 — and the
IDs can differ too. The table lives in `rx200_driver/arm.py`.

## Safety

The arm is geared, has no brakes, and will fall under its own weight the moment torque is
removed. The driver is built around that.

- **Torque is off unless you ask.** Without `--enable-torque` the driver computes and writes
  goal positions but never energises a servo, so a limp arm stays limp.
- **Goals are clamped twice.** Every command is clipped to the intersection of the URDF
  `<limit>` and the servo's own firmware position limit. A command has to be legal by both
  accounts, and the driver refuses to start if the two do not overlap.
- **Nothing jumps.** A per-joint slew limiter (default 0.5 rad/s, `--max-rate`) turns any
  discontinuity in `/joint_states` into a controlled move. A new robot loading, an FSM reset, or
  a slider being dragged cannot make the arm lunge. The servos' own trapezoidal profile
  (`--profile-velocity`, `--profile-acceleration`) smooths it further.
- **It starts from where the arm is.** The limiter is seeded with measured positions and the
  present pose is written as the goal *before* torque is enabled, so arming cannot snap the arm
  to a stale goal left in the servos.
- **A silent runtime means hold.** If `/joint_states` stops arriving, the driver holds position
  instead of continuing toward an old target.
- **Stall detection.** A DYNAMIXEL pushes against an obstruction until it overheats and shuts
  down, reporting no error until it does. If a joint pulls more than `--stall-load` percent of
  maximum torque for `--stall-seconds` without moving and without reaching its goal, the driver
  parks that joint where it is and says so, while the others keep following.
- **It lifts out of the holder before rotating.** The arm sits in a cradle that physically blocks
  base rotation while the arm is folded into it. At startup the driver raises the shoulder clear
  of the cradle — and *only* the shoulder — before anything else moves, and the waist stays
  locked until the arm is confirmed clear. `--no-lift-clear` turns the lift off, which leaves the
  waist locked. Raise first, then rotate.
- **No goal more than half a turn away.** A goal further than π rad from where the joint actually
  is gets refused, not clamped. Nothing in normal operation needs that, and such a goal is the
  signature of a wrapped encoder reading.
- **A joint parked at the encoder wrap is not commanded at all.** A full-range joint spans exactly
  one turn (0–4095 ticks), so a position past the end sits at the wrap, where a clamped goal can
  be nearly a whole revolution away *in the servo's frame*. The driver refuses that joint and
  tells you to move it by hand. This one is real: a waist hand-parked at 4185 ticks was clamped
  to 4094 and spun ~352° into the holder.
- **Exit leaves torque as it was.** Ctrl-C stops commanding but does *not* cut torque, because
  cutting torque drops the arm. To relax it, move the arm somewhere it can rest first.

Before `make drive`: clear the workspace, keep hands clear, and keep a hand near the 12 V
switch. A folded arm told to go to the all-zeros pose will stand straight up.

## Layout

```
rx200_driver/
├── Makefile                      convenience targets
├── README.md
├── urdf/rx200.urdf               the RX200 description, loaded into your param server
├── rx200_driver/
│   ├── rosbridge.py              TCP/JSON client for 127.0.0.1:9095 (stdlib only)
│   ├── urdf_limits.py            URDF joint/limit reader
│   ├── arm.py                    joint↔servo map, tick conversion, slew limiter
│   ├── hardware.py               discovery, reads, torque, sync-write goals
│   ├── driver.py                 the control loop
│   ├── host.py                   WSL detection and platform-specific advice
│   └── dxl/
│       ├── protocol2.py          DYNAMIXEL Protocol 2.0 packets + CRC-16
│       ├── serial_port.py        raw serial via os/termios (no pyserial)
│       └── bus.py                ping, read, write, sync read, sync write
├── tools/
│   ├── scan.py                   read-only bus probe
│   ├── teach.py                  teach mode: arm → /joint_states (read-only on the arm)
│   ├── drive.py                  follow mode: /joint_states → arm
│   └── monitor.py                read-only position monitor
└── tests/                        unit tests; no hardware needed
```

`make test` runs the suite with no arm and no runtime attached.

## The URDF

`urdf/rx200.urdf` comes from the RX200 description in
<https://github.com/tianyiy-tim/rx200-rob380>, with one change: the `<ros2_control>` block is
removed. That block is ROS-2-specific, this driver does not use ROS 2, and it is also broken
upstream — its `left_finger` bounds are inverted and every value is wrapped in literal quote
characters. No kinematic number was altered. The `package://` mesh paths are kept but unused;
Project 3's `robot_state_publisher` only needs the joint graph.

By default the driver loads this file into your runtime via
`/param_server/set_param` and waits for `robot_state_publisher` to report it accepted, so the
physical arm and your runtime's kinematics are guaranteed to be the same robot. Pass
`--no-load-urdf` to use whatever robot is already loaded.

One upstream quirk, left as-is because it is what the real file says: `waist` and `wrist_rotate`
have limits of ±3.14158265 rather than ±3.14159265 — a digit typo in the Interbotix
description, about 1e-5 rad short of ±π. The description is faithful to the vendor's.

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `no U2D2 serial port found` | On WSL2, `usbipd attach` first. Otherwise check the micro-USB cable, then `lsusb \| grep 0403`, then `sudo modprobe ftdi_sio`. |
| `permission denied opening /dev/ttyUSB0` | Not in `dialout`. `sudo usermod -aG dialout $USER`, then log out and back in. |
| `no servos answered` | The 12 V supply is off or unplugged. That is nearly always it. Then check the 3-pin cable from the U2D2 to the first servo, then `make scan` (which retries other baud rates). |
| `these servos did not answer: …` | A loose daisy-chain connector, or an ID that differs from the table above. Run `make scan --ids 1-30`. |
| `these servos report a hardware error` | Usually overload from hitting a limit or an obstruction. Power-cycle the arm. |
| `could not reach a Project 3 runtime` | The submission is not running, or not on 9095. Start it with `make demo`. On WSL, same distro as the driver. |
| `the runtime rejected urdf/rx200.urdf` | Your `robot_state_publisher` refused the description. The message carries its reason; the file is known-valid against `spec/ROBOT_DESCRIPTION.md`, so this is a bug in your parser. |
| `robot_state_publisher did not report a description status` | Only the gateway and `param_server` are up. Check your `robot_state_publisher` is running and polling `robot_description`. |
| `waiting for /joint_states` | Nothing is publishing it. Use `make demo`, not `make run`. |
| Arm twitches or a joint fights itself | Something is commanding ID 3 directly. Only ID 2 should be addressed for the shoulder. |
| Moves are jerky | Raise `--profile-velocity`/`--profile-acceleration`, or lower the FTDI `latency_timer` (`make latency`). |
| `STALL: <joint> is pulling …` | That joint is jammed. Look for a taut cable harness, an obstruction, or a joint already resting against a hard stop. The driver has already stopped pushing it. |
| A joint settles a few degrees short of its goal | Expected. Position control is P-only by default (P gain 800, I gain 0), so a joint carrying a load holds a small steady-state error. Raise `--profile-velocity`, or accept it — it is the servo's behaviour, not the driver's. |
| `note: <joint> rests at …, outside its limit` | Normal in teach mode. Soft limits constrain goals, not where a hand-folded arm rests, so the driver clamps what it publishes (see below). |
| `OUT OF RANGE: <joint> … at the single-turn wrap` | That joint is parked at the end of its one turn of travel. Move it by hand to somewhere clearly inside its range and restart; the driver will not command it, because the clamped goal could be most of a revolution away. |
| `REFUSING to command <joint>: the goal … beyond the … single-move limit` | Something asked for a jump of more than half a turn. Usually a wrapped reading; occasionally a `/joint_states` publisher sending nonsense. |
| `the lift stalled` / `did not come clear of the holder` | The arm could not get out of its cradle. Clear the obstruction, or lift it out by hand and restart. |

### Two real quirks worth knowing

**A joint can rest outside its own limits.** Folded in its sleep pose, this arm's elbow sits at
+1.7257 rad while its limit — in both the URDF and the servo's firmware — stops at +1.6230. Soft
position limits constrain *goals*, not where gravity and a human hand leave the arm. Teach mode
therefore clamps what it publishes, because the course contract promises your runtime that it
"will only receive revolute and prismatic positions within their limits" and that your FK MUST
NOT clamp. You will see a one-line note per affected joint.

**Steady-state error is normal.** The servos run P-only position control (P gain 800, I gain 0
from the factory), so a joint holding a load parks a few degrees short of its goal and stays
there. On this arm the elbow settles about 0.04 rad short when carrying the forearm. That is the
servo, not the driver; the stall detector is tuned well above it so it does not false-trip.
