# Robot-Interfacing

Interfaces between a robot publish-subscribe runtime (newline-delimited JSON rosbridge protocol on
`127.0.0.1:9095`) and real robots.

Source material: the course Drive folder for this work (the MBot Bridge websocket spec, the MBot Omni
mesh, the instructor prompt for the rosbridge and MBot Bridge extensions, and the RX200 driver zip).

| Part | Status |
|---|---|
| `rx200_driver/` | Instructor-supplied standalone driver for a Trossen/Interbotix RX200 arm (stdlib Python, DYNAMIXEL Protocol 2.0 over a U2D2). Included unmodified. See its README. |
| MBot Omni navigation over the MBot Bridge websocket | Built in the A* project repo (`src/mbot_bridge.py`, `launch_mbot_docker.bash`); not moved here yet |
| `panel/` | One-page control panel for running Projects 2-5 on the RX200 (see below) |
| RX200 URDF | In the driver (`rx200_driver/urdf/rx200.urdf`), also copied into the Forward-Kinematics repo |
| MBot Omni URDF (`robots/mbot` from `omni.glb`) | Not started |

## Project panel (`panel/`)

```bash
python3 panel/server.py            # then open http://127.0.0.1:8810
python3 -m unittest discover -s panel/tests
```

Stdlib only. It is an ordinary client of whichever project runtime is on `127.0.0.1:9095`: it draws the arm
(blue = measured `/joint_states`, orange = commanded) and publishes `/joint_trajectory` setpoints, which the driver
follows in `make arm`. **Nothing is published unless Armed is on, and it starts off.** Armed gates the panel only; the
driver's `--enable-torque` is the real gate to the servos and the 12 V switch is the only emergency stop (Hold just
stops the panel and asks the arm to stay at its measured pose).

| Tab | Start these first | What it does |
|---|---|---|
| P1 A* | `~/A-Star-Path-Planning`: `make run` and `tools/visualizer/server.py` | Pointer only: the MBot has its own visualizer |
| P2 Pendularm | `GATEWAY_PORT=9096 make run` in Pendularm; a runtime on :9095 | Relays joint1/joint2 onto shoulder/elbow (assumes same sign and zero) |
| P3 Dance | `make arm` in Forward-Kinematics (FSM, no joint_state_publisher) | Plays `rx200_*.json` choreographies, one arm of a dual-arm dance |
| P4 Reach | `make run` in Inverse-Kinematics | Click a point in the top or side view, IK solves it, the arm reaches. An unreachable target sends nothing |
| P5 Plan | `make run` in Motion-Planning | Placeholder until `rrt.py`, `collision.py`, `cspace.py` are written |

Then `make dry-run` in `rx200_driver/` (always first), and `make arm` there when it looks right.

**Tested in simulation only** (real runtimes plus an emulated driver, no hardware): FK matches Project 3's FK to 1e-9;
nothing is published while disarmed; the P3 dance runs closed loop within the RX200's limits; the P4 reach lands within
4 mm; the P2 relay publishes shoulder/elbow. **Not tested:** anything on the physical arm.

**macOS:** the driver opens the U2D2 at 1 Mbaud through `termios.B1000000`, which macOS Python does not define, so
`make scan/arm/drive` will not run on a Mac. Use Linux (or WSL2 per the driver README); the panel itself runs anywhere.

## Lab day on a Windows PC (WSL2)

Needs admin rights once. In an **admin PowerShell**:

```
wsl --install -d Ubuntu          # reboot if asked, then create a Linux user
winget install usbipd            # restart PowerShell afterwards
usbipd list                      # find the U2D2 (FTDI, "USB Serial Converter")
usbipd bind --busid <BUSID>      # once
usbipd attach --wsl --busid <BUSID>   # every time you replug the arm
```

Then in the Ubuntu terminal:

```
sudo apt update && sudo apt install -y python3 make git
git clone https://github.com/ArjunChavan2/Robot-Interfacing && bash Robot-Interfacing/lab_setup.sh
```

The panel (http://127.0.0.1:8810) opens in the Windows browser. If `/dev/ttyUSB0` is missing, re-run `usbipd attach`.

## Keep the lab PC minimal: driver on the PC, everything else on your laptop

The PC only talks to the arm. The runtimes, panel and relay run on your laptop (same Wi-Fi/hotspot as the PC).

```
# lab PC (WSL2): DRIVER_ONLY=1 bash lab_setup.sh   then, in rx200_driver/:
python3 tools/drive.py --host <laptop IP> --port 9097 --dry-run --verbose     # later: --enable-torque

# laptop, terminal 1: a runtime, e.g. cd ../Forward-Kinematics && make arm   (or Inverse-Kinematics, ...)
# laptop, terminal 2: python3 tools/relay.py --allow <PC IP>
# laptop, terminal 3: python3 panel/server.py     -> http://127.0.0.1:8810
```

The relay refuses every address except `--allow`, because the gateway has no login. Find the PC's IP with
`hostname -I` in WSL2 and the laptop's with `ipconfig getifaddr en0`. Campus Wi-Fi often blocks device-to-device
traffic; if the driver cannot connect, put both on your phone's hotspot. For P3's closed loop use `--source trajectory --enable-torque`
(what `make arm` does).

## Running the driver on macOS (added, untested on a real U2D2)

`rx200_driver/dxl/serial_port.py` now sets 1 Mbaud with the macOS `IOSSIOSPEED` ioctl and also looks for
`/dev/cu.usbserial-*`. macOS ships the FTDI driver, so plug the U2D2 in and run `make scan` from `rx200_driver/`.
If `scan` finds no motors, fall back to the lab PC (WSL2) and `tools/relay.py` described above. On macOS the driver
cannot set the FTDI latency timer (a Linux sysfs knob), so closed-loop motion may be slightly less smooth.
