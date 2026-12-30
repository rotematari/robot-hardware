# Robotiq USB, XELA WebSocket, and GelSight Mini with Python

SDK means software development kit; API means application programming interface.
Robotiq uses a USB-to-RS-485 adapter and Modbus RTU. XELA uses the vendor
`xela_server` WebSocket. GelSight Mini is a USB UVC camera. The `robot_hardware`
package owns the reusable real-device code.

## Install

From this repository root:

```bash
uv sync --locked --all-extras
uv run --locked --all-extras robotiq-hardware ports
uv run --locked --all-extras gelsight-hardware ports
```

For a smaller installation select `--extra gelsight`, `--extra xela`, or
`--extra robotiq`; add `--extra plot` for viewers. Keep the same extras on
`uv run` as on `uv sync`. This repository owns its `.venv` and `uv.lock`.
No simulator or ROS installation is required for these device clients.

Copy the example configs and set the device paths for your setup. Research
projects own their actual experiment configurations. Installed GelSight commands
use built-in defaults unless an explicit `--config` is supplied.

The gripper needs its specified power supply as well as the USB/RS-485 data link.
See the [Robotiq manual](https://assets.robotiq.com/website-assets/support_documents/document/2F-85_2F-140_UR_PDF_20200211.pdf)
for your hardware wiring. USB alone does not power the gripper actuators.

## Find the port and read status

```bash
uv run --all-extras robotiq-hardware ports
uv run --all-extras robotiq-hardware status --port /dev/ttyUSB0
```

Port enumeration reads operating-system metadata without probing devices.
Use the adapter's actual path; on Linux prefer `/dev/serial/by-id/...` when
available. If access is denied, check the device's group and your memberships.
Linux commonly assigns serial devices to `dialout`; after the appropriate group
change, log out and back in.

[The example configuration](../configs/examples/robotiq.toml) contains a placeholder FTDI
adapter by its stable USB identity. Verify or change the path on another
computer, then run:

```bash
uv run --all-extras robotiq-hardware status --config configs/examples/robotiq.toml
```

Defaults are device ID 9 and 115200 baud. The SDK uses eight data bits, no parity
and one stop bit. Match any settings changed on your gripper. The module form
`uv run --all-extras python -m robot_hardware.robotiq.cli` accepts the same
arguments as `robotiq-hardware`. `python -m robot_hardware.xela.cli` matches
`xela-hardware`. Status connects to the selected port, reads a fresh snapshot,
prints JSON and disconnects. It does not activate or move the gripper.

## Keyboard control

`keyboard` connects, activates, then reads keys from an interactive terminal.
Activation fully opens and closes the fingers; keep them clear. Position, speed
and force are raw 0..255 command levels. 0 is fully open and 255 is fully closed.
Force is a command level, not measured contact force. Arrow steps use `--speed`
and the live force. `o` and `c` use their own speed/force presets and update the
live force. Left/right change that live force and resend the current target.
Commands use `wait=False`, so the terminal stays responsive during motion.

| Key | Action |
| --- | --- |
| `o` | Open to `--open-position` at `--open-speed` and `--open-force` |
| `c` | Close to `--close-position` at `--close-speed` and `--close-force` |
| Up / Down | Step toward open / close by `--step` |
| Left / Right | Lower / raise live force by `--force-step` |
| `q` | Stop and disconnect |

```bash
uv run --all-extras robotiq-hardware keyboard \
  --config configs/examples/robotiq.toml \
  --open-position 0 --open-speed 128 --open-force 64 \
  --close-position 255 --close-speed 128 --close-force 128 \
  --speed 64 --step 8 --force-step 16
```

## Python API

```python
from robot_hardware.robotiq import RobotiqConfig, connected_gripper

config = RobotiqConfig(port="/dev/ttyUSB0")
with connected_gripper(config) as gripper:
    state = gripper.status(refreshStatus=True)
    print(state)
```

The context manager yields the upstream `RobotiqGripper` object and disconnects
on exit. It performs no automatic activation, reset or calibration. The SDK
constructor itself opens the selected serial connection and reads status;
construction errors propagate from the SDK before a usable handle is returned.

These are upstream calls for deliberate actuation in your experiment code:

| Call | Meaning |
| --- | --- |
| `gripper.activate()` | Reset and activate with SDK defaults; the activation routine moves the fingers |
| `gripper.start()` | Enable motion toward the requested position |
| `gripper.move(position, speed=..., force=..., wait=False)` | Issue raw position, speed and force-level commands, each in 0..255 |
| `gripper.stop()` | Request a motion stop through the SDK |
| `gripper.status(refreshStatus=True)` | Read current status registers |
| `gripper.calibrate_mm(...)` / `gripper.move_mm(...)` | SDK calibration and millimeter commands; require setup-specific calibration |

Before activation, clear the fingers for its movement. Supply speed and force
explicitly: the SDK defaults both to 255. No actuation command runs as part of
installation or the status command. The keyboard command activates and moves
the gripper by design. `wait=False` means command dispatch, not
motion completion. The SDK's `wait=True` can return after its polling deadline
without confirming success; inspect status and use an explicit experiment-level
deadline when implementing sequences.

Status contains `gACT` (activation), `gSTA` (activation stage), `gGTO` (go-to),
`gOBJ` (motion/object-detection code), `gFLT` and `kFLT` (fault codes), `gPR`
(requested position), `gPO` (actual position) and `gCU` (motor-current register).
`time` is the SDK's host monotonic timestamp, not a sensor or robot clock.
Position registers are raw counts. Force commands and motor current are not
measured cable contact force. Calibration for your actual model, fingertips and
tactile pads remains a separate experiment step.

## XELA over WebSocket

The vendor `xela_server` process owns SocketCAN and broadcasts JSON on
`ws://127.0.0.1:5000` by default. This repository does not ship the AppImages.
Install them from the 1.8.1 archive under
`~/xela`, keep `/etc/xela/xServ.ini` as the server config, and leave
`xela_server` running while you read.

The server needs the CAN adapter as `can0`. A one-time setup in
[system/xela-can](../system/xela-can/README.md) brings `can0` up when the VScom
adapter is plugged in, with no `sudo` afterwards.

Start `xela_server` with the gripper open and nothing touching the pads: the
forces it reports are measured from the state at its start (observed 15 November
2026: after a start with the gripper open, every taxel read within 0.02 N of zero).

`xela-hardware start` does this in one step:

```bash
uv run --locked --all-extras xela-hardware start --config configs/examples/xela.toml
```

1. Stops if `can0` is not up.
2. Reads the gripper from the running `robotiq_gripper_driver` node and, if it is
   not at its full stroke, **opens it**. Anything held is released. It never
   activates the gripper and refuses when the gripper is not communicating, not
   activated, in fault, or already moving. After the motion it checks the same
   again, and stops if the fingers met an obstruction or did not reach full stroke.
3. Stops any running `xela_server` and starts a new one that keeps running after
   the command ends (log: `~/.cache/xela/xela_server.log`; stop it with
   `pkill -INT -x xela_server`).
4. Fails (exit status 1) if any taxel reads above `zero_tolerance_n` right after
   the start, which means something is touching the pads.

`--plot` opens the live viewer afterwards. `--no-gripper` skips step 2 for a setup
with no gripper driver; the pads must then be clear by other means. The gripper
is reached with the `ros2` command-line tool, using the caller's `ROS_DOMAIN_ID`
and the setup files listed under `[xela_start]` in the configuration.

Each broadcast contains the latest reported values for every published pad
(indices 1..64); this does not guarantee simultaneous taxel sampling.
`status` prints one snapshot as JSON and
disconnects. `stream` prints one JSON object per snapshot until Ctrl-C.

```bash
uv run --all-extras xela-hardware status --host 127.0.0.1
uv run --all-extras xela-hardware status --config configs/examples/xela.toml
uv run --all-extras xela-hardware stream --config configs/examples/xela.toml
```

[The configuration](../configs/examples/xela.toml) points at localhost port
5000 and accepts every pad in the broadcast. Uncomment `[[xela.sensors]]` rows
to require those indices; extra pads in the same message are still returned.
If a pinned index is missing, the command fails. `uSPa46` and `XR1946` are
the same 4×6 family; `integer` values reshape to `(rows, cols, 3)` with XYZ
per taxel, row-major, cable to the right. `calibrated` newtons appear only
when the server loaded an XCAL file.

```python
from robot_hardware.xela import XelaConfig, connected_stream

config = XelaConfig.from_toml("configs/examples/xela.toml")
with connected_stream(config) as client:
    frame = client.read()
    for sensor in frame.sensors:
        print(sensor.index, sensor.model, sensor.xyz.shape)
```

The context manager yields an owned `XelaClient` and closes the WebSocket on
exit. It does not launch `xela_server`, bring up `can0`, or zero the pads.
`read()` skips the welcome packet and returns the next data snapshot. Host
`time` is the server Unix timestamp, not a robot clock. Raw `integer` counts
are not automatically a calibrated contact force. Connection failures print
the exception type and message on stderr and exit nonzero.

## Live XELA viewer

Install the optional desktop viewer and launch it from this code repository:

```bash
uv sync --all-extras
uv run --locked --all-extras xela-hardware plot \
  --config configs/examples/xela.toml
```

Each connected pad gets a Z heatmap and three scrolling XYZ traces. Click a map
cell to select its trace; numbering is one-based, row-major with the cable to
the right. The viewer supports mixed pad sizes. It keeps missing pads visible
as stale, and replaces a panel if the model or layout changes at its index.

The viewer starts in **Force (N)** when a correctly shaped, finite server
`calibrated` field is available; otherwise it starts in raw unsigned counts.
Missing/invalid calibration in force mode leaves gaps and reports unavailable;
raw counts are never relabeled or linearly converted to newtons. Force history
uses the server calibration and is not independently verified.

For uSPa46 / XR1946, the sensitivity selector applies these display presets from
[the July 23, 2025 datasheet, Table 1, page 3](https://xelarobotics.com/wp-content/uploads/2025/12/uSPa46_Specsheet_Jul_2025.pdf#page=3):

| Preset | Fx/Fy per taxel | Fz per taxel | Delta X/Y counts | Delta Z counts |
|---|---:|---:|---:|---:|
| H (assumed factory default) | ±0.87 N | 0–7.35 N | ±1388 | 0–10085 |
| L | ±0.92 N | 0–6.98 N | ±1100 | 0–8065 |

These are individual-taxel ranges, not whole-pad limits. The selector neither
reads nor changes the hardware sensitivity. Other models use manual display
limits without claiming this datasheet applies. X/Y use the left trace axis;
Z uses its own right axis so the larger normal-force range does not compress
shear detail. Raw traces retain 0–65535 count limits.

With the pad unloaded, press **Use current baseline** to switch that panel to
signed delta counts and show XY arrows. This subtracts a viewer-only snapshot;
it does not zero the sensor or change calibration. Delta counts are not newtons.
The XY convention is +X right and +Y up, with arrows clipped to their cells.
**XY … / arrow** sets the shear trace and arrow range; **Z min/max** sets both
the heatmap and normal trace. Limits remain fixed until changed. Switching mode
or sensitivity restores the selected preset; mouse pan/zoom also works on traces.

`--fps 60` sets the display target (1–120); `--history 10` selects the rolling
time window (positive, at most 60 seconds). Qt's integer-millisecond timer means
the default nominal cadence is about 59 updates/sec. A receiver thread reads
continuously into fixed NumPy rings, independently of the GUI timer. The viewer
retains every received pad update whose sensor timestamp changes; repeated
broadcasts of the same timestamp do not duplicate history or refresh pad age.
When a timestamp is absent/invalid, age is explicitly labeled as receive age.
Host monotonic time supplies the trace axis; it is not a synchronized robot clock.

The header shows received broadcasts/sec, display update FPS, receive age,
sequence gaps and sequence resets. Each panel shows the server-reported range of
per-taxel UPS and age since its last observed timestamp change. These rates are
different: a fast routine broadcast can repeat old or partially updated taxels.
Pad and connection indicators become stale after 500 ms without an observed
update. Pad age is not a guarantee that every taxel is fresh.

The viewer keeps running through a failure and resumes without a relaunch:

- **Sensor dropout.** When a pad stops sending, `xela_server` keeps broadcasting
  for it, first with null forces and then with zero counts as well. The reader reports this as
  `XelaSensorDropout` (a `ValueError`), the header shows `SENSOR DROPPED`, and the
  viewer waits on the open connection until data returns. A dropout of one pad
  holds the display of every pad, because the snapshot is rejected as a whole.
- **Server or transport failure.** The header shows `DISCONNECTED` with the cause
  and the viewer reconnects every second.

Each change of state prints one timestamped line on stderr. The exit status is 1
only when the window is closed during a failure. The viewer never restarts
`xela_server`, the CAN link or the sensor's power; those stay with the operator.
`status`, `stream` and `record` do not retry: they stop with the same error.
Close the window or press Ctrl-C to stop reception and close the connection.
The viewer caps the configured socket timeout at one second for shutdown.

Each pad's ring holds `ceil(history_seconds * 2000)` samples. Overwriting samples
still inside the requested time window increments **history overruns**; normal
expiration does not. This is a bounded visualization buffer, not a lossless
experiment recorder. Peak-preserving downsampling affects trace drawing only.
GUI dependencies are loaded only by `plot`; `status` and `stream` remain usable
without Qt. `xela_server` must already be running.

## Record XELA contact trials

Coordinate the start with the person applying force. The recorder never actuates
hardware, zeroes a pad, or assumes that an idle recording establishes force range.
Record all published pads by default:

```bash
uv run --locked --all-extras xela-hardware record \
  --config configs/examples/xela.toml \
  --duration 60 --output recordings/xela-contact-001.jsonl \
  --note "Manual unloaded baseline, pressing, shear, release"
```

Add `--sensor 1` to save only server sensor index 1 (not CAN controller ID 1).
The duration starts after connecting. Ctrl-C stops early and saves the captured
data. The path must be new; existing recordings are never overwritten. Sensor
selection controls what is saved; expectations in the TOML file still apply to
the incoming stream.

For a coordinated 60-second trial, an example is 0–10 seconds unloaded, 10–30
seconds pressing and releasing, 30–50 seconds shear while maintaining contact,
and 50–60 seconds unloaded again. These are manual instructions, not automatic
phase labels or verified contact events. The operator decides the applied load.
Both pads may remain connected while the operator presses just one.

JSONL records are written incrementally with bounded buffering and a flush about
once a second. The first line is metadata, each `sample` line contains one
broadcast, and the final `summary` line reports status and statistics. Every
broadcast is retained, including repeated sensor timestamps. Nothing is reduced
to the plot frame rate. The recording stores raw XYZ arrays, sensor and server
timestamps, host receive timestamps, sequence numbers, model/layout and optional
`calibrated`, `temp` and `ups` fields. This captures what the server publishes;
it does not guarantee synchronized taxels or recover data already missed upstream.

The terminal prints the same summary after stopping:

- `sensors["1"]`, `sensors["2"]`, etc.: each pad's statistics over all its taxels.
- `overall`: extrema across every recorded pad and taxel.
- `raw_counts`: per-axis `min`, `max`, `max_abs`, ordered X, Y, Z.
- `calibrated_force_N`: the same statistics ordered Fx, Fy, Fz, **only** from
  correctly shaped, finite server-calibrated values; `null` if none were available.
  These are server calibration outputs, not independently verified forces.
- `calibrated_frames` and `invalid_calibrated_frames`: coverage for the force
  statistics; absent calibration is never replaced with zero forces.
- `sequence_gaps`, `sequence_resets`, `receive_timeouts`, per-pad `repeated_timestamps` and
  `missing_broadcasts`: stream diagnostics, separate from sensor sampling rate.

These maxima are **individual taxel components**, not sums over a pad. Signed
maximum and maximum magnitude are different: e.g. Fy values −5 and +2 have
`max=2` and `max_abs=5`. A model/layout change at an existing index stops the run
instead of combining unlike sensors. A connection, parsing, or selected-pad
failure retains earlier samples and writes `status="error"`; CLI exit is nonzero.
Transient receive timeouts are counted and retried until the deadline. Non-finite
JSON values stop the run with an error; malformed finite calibration lengths
remain recorded but are excluded from force statistics. An empty timed run is
also nonzero. Disk failures propagate and may leave an
incomplete final line; abrupt process termination may lose buffered data and
omit the summary. A successful flush is not a power-loss durability guarantee.

Load saved samples for analysis without assuming the footer exists:

```python
import json
import numpy as np

with open("recordings/xela-contact-001.jsonl") as stream:
    records = [json.loads(line) for line in stream]
samples = [r for r in records if r["record_type"] == "sample"]
pad1 = [(r["elapsed_s"], s) for r in samples for s in r["sensors"] if s["index"] == 1]
t = np.array([elapsed for elapsed, _ in pad1])
xyz = np.array([s["xyz"] for _, s in pad1], dtype=np.uint16)
# xyz: (broadcasts, rows, columns, 3). Cast to float before subtracting a baseline.
```

## GelSight Mini over USB

The Mini enumerates as a UVC camera. `status`, `stream`, and `plot` capture with
OpenCV against `/dev/v4l/by-id/...`. The authored `liveview` command captures
through pinned [gsrobotics](https://github.com/gelsightinc/gsrobotics) in
`vendor/gsrobotics` (GPL-3.0). Power is supplied over USB. Empty `cameras:` in
[the configuration](../configs/examples/gelsight.yaml) opens every by-id node
whose name looks like a GelSight Mini **and** that advertises Video Capture.
A Mini also enumerates a `*-video-index1` metadata node; discovery ignores it.
`ports` still lists every by-id path so you can see both. Pin `*-video-index0`
after `gelsight-hardware ports` if you have two units or extra webcams. Width,
height, fps, timeout, crop, and viewer refresh live in that YAML; there are no
CLI overrides. Requested size and fps are not what the Mini streams: this unit
only offers 3280×2464 MJPG at 25 fps, then the client resizes. Capture asks
OpenCV for a one-frame buffer. `plot_fps` defaults to 25 so the window matches
the product-sheet rate; the RGB panel is reuploaded only when a new snapshot
arrives. Requested fps is not a measured rate.

`status` prints one JSON snapshot of metadata and mean RGB, without pixels, then
releases. `stream` prints one JSON object per grab until Ctrl-C. USB cameras are
not hardware-synced; one snapshot is one sequential grab round. Host `time` is
monotonic, not a camera clock.

```bash
uv run --all-extras gelsight-hardware ports
uv run --all-extras gelsight-hardware status --config configs/examples/gelsight.yaml
uv run --all-extras gelsight-hardware stream --config configs/examples/gelsight.yaml
uv sync --all-extras
uv run --locked --all-extras gelsight-hardware plot \
  --config configs/examples/gelsight.yaml
```

Kivy liveview is a uv **group**, not an extra. It is authored code that imports
vendor `GelSightMini`; it does not run `demo_liveview.py`. `--all-extras` does
not install Kivy.

```bash
git submodule update --init --recursive vendor/gsrobotics
uv sync --locked --extra gelsight --group gsrobotics
uv run --locked --extra gelsight --group gsrobotics gelsight-hardware liveview \
  --config configs/examples/gelsight.yaml
```

The spinner values are Mini capture by-id paths. On Linux the vendor open call
uses that path's index in its `/dev/v4l/by-id/*` listing; the spinner still
hides ZED and `*-video-index1`. Keep `plot` in another process. YAML
`border_fraction` is passed through (authored default 0.0). Save Image and
recordings write under `~/Desktop`. Liveview that imports the vendor is a
combined GPL-3.0 program for lab use.

```python
from robot_hardware.gelsight import GelSightConfig, connected_stream

config = GelSightConfig.from_yaml("configs/examples/gelsight.yaml")
with connected_stream(config) as client:
    frame = client.read()
    for camera in frame.cameras:
        print(camera.device, camera.rgb.shape, camera.mean_rgb)
```

The context manager yields an owned `GelSightClient` and releases every
`VideoCapture` on exit. It does not run marker tracking, depth, or recording.
Missing OpenCV prints the GelSight-extra install message. Missing Qt prints the
viewer install message. Connection failures print the exception type and
message on stderr and exit nonzero.

## Bota SensONE over EtherCAT

The force/torque sensor on the LBR Med 7 flange (under the gripper) is a Bota Systems
SensONE **BFT-SENS-ECAT-M8, serial SN000174, firmware V1.3.8**: Gen 0, CANopen over
EtherCAT, M8 connector (read from the device, 15 November 2026). Manuals for this unit
(ask Bota Systems for them; they are not in this repository):

- Gen 0 user manual (Bota, August 2023): states,
  SINC/FIR filters, EtherCAT PDO 0x6000 and SDO object dictionary (Table 19).
- SensONE Gen 0 datasheet (Bota, Rev. A,
  January 2025) and the BFT-SENS-ECAT-M8 datasheet
  (Bota, February 2022, from the reseller Unchained Robotics): up to 1000 Hz, 6-axis IMU,
  power 9-70 V / 1.5 W on the sensor's own M8 pins, noise-free resolution 0.3 N (6 sigma at 100 Hz).

The Gen A manuals (LED tables, default IP 169.254.8.177, Bota Socket) do **not** apply to
this unit. Gen 0 sensors may show no LEDs.

### Wiring

Sensor M8 cable → Bota EtherCAT power injector, port **POE**; injector **DC** ← its 12 V 1 A
supply; injector **LAN** → a network port used only for the sensor (here a USB-to-Ethernet
adapter). A switch does not work for EtherCAT, and a PoE
switch does not power the sensor: power comes only from the injector. When the sensor is
powered the adapter shows a link at 100 Mb/s (`cat /sys/class/net/<if>/speed`).

### Install and raw-socket rights

```bash
uv sync --locked --extra bota            # Bota's bota-driver 1.1.18 and pysoem 1.1.13
cp "$(readlink -f .venv/bin/python)" .venv/bin/python3.12-ecat
sudo setcap cap_net_raw,cap_net_admin+ep .venv/bin/python3.12-ecat   # once per venv
```

EtherCAT sends raw Ethernet frames. Bota's driver needs `cap_net_raw`; pysoem (settings
commands) also needs `cap_net_admin`. The rights go to a private copy of the interpreter
inside the git-ignored venv, never to the system Python (Bota's own example scripts do the
same). Recreating the venv removes the copy; repeat the two lines. Run every command with
that copy:

```bash
PY=.venv/bin/python3.12-ecat
$PY -m robot_hardware.bota.cli status   --interface <port>
$PY -m robot_hardware.bota.cli stream   --interface <port>
$PY -m robot_hardware.bota.cli record   --interface <port> --output recordings/rest.jsonl --duration 60
$PY -m robot_hardware.bota.cli settings --interface <port>   # read-only
```

`bota-hardware` is the same CLI as a console script, but a console script runs the
venv's plain Python, which lacks the rights.

### What a sample is

Gen 0 EtherCAT is polled: `read_frame()` returns the driver's latest frame and repeats it
between sensor updates (`read_frame_blocking()` is refused for this interface). The PDO
carries no timestamp or counter, so `BotaClient.read()` returns a frame when its wrench
or its `invalid` flag changes and stamps it with this host's `time.time_ns()` and
`time.monotonic_ns()`. Two consecutive sensor updates with bit-identical values cannot be
told apart from a repeated frame and are recorded once. `read(stop)` returns early with
`ReadCancelled` when the event is set (the recorder uses this for Ctrl-C). Recording
statistics use samples whose six wrench values are finite; the summary counts the others. The
frame's own `timestamp` is the driver's counter (µs since the driver started, advancing
every EtherCAT cycle), not a device clock. XELA samples carry `xela_server`'s Unix time
on the same host, so both sensors share one clock. The SINC length (51 → ~1000 Hz) is set
by the driver at every start and not saved. No tare is done.

Measured at rest on 15 November 2026 (SINC 51): 1016.9 Hz; host-seen interval median
1000 µs, 5-95 % 833-1111 µs; noise std at 1 kHz 0.06 N per force axis, 0.0009-0.0019 Nm per
torque axis; temperature 34.8 °C steady. Only the `invalid` status bit exists for Gen 0.

### Axes and sign

Force and torque are those **applied to the tool side** (the tool's weight reads along
gravity), in the sensor frame. In the flange frame (`lbr_link_ee`):
**x_s = +y_flange, y_s = -x_flange, z_s = +z_flange** (along the tool, away from the robot).
The IMU (acceleration, angular rate) has the same axes. Checked with the arm connected and
the flange squared to the base: gravity in two poses fits a 0.998 kg tool with its centre
of mass 0.058 m along z_s; the IMU gives the same axes; a downward push matches.

### Stored calibration (done once, 15 November 2026)

The unit arrived sending raw counts (integers in the thousands): the stored setting
"calibration matrix active" (SDO 0x8010:01) was 0. The sensor reloads its stored settings
at every EtherCAT INIT, so the value must be **saved** to survive Bota's driver. It
was therefore written to 1 and saved (0x8030:01 = 1) from a fresh INIT, so no
other setting changed. To repeat on a new or reset unit:

```bash
$PY -m robot_hardware.bota.cli calibration-on --interface <port> --yes
```

It first checks that the connected device is the configured one (product name from
SDO 0x1008, serial number from 0x1018:04, e.g. `SN000174` = 174) and writes nothing to any
other unit; then it reads the value back after a restart and fails if the save reports an
error. `settings` prints the same identity with the settings and writes nothing. Undo:
write 0x8010:01 = 0 and save. Stored settings before the change: calibration 0,
temperature compensation 0, IMU 0, SINC 384, FIR disabled, F/T offsets 0.

## Upstream references and verification

Robotiq's [Python driver directory](https://github.com/robotiq/robotiq.github.io/blob/main/docs/drivers/2F%20hande/SDK/Python/index.mdx)
links to the third-party [pyRobotiqGripper](https://github.com/castetsb/pyRobotiqGripper)
project. Its [API documentation](https://pyrobotiqgripper.readthedocs.io/en/latest/)
may describe a newer version than the locked installation. Robotiq's own
[C++ SDK](https://github.com/robotiq/grippers) is a separate integration route.
The lock pins [pyRobotiqGripper 3.2.5](https://pypi.org/project/pyrobotiqgripper/3.2.5/)
and includes pandas for the SDK fault-diagnostic path. The inspected 3.3.13
wheel calls a missing `statusHistory()` method on gripper faults. The selected
3.2.5 reports gripper faults correctly, but malformed Modbus error responses can
still raise upstream `IndexError` or `AttributeError`. The CLI prints the error
type/message and exits nonzero; the Python context propagates the original error.

The Python driver supports the 2F-85, 2F-140 and Hand-E families; confirm the
physical model before adopting any dimension or calibration.

Local tests exercise the installed SDK with a fake Modbus client, checking that
connection/status never write registers and that connections close on context
exit. A read-only bench check also returned status from the configured lab adapter.
Activation, motion and tactile calibration still require separate bench checks.

The XELA client uses [websocket-client 1.9.2](https://pypi.org/project/websocket-client/1.9.2/)
against the JSON schema in XELA Sensor Server 1.8.1. Local tests parse
multi-pad snapshots and drive the real library with a fake socket. A live
`xela_server` bench check remains separate.

GelSight `status` / `stream` / `plot` follow [gsrobotics](https://github.com/gelsightinc/gsrobotics)
`GelSightMini` as the UVC reference and pin
[opencv-python-headless 4.11.0.86](https://pypi.org/project/opencv-python-headless/4.11.0.86/).
`liveview` imports the same class from the pinned `vendor/gsrobotics` submodule.
Local tests fake `VideoCapture` for 1..N Minis and drive the real OpenCV class
with that fake. A live Mini bench check remains separate. Marker tracking and
depth reconstruction are not part of this setup.

The Bota client uses Bota's own [bota-driver 1.1.18](https://pypi.org/project/bota-driver/1.1.18/)
(published by Bota Systems; examples at [bota_driver_py_example](https://gitlab.com/botasys/drivers/bota_driver_py_example))
and [pysoem 1.1.13](https://pypi.org/project/pysoem/1.1.13/) for the settings objects.
Local tests use a fake driver and a fake EtherCAT slave. Live checks on SN000174 on
15 November 2026: `status`, `record` and `settings` (see the Bota section above).
