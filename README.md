# Robot hardware

Reusable Linux Python clients for GelSight Mini UVC cameras, XELA WebSocket
sensor streams, Robotiq USB/RS-485 grippers and the Bota SensONE (EtherCAT)
force/torque sensor. Includes acquisition, recording,
CLI diagnostics and optional viewers. Python 3.12 is the currently tested target.

## Setup

```bash
uv sync --locked --all-extras
uv run --locked --all-extras gelsight-hardware ports
uv run --locked --all-extras xela-hardware stream --config configs/examples/xela.toml
```

Select only the extras you need: `gelsight`, `xela`, `robotiq`, `bota`, `plot`.
The Bota sensor needs a Python copy with raw-socket rights; see the Bota section
of the device guide.
`plot` supplies the thin RGB viewer; select the device extra too. Use the same
extras on `uv run` to retain their dependencies. The official-style Kivy
liveview is a separate uv **group**, not an extra:

```bash
git submodule update --init --recursive vendor/gsrobotics
uv sync --locked --extra gelsight --group gsrobotics
uv run --locked --extra gelsight --group gsrobotics gelsight-hardware liveview
```

Do not import `plot` and `liveview` in the same process. `--all-extras` does
not install Kivy. The liveview imports pinned [gsrobotics](https://github.com/gelsightinc/gsrobotics)
(GPL-3.0) from `vendor/gsrobotics`.

- [Device setup, API, recording and viewer guide](docs/hardware-setup.md)
- [Example configurations](configs/examples/)

## Use from another project

For a local editable checkout, run inside the consuming project:

```bash
uv add --editable '/path/to/robot-hardware[gelsight,xela]'
```

For remote use, add this repository as a Git dependency pinned to a commit or
release. Commit the consumer's `pyproject.toml` and `uv.lock`; it owns its own
`.venv`. This package's development lock does not override a consumer's lock.

```python
from robot_hardware.gelsight import GelSightConfig, connected_stream

config = GelSightConfig.from_yaml("configs/examples/gelsight.yaml")
with connected_stream(config) as camera:
    frame = camera.read()
```

The Python import name changed from `hardware` to `robot_hardware` when extracted
from the project it began in. The three original console command names remain unchanged;
`bota-hardware` was added in November 2026.
Experiment configurations and results stay in the research project. This package
has no dependency on simulation engines or ROS.

## ROS use

ROS nodes can install this package into a virtual environment created from the
system interpreter matching ROS binaries (Ubuntu 24.04 / Jazzy: Python 3.12).
ROS and MoveIt remain managed by apt/rosdep/colcon. Keep incompatible ML or GUI
dependencies in separate processes rather than replacing ROS's system packages.

## Development

```bash
uv sync --locked --all-extras
uv run --locked --all-extras pytest
uv run --locked --all-extras ruff check src tests
uv build
```

Tests use fake devices and do not connect to hardware. Build outputs, recordings
and virtual environments are ignored by Git.

## Licence

Apache-2.0 (see [LICENSE](LICENSE)). Copyright 2026 Rotem Atari.
The optional GelSight live view runs GelSight's gsrobotics, a submodule under GPL-3.0.
