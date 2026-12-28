# soccat-firmware

Low-level software for **SoCCat**, the 25 cm walking cat robot for NUS SoC: bring-up tools, and
the start of the C++ program that runs the walking policy on the robot.

- **Board setup** for the Radxa ZERO 3W, so the robot HAT can use its servo bus.
- **`soccat-servo`**, a command-line tool to find, number, configure and check the 16
  Dynamixel XL330-M288-T servos.
- **`onboard/`**, the control loop in C++. So far it has the walking policy and the servo and IMU
  drivers, not yet the loop that joins them.
- **Hardware notes**: which board is which, connector pinouts, power, and the servo ID map.

The full wiring diagram is the "SoCCat XL330 wiring" artifact (draft v0.9); this repo's
[`docs/hardware.md`](docs/hardware.md) is the text summary of it.

## Contents

| Path | What it is |
|---|---|
| `board/setup-board.sh` | One-time Armbian setup: gives UART2 (pins 8/10) to the servos. [Docs](docs/board-setup.md) |
| `soccat_firmware/` | The `soccat-servo` tool and the XL330 control table |
| `onboard/` | The walking policy and the drivers in C++, and the tool that converts trained models. [Docs](onboard/README.md) |
| `docs/hardware.md` | Boards, pinouts, power, servo IDs |
| `docs/bench-test.md` | Testing servos on a desk with the hub, a battery and a U2D2 |
| `docs/servo-setup.md` | Numbering and configuring each servo, and why each setting |
| `tests/` | Tests that run without hardware (`pytest`) |

## Install

Python 3.9 or newer. In every command block below, the line above it says where it runs:
**[Desktop – PowerShell]** is your Windows PC, **[Robot – SSH]** is a terminal logged into the
robot.

[Desktop – PowerShell], from the folder you cloned this repo into:

```powershell
py -m pip install -e .
soccat-servo --help
```

[Robot – SSH], from the folder you cloned this repo into:

```bash
sudo apt install -y git python3-venv
python3 -m venv ~/soccat-venv
~/soccat-venv/bin/pip install -e .
echo 'export PATH="$HOME/soccat-venv/bin:$PATH"' >> ~/.bashrc
source ~/.bashrc
soccat-servo --help
```

- The venv keeps these packages separate from the system Python, which Armbian manages.
- The `PATH` line lets you type `soccat-servo` instead of its full path, now and after every
  login.

## Quick start

1. **Bench-test servos first** (no robot needed): [`docs/bench-test.md`](docs/bench-test.md).
2. **Number and configure every servo** before it goes into the robot:
   [`docs/servo-setup.md`](docs/servo-setup.md).
3. **Set up the board** once, before fitting the HAT: [`docs/board-setup.md`](docs/board-setup.md).
4. **On the robot**, check the whole bus:

   [Robot – SSH]

   ```bash
   soccat-servo status
   soccat-servo pwm-cap
   ```

## Commands

| Command | What it does |
|---|---|
| `soccat-servo ids` | Print the servo ID map (no hardware needed) |
| `soccat-servo scan [--all-bauds]` | List every servo that answers |
| `soccat-servo set-id OLD NEW` | Renumber one servo (only that servo on the bus) |
| `soccat-servo set-baud ID BAUD` | Change one servo's bus speed |
| `soccat-servo configure [IDS]` | Write the battery-power settings |
| `soccat-servo status [IDS]` | Voltage, temperature, angle, errors |
| `soccat-servo pwm-cap [--interval S]` | Hold the motors to about 6 V on a 2-cell pack |
| `soccat-servo wiggle ID` | Small test move, then torque off |

`--port` picks the serial port (`COM5`, `/dev/ttyUSB0`, default `/dev/ttyS2`) and `--baud`
the bus speed (default 1,000,000; new servos use 57,600). `SOCCAT_PORT` and `SOCCAT_BAUD`
set the defaults.

## Tests

```bash
pip install -e ".[test,policy]"
pytest
```

The C++ tests also need `cmake` and a C++20 compiler; without them they are skipped.

The servo tests run against an in-memory fake bus that refuses EEPROM writes with torque on,
like a real XL330. The board-script tests run `setup-board.sh` on a copy of a stock
`armbianEnv.txt` with `systemctl` stubbed out.

## Credits

The servo power scheme and board setup follow Pollen Robotics' Microduck
(`pollen-robotics/microduck`, Apache-2.0) and their robot HAT design
(`pollen-robotics/elec_RPI_Robot_HAT`). The servo hub is from the Microduck community kit
(`jyg9/microduck-community-kit`).
