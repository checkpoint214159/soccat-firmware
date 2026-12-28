# Control loop in C++

The parts of the program that will walk SoCCat, without Python or ONNX Runtime:

- **Policy** (phase 1): the network, its 68 inputs, the gait clock and the left-right mirror.
- **Drivers** (phase 2): the 16 XL330 servos and the IMU board on the servo bus.

The loop that joins them, with its safety stops, is phase 3 and not here yet. The two commands,
`soccat-policy` and `soccat-bus`, **cannot move the robot**: the first never opens the bus and the
second only sends read requests.

| Path | What it is |
|---|---|
| `src/contract.hpp` | The 68 inputs and 16 joints, as fixed sizes |
| `src/model.*` | Reads a `.scpol` policy file and refuses a damaged one |
| `src/network.*` | The network itself |
| `src/policy.*` | One control step: sensors and command in, 16 joint offsets out |
| `src/serial_port.*`, `src/dynamixel.*` | The serial line and Dynamixel protocol 2.0 |
| `src/imu.*` | Turns the IMU board's sample into turn rate, gravity and heading |
| `src/body.*` | The robot as 16 joint angles and an IMU: setup, torque, read, write, 6 V cap |
| `src/policy_main.cpp`, `src/bus_main.cpp` | The `soccat-policy` and `soccat-bus` commands |
| `tools/export_policy.py` | Turns a MicroSocCat model pack into `.scpol` files |

## Convert a model

On the laptop. The model pack comes from `runtime/soccat.py pack` in MicroSocCat.

```bash
pip install -e ".[policy]"
python onboard/tools/export_policy.py PACK_FOLDER OUT_FOLDER
```

This writes one file per role, such as `main.scpol`. Each holds the weights, joint order, limits,
a checksum, and 256 recorded inputs with the answers ONNX Runtime gave. Models with a different
input layout, such as the older 69-input `all-in-one`, are refused.

## Build and check on the robot

[Robot – SSH], from the folder you cloned this repo into:

```bash
sudo apt install -y cmake g++
cmake -S onboard -B onboard/build
cmake --build onboard/build
onboard/build/soccat-policy check main.scpol
```

`check` replays the recorded answers and times 20,000 steps. It passes if every answer is within
0.0001 rad and 99% of the steps take under 1 ms.

To build one file on another Linux computer and copy it over instead, install
`g++-aarch64-linux-gnu` there and run:

```bash
cmake -S onboard -B onboard/build-arm -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64.cmake -DSOCCAT_STATIC=ON
cmake --build onboard/build-arm
```

## Look at the bus

[Robot – SSH], with the servos powered and no other program using the bus:

```bash
onboard/build/soccat-bus scan /dev/ttyS2
onboard/build/soccat-bus watch /dev/ttyS2 600
```

- `scan` lists which of the 16 servos and the IMU answer.
- `watch` reads all of them 50 times a second, here for 10 minutes, and reports failed reads and late
  steps. It passes if no step starts over 2 ms late and no two reads in a row fail. Add IDs at the end to
  watch only those, such as `3` for one servo on a bench.

## What the driver does to the servos

`Body::setup()` runs with torque off. It sets Return Delay 0, position mode and Shutdown 52 where they differ,
then the P, I and D gains, then Goal PWM. Goal PWM follows the same 6 V rule as `soccat-servo pwm-cap`. If the
supply voltage cannot be read, setup fails rather than leave the motors uncapped. Torque is switched off when
the program ends normally.
