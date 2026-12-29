# Control loop in C++

The parts of the program that will walk SoCCat, without Python or ONNX Runtime:

- **Policy** (phase 1): the network, its 68 inputs, the gait clock and the left-right mirror.
- **Drivers** (phase 2): the 16 XL330 servos and the IMU board on the servo bus.

- **Control loop** (phase 3): `soccat-control` joins them 50 times a second, with the safety stops.

`soccat-control` **moves the robot**. It has only run on a simulated one: bench tests come first (phase 4).
`soccat-policy` and `soccat-bus` cannot move it: the first never opens the bus and the second only sends read
requests.

| Path | What it is |
|---|---|
| `src/contract.hpp` | The 68 inputs and 16 joints, as fixed sizes |
| `src/model.*` | Reads a `.scpol` policy file and refuses a damaged one |
| `src/network.*` | The network itself |
| `src/policy.*` | One control step: sensors and command in, 16 joint offsets out |
| `src/serial_port.*`, `src/dynamixel.*` | The serial line and Dynamixel protocol 2.0 |
| `src/imu.*` | Turns the IMU board's sample into turn rate, gravity and heading |
| `src/body.*` | The robot as 16 joint angles and an IMU: setup, torque, read, write, 6 V cap |
| `src/controller.*` | The loop's logic: modes, falls, power, gestures, which policy is in charge |
| `src/link.*`, `src/protocol.hpp` | The local socket to the Python API, and its messages |
| `src/robot_config.*` | One robot's settings, made from its `robot.yaml` |
| `src/control_main.cpp` | The `soccat-control` command |
| `python/` | MicroSocCat's control page and API, driving `soccat-control` |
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
then the P, I and D gains, then Goal PWM. Position mode is Operating Mode 3. The policies were trained on a model of it,
so do not set the servos to mode 5 (current-based position): `setup()` changes them back. Goal PWM follows the same 6 V rule as `soccat-servo pwm-cap`. If the
supply voltage cannot be read, setup fails rather than leave the motors uncapped. `soccat-control` runs it on every
start, before it switches any motor on. Torque is switched off when the program ends normally.

While the motors are on, `soccat-control` reads the voltage and rewrites the cap every second. So the motors get about
6 V however full the battery is:

| Battery | 8.4 V | 7.4 V | 6.6 V | 6 V and below |
|---|---|---|---|---|
| Goal PWM | 632 | 718 | 805 | 885, no cap |

## The control loop

`soccat-control` owns the servo bus. MicroSocCat's control page and API run beside it in Python, and send it what
the robot should do now over a local socket that only the same user can open:

```bash
export PYTHONPATH=MICROSOCCAT/runtime
python onboard/python/soccat_onboard.py config robot.yaml PACK_FOLDER robot.conf
onboard/build/soccat-control robot.conf POLICY_FOLDER control.sock
python onboard/python/soccat_onboard.py serve robot.yaml PACK_FOLDER control.sock     # http://127.0.0.1:8765
```

`robot.yaml` is the file MicroSocCat's `calibrate` writes, `PACK_FOLDER` is a model pack, and `POLICY_FOLDER` holds
what `export_policy.py` made from it. To try this without a robot, give `config` the `robot.yaml` that MicroSocCat's
`runtime/sim_robot.py` writes.

What stops the robot:

| When | What it does |
|---|---|
| Every start | Motors off until asked. Refused without calibration, with the supply too low or too high, with a hot servo or a joint far out of range |
| No command for 0.5 s | Stands still and keeps its balance; sitting, it stays seated |
| No sensors for 0.2 s, a number that is not finite, or a dead serial line | Motors off |
| Supply too low or too high, or a servo at 70 °C, for 5 s | Sits down, then motors off 3 s later |
| Not up 30 s after a fall | Motors off |
| The program is stopped | Motors off |

The supply limits come from `bus_volts` under `servo` in `robot.yaml`:

| `bus_volts` | Supply | Too low | Too high |
|---|---|---|---|
| left out (default) | the battery | under 6.4 V | over 9 V |
| `5` | regulated 5 V | under 4.5 V | over 5.5 V |

Leave it out: the robot runs from the battery. `5` is for a converter, such as on a bench. The robot then cannot see
how full the battery is.

**Current limit.** `max_current_a` under `servo` in `robot.yaml` limits the supply current of each motor at stall. With
`bus_volts` set it is 0.6 A unless you give another value, and `0` switches it off. On the battery there is no limit
unless you set one. The factory XL330 firmware applies its own Current Limit and Goal Current only in the
current-based modes, not in position mode, which the policies use. So `soccat-control` turns the limit into Goal PWM:
885 × √(amps × 3.4 Ω ÷ supply volts), refreshed every second, or the 6 V cap if that is lower. 3.4 Ω is 5 V ÷ 1.47 A,
ROBOTIS' stall figure. It is not a strict limit: a motor turned backwards by its load, as in a fall, can draw more.

0.6 A (Goal PWM 565 at 5 V) is a starting value, agreed on 28 Dec 2026. Measure it on one real motor before relying on
it. **The policy must be trained with the same limit**, as a
duty limit of √(amps × 3.4 ÷ volts), which is `max_pwm` in the BAM motor model.

**Power limit.** `max_power_w` limits the same thing in watts: 885 × √(watts × 3.4 Ω) ÷ supply volts. The motors then
stay equally strong as the battery drains. 8 W gives each motor about 5.2 V: Goal PWM 550 at 8.4 V, 624 at 7.4 V and 699
at 6.6 V. The lowest of all limits counts.

**Easing off near the end stops.** Joint targets are normally clipped at the joint limits. The v1.5 policies were trained
without that clip, and ask for targets past the limits to push harder when they get up. `ease_end_stops: true` under
`servo` in `robot.yaml` allows that while a joint is far from its limit: a target may lie ahead of the joint by 4 times
what is left to the limit, and never past ±2.9 rad. At the limit, the old clip is back. It also sets `max_power_w` to 8
unless you give another value, and `0` switches that off. In simulation at 7.4 V and 8 W, out of 24 falls:

| | Got up within 9 s | Fastest hit on an end stop | Highest total current | Highest in one cable chain |
|---|---|---|---|---|
| off (default) | 2 | 4.0 rad/s | 10.5 A | 5.1 A |
| on | 21 | 8.6 rad/s | 11.9 A | 5.3 A |

On a nearly empty battery (6.6 V) the currents with it on reach 12.8 A in total and 6.0 A in one chain.

**It is off by default: do not use it on the robot yet.** Joints hit their end stops about twice as fast, and the cable
plugs are rated for about 3 A per pin. First test one joint on a bench against its end stop, with the motor's
temperature and its overload shutdown watched, and check the plugs and wiring.

**Position P gain.** The robot uses the gain in the model pack unless `p_gain` under `servo` in `robot.yaml` sets
another. The gain sets a share of the supply voltage, so the same number is softer at 5 V. The v1.5 policies were
trained at 400 on 6.5–8.2 V. In simulation at 5 V, 400 makes them walk and turn about a quarter slower, and 590 brings
back their normal speed. Neither gets them up after a fall, unless `ease_end_stops` is on. Policies trained at 5 V need the gain they were trained with.

If `soccat-control` itself crashes or is killed, the servos keep holding their last position until it starts again,
when it switches them off first. The XL330's Bus Watchdog could cover that gap; it needs a bench test.

Not done yet: a system service, and MicroSocCat's `push`, `doctor` and `calibrate` while `soccat-control` runs.
Stop it before using them.

## Tests

`pytest onboard/tests` builds the programs and runs them on fake servo buses. With MicroSocCat and
soccat_rl's environment it also compares every step with the Python runtime and walks the simulated robot:

```bash
MICROSOCCAT=/path/to/MicroSocCat pytest onboard/tests
```
