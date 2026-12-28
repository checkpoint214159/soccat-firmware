# Walking policy in C++

`soccat-policy` runs SoCCat's trained policies without Python or ONNX Runtime. This is phase 1 of
the C++ control loop: the network, its 68 inputs, the gait clock and the left-right mirror. It
**does not talk to the servos or the IMU yet**, so nothing here can move the robot.

| Path | What it is |
|---|---|
| `src/contract.hpp` | The 68 inputs and 16 joints, as fixed sizes |
| `src/model.*` | Reads a `.scpol` policy file and refuses a damaged one |
| `src/network.*` | The network itself |
| `src/policy.*` | One control step: sensors and command in, 16 joint offsets out |
| `src/main.cpp` | The `soccat-policy` command |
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
