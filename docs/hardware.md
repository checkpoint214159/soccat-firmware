# Hardware

Text summary of the wiring diagram (draft v0.9).

## Boards

| Part | Name | Where |
|---|---|---|
| Computer | Radxa ZERO 3W (RK3566, 1 GB) | Head, lying flat, HAT facing down |
| Robot HAT | Pollen Robotics `elec_RPI_Robot_HAT`, revision **ASE01187-D1** | On the Radxa's 40-pin header |
| Servo hub | `dxl_hub` **v1.2**, 3 × JST EH sockets, passive | Trunk, above the hip servos |
| IMU board | `IMU_TO_DXL` V1.0A, talks on the servo bus | Pelvis |
| Servos | 16 × ROBOTIS Dynamixel XL330-M288-T | See the ID map |
| Battery | NP-F550, 2-cell Li-ion, 6.6 V empty, 8.2–8.4 V full | Lower back; charged outside the robot |
| Camera | Fisheye, 15-pin ribbon | Left eye |
| ToF sensor | VL53L5CX breakout | Right eye |
| Speaker | 50 mm, 8 Ω 2 W | Upper chest |

## Servo bus

- **Connector:** JST EH 3-pin, pin 1 GND, pin 2 VDD, pin 3 DATA. The XL330, the hub and the
  HAT's servo ports all use this order, so standard ROBOTIS cables fit with no adapters.
- **Never use Feetech cables.** Their order is reversed (pin 1 signal, pin 3 ground), so one
  puts battery voltage on an XL330's data pin.
- **Protocol:** Dynamixel Protocol 2.0, half-duplex TTL on one wire. New servos are ID 1 at
  57,600 baud; the robot runs at 1,000,000.
- **Voltage:** a regulated 5 V supply, decided on 28 Dec 2026. ROBOTIS recommends 5.0 V and rates
  the servo for 3.7–6.0 V. The converter is not chosen yet, so the wiring below still shows the
  battery feeding the hub directly (6.6–8.4 V). Until it changes, software caps the motor drive at
  about 6 V (Goal PWM). See [servo-setup.md](servo-setup.md).

### Topology

```
battery -> 10 A fuse -> switch -> hub power in
hub socket 1 -> pelvis splitter -> IMU board
                                -> chest splitter -> [11] neck yaw -> [12] head pitch -> HAT servo port 1
                                                  -> [13] L shoulder pitch -> [14] L shoulder roll
                                                  -> [15] R shoulder pitch -> [16] R shoulder roll
hub socket 2 -> [1] L hip yaw -> [2] L hip roll -> [3] L hip pitch -> [4] L knee -> [5] L ankle
hub socket 3 -> [6] R hip yaw -> [7] R hip roll -> [8] R hip pitch -> [9] R knee -> [10] R ankle
```

Each leg gets its own hub socket because JST EH contacts are rated about 3 A and a leg's first
cable carries the whole leg. HAT servo port 2 is spare.

### Servo IDs

| ID | Joint | ID | Joint |
|---|---|---|---|
| 1 | left hip yaw | 9 | right knee |
| 2 | left hip roll | 10 | right ankle |
| 3 | left hip pitch | 11 | neck yaw |
| 4 | left knee | 12 | head pitch |
| 5 | left ankle | 13 | left shoulder pitch |
| 6 | right hip yaw | 14 | left shoulder roll |
| 7 | right hip roll | 15 | right shoulder pitch |
| 8 | right hip pitch | 16 | right shoulder roll |

`soccat-servo ids` prints the same table.

## Robot HAT (ASE01187-D1)

From Pollen's schematic and parts list:

- **Power in through a servo port**, 5–28 V. An AP63205 buck (2 A) feeds the Radxa's 5 V
  through an LM5050 ideal diode, so no separate power lead is needed. That holds for battery
  voltage: a 5 V servo supply is the bottom of the range, and a buck converter cannot make a full
  5 V from 5 V. How the Radxa gets its power then is still open.
- **Servo ports:** 2 × JST EH 3-pin (TTL, both wired to the same battery and data lines) and
  2 × JST EH 4-pin (RS-485, unused here).
- **Servo UART:** header pins 8 (TX) and 10 (RX). On the Radxa that is UART2, the debug
  console; [board-setup.md](board-setup.md) moves the console off it.
- **IMU:** LSM6DSV16X on I2C. It moves with the head, so the walking policy uses the pelvis
  IMU board instead.
- **Audio:** TLV320AIC3104 codec, PAM8406 5 W amplifier. **Speaker on screw terminal J1**;
  J2 and J9 are microphone terminals.
- **Qwiic:** 4 × JST SH 4-pin, 3.3 V. The ToF sensor plugs into one.

## Camera

The Radxa ZERO 3W's camera socket is **22-pin, 0.5 mm pitch** (schematic connector J7). A
camera with a 15-pin 1 mm ribbon needs a 15-to-22-pin adapter ribbon, sold as a "Pi Zero camera
cable". The camera only works if the Radxa's kernel supports its sensor chip.

## Radxa ZERO 3W reference

- Power: USB-C port 1, 5 V. With the HAT fitted, the HAT powers it from the battery.
- Debug UART: pins 8 (TX) and 10 (RX), 1,500,000 baud. Taken over by the servo bus once
  `setup-board.sh` has run.
- 40-pin header GPIO is 3.3 V only.
- OS: Armbian Minimal for the Radxa ZERO 3 (vendor kernel 6.1).
