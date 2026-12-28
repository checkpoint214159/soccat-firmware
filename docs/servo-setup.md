# Servo setup

Every new XL330 is ID 1 at 57,600 baud, so two new servos on one bus answer at once and can't
be told apart. Set up **one servo at a time**, with only that servo on the bus, then label it
with its ID.

Commands here use the bench setup from [bench-test.md](bench-test.md) (`--port COM5`). On the
robot, leave `--port` out: it defaults to `/dev/ttyS2`.

## Per servo

Take the ID from the map (`soccat-servo ids`). Example for the left knee, ID 4:

[Desktop – PowerShell]

```powershell
soccat-servo --port COM5 --baud 57600 set-id 1 4
soccat-servo --port COM5 --baud 57600 set-baud 4 1000000
soccat-servo --port COM5 configure 4
soccat-servo --port COM5 status 4
```

1. **`set-id 1 4`** renumbers the servo from 1 to 4. It refuses if ID 4 already answers, and
   turns torque off first because the ID is stored in EEPROM.
2. **`set-baud 4 1000000`** switches the servo to 1 Mbps, the robot's bus speed, and checks it
   answers there. Every servo on one bus must use the same speed. From here on, leave out
   `--baud 57600`: the default is 1,000,000.
3. **`configure 4`** writes the battery-power settings below.
4. **`status 4`** checks voltage, temperature, angle and errors.

Then stick a label with the ID on the servo, unplug it and do the next one.

## Settings and why

The servos will get a regulated 5 V supply. These settings are right for it, and also keep the
servos safe on the 2-cell pack (6.6–8.4 V, above the XL330's 6.0 V rating) until then. At 5 V the
cap does nothing: `pwm-cap` writes the full 885.

| Register | Value | Set by | Why |
|---|---|---|---|
| Shutdown (63) | 52 | `configure` | Torque off on overload, electrical shock, overheating. The input-voltage bit stays off: a charged pack is above the 7.0 V Max Voltage Limit and would otherwise latch every servo off. 52 is the factory value; `configure` makes sure of it. |
| Return Delay Time (9) | 0 | `configure` | Servos reply at once instead of after 500 µs; matters with 16 servos in a fast control loop. |
| PWM Limit (36) | 885 | `configure` | Factory maximum. The 6 V cap goes in Goal PWM instead, because PWM Limit only takes effect at boot. |
| Baud Rate (8) | 3 (1 Mbps) | `set-baud` | Fast enough for 16 servos per control step. |
| Goal PWM (100) | 885 × 6.0 ÷ pack volts | `pwm-cap` | Holds the motor to about 6 V: 648 on a full 8.2 V pack, 885 at 6 V and below. Goal PWM is RAM, so it resets at power-up: write it after every power-on and keep it updated as the pack drains. |

## On the robot

Once all servos are in and the board is set up ([board-setup.md](board-setup.md)):

[Robot – SSH]

```bash
soccat-servo scan
soccat-servo status
soccat-servo pwm-cap --interval 10
```

- `scan` should list IDs 1–16. The IMU board may show up too, depending on its firmware.
- `pwm-cap --interval 10` rereads the pack voltage every 10 s and rewrites the cap. Press
  Ctrl+C to stop. The walking software should take this job over later.
