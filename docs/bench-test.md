# Bench-testing servos

Test and number servos on a desk before they go into the robot. You need:

- the `dxl_hub` v1.2 with its battery connector, and a charged 2-cell pack
- a **ROBOTIS U2D2** (USB to Dynamixel adapter; it carries data only, not power)
- ROBOTIS 3-pin cables (Robot Cable-X3P)
- a multimeter
- this repo installed on your desktop ([README](../README.md#install))

The hub powers the servo from the battery. The U2D2 plugs into another hub socket and links the
bus to your computer.

## 1. Check the hub (once)

All on the bench, with nothing plugged into the hub except the battery.

1. **Socket pin order.** Multimeter on DC volts, black probe on pin 1, red on pin 2 of each
   socket: expect +6.6 to +8.4 V. Pin 3 should read near 0 V.
   - *Why:* if pin 3 shows battery voltage, the board is wired the Feetech way and would put
     battery power on an XL330's data pin. Stop if so.
2. **Capacitor rating.** If the board has a large round capacitor, its printed voltage must be
   10 V or more.
   - *Why:* a capacitor rated below the pack voltage can fail short.
3. **No short.** With the battery *unplugged*, resistance between the battery + and − pads must
   not stay near 0 Ω (with a big capacitor it starts low and climbs; that's fine).
   - *Why:* the hub has no fuse.

A 5 A inline fuse between the battery connector and the hub is worth adding for bench work.

## 2. Connect

Battery unplugged:

1. Servo into one hub socket.
2. U2D2 into another hub socket, with a 3-pin cable.
3. U2D2 USB into your desktop.
4. Plug the battery in **last**; unplug it **first** before changing anything.

Find the U2D2's COM port in Device Manager under "Ports (COM & LPT)", e.g. `COM5`.

## 3. Find the servo

[Desktop – PowerShell]

```powershell
soccat-servo --port COM5 scan --all-bauds
```

- *What it does:* asks every ID from 0 to 20, at 57,600 and 1,000,000 baud.
- *Expected:* a new servo shows as `[1] left_hip_yaw  XL330-M288-T`. The joint name is just the
  ID map's name for ID 1: the servo isn't numbered yet.
- *Nothing found?* Check the battery is on, the cable is in the EH socket (not a smaller one),
  and the COM port.

## 4. First move

[Desktop – PowerShell]

```powershell
soccat-servo --port COM5 --baud 57600 wiggle 1
```

- *What it does:* turns the servo 10° each way and back, then turns torque off.
- Keep everything off the horn: it asks you to confirm.

## 5. Number and configure it

Continue with [servo-setup.md](servo-setup.md): set its ID, its baud rate and the
battery-power settings, one servo at a time.

## What's normal

- **"input voltage" in `status` on a charged pack.** The pack is above the servo's 7.0 V limit.
  The Shutdown setting (52) keeps the servo running; it's a flag, not a fault.
- **Testing from a 5 V USB supply instead of the battery** works for one or two servos with
  nothing attached. A computer USB port gives 0.5–3 A; a stalled XL330 draws about 1.5 A.
