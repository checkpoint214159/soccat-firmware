# Board setup (Radxa ZERO 3W, Armbian)

Run this **once per board**, before fitting the robot HAT.

## Why

The HAT sends servo data on header pins 8 and 10. On the Radxa ZERO 3W those pins are UART2,
which Armbian uses as its serial console: the same pins the USB-serial adapter (CP2102) uses for
a login prompt. A UART can't be both:

- the login prompt reads the port and swallows servo replies, so every servo looks missing;
- kernel messages printed on it land in the middle of servo replies and corrupt them.

`board/setup-board.sh` gives UART2 to the servos:

| Step | Change | Why |
|---|---|---|
| 1 | `overlay_prefix=rk3568` in `/boot/armbianEnv.txt` | Armbian ships `rk35xx`, but the RK3566's overlays are named `rk3568-*.dtbo`. With the wrong prefix nothing loads and there's no error. |
| 2 | add `uart2-m0` to `overlays=` | Enables UART2 on pins 8/10 as `/dev/ttyS2`. Keeps any overlays already listed. |
| 3 | `console=display` | Kernel messages go to HDMI only, not pins 8/10. |
| 4 | mask `serial-getty@ttyS2` | Stops the login prompt on that UART. Masked, not just disabled, or `getty.target` brings it back. |
| 5 | add you to group `dialout` | Lets `soccat-servo` open `/dev/ttyS2` without sudo. |

**After the reboot, the CP2102 on pins 8/10 no longer gives you a console.** Use SSH or
Tailscale. To get the serial console back for recovery, take the HAT off and undo the change
(see the end of this page).

## Steps

1. **Get the repo onto the robot.**

   [Robot – SSH]

   ```bash
   git clone <this repo's URL> ~/soccat-firmware
   cd ~/soccat-firmware
   ```

2. **Preview the changes.** Changes nothing; prints what it would do.

   [Robot – SSH]

   ```bash
   sudo ./board/setup-board.sh --dry-run
   ```

3. **Apply.** Keeps a backup as `/boot/armbianEnv.txt.soccat.bak`.

   [Robot – SSH]

   ```bash
   sudo ./board/setup-board.sh
   sudo reboot
   ```

4. **Check after the reboot.** SSH back in.

   [Robot – SSH]

   ```bash
   ls -l /dev/ttyS2
   systemctl is-enabled serial-getty@ttyS2
   ```

   - `/dev/ttyS2` exists, group `dialout`.
   - The second command prints `masked`.

5. **Power off, fit the HAT, connect the battery**, then scan:

   [Robot – SSH]

   ```bash
   soccat-servo scan
   ```

If the script warns that `rk3568-uart2-m0.dtbo` is missing, the kernel names its overlays
differently. List them with `ls /boot/dtb/rockchip/overlay | grep -i uart2` and check before
rebooting.

A kernel upgrade can reset the boot files. If the servos stop answering after `apt upgrade`,
run the script again.

## Undo

[Robot – SSH]

```bash
sudo cp /boot/armbianEnv.txt.soccat.bak /boot/armbianEnv.txt
sudo systemctl unmask serial-getty@ttyS2
sudo reboot
```
