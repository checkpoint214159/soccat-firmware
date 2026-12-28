#!/usr/bin/env bash
# Prepare a Radxa ZERO 3W running Armbian for the robot HAT's servo bus.
#
# The HAT (Pollen elec_RPI_Robot_HAT, ASE01187-D1) puts the Dynamixel UART on header pins 8
# and 10. On the RK3566 those pins are UART2, which Armbian uses as its serial console. A
# UART cannot be both: a login prompt reading the port swallows servo replies, and kernel
# messages printed on it corrupt them. This script gives UART2 to the servos:
#
#   1. overlay_prefix=rk3568  Armbian ships rk35xx, but the RK3566's overlays are named
#                             rk3568-*.dtbo; with the wrong prefix nothing loads, silently.
#   2. overlays += uart2-m0   enables UART2 on pins 8/10 as /dev/ttyS2.
#   3. console=display        takes kernel messages off the UART (HDMI only).
#   4. masks serial-getty@ttyS2, the login prompt on that UART.
#   5. adds the invoking user to the dialout group, so the servo tools can open /dev/ttyS2.
#
# After the reboot the USB-serial adapter on pins 8/10 no longer gives a console: use SSH.
# To undo: restore /boot/armbianEnv.txt.soccat.bak and `systemctl unmask serial-getty@ttyS2`.
#
# Approach follows Pollen Robotics' microduck scripts/setup-board.sh (Apache-2.0).
#
# Usage:  sudo ./setup-board.sh [--dry-run]
set -euo pipefail

ENV_TXT="${ENV_TXT:-/boot/armbianEnv.txt}"
OVERLAY_DIR="${OVERLAY_DIR:-/boot/dtb/rockchip/overlay}"
SYSTEMCTL="${SYSTEMCTL:-systemctl}"
MOTOR_TTY="${MOTOR_TTY:-ttyS2}"
OVERLAY=uart2-m0
PREFIX=rk3568
DRY_RUN=0
CHANGED=0

say()  { printf '==> %s\n' "$*"; }
warn() { printf 'warning: %s\n' "$*" >&2; }
die()  { printf 'error: %s\n' "$*" >&2; exit 1; }

for arg in "$@"; do
    case "$arg" in
        --dry-run) DRY_RUN=1 ;;
        -h|--help) sed -n '2,24p' "$0"; exit 0 ;;
        *) die "unknown option: $arg" ;;
    esac
done

# Only demand root when touching the real boot files (tests point ENV_TXT elsewhere).
if [ "$DRY_RUN" = 0 ] && [ "$ENV_TXT" = /boot/armbianEnv.txt ] && [ "$(id -u)" != 0 ]; then
    die "run as root: sudo $0"
fi
[ -f "$ENV_TXT" ] || die "$ENV_TXT not found. Is this an Armbian image?"

# Edit a copy, then install it in one step, so a failure never leaves a half-written file.
work="$(mktemp)"
trap 'rm -f "$work"' EXIT
cp "$ENV_TXT" "$work"

set_key() {  # set_key KEY VALUE: replace the KEY= line, or append it
    if grep -q "^$1=" "$work"; then
        sed -i "s|^$1=.*|$1=$2|" "$work"
    else
        printf '%s=%s\n' "$1" "$2" >> "$work"
    fi
}

# 1. overlay prefix
current_prefix="$(sed -n 's/^overlay_prefix=//p' "$work" | head -n1)"
if [ "$current_prefix" != "$PREFIX" ]; then
    say "overlay_prefix: '${current_prefix:-unset}' -> $PREFIX"
    set_key overlay_prefix "$PREFIX"
fi

# 2. uart2-m0 overlay, keeping any overlays already listed
current_overlays="$(sed -n 's/^overlays=//p' "$work" | head -n1)"
case " $current_overlays " in
    *" $OVERLAY "*) say "overlay $OVERLAY already enabled" ;;
    *)
        say "enabling overlay $OVERLAY"
        set_key overlays "$(echo "$current_overlays $OVERLAY" | xargs)"
        ;;
esac
if [ -d "$OVERLAY_DIR" ] && [ ! -e "$OVERLAY_DIR/$PREFIX-$OVERLAY.dtbo" ]; then
    warn "$OVERLAY_DIR/$PREFIX-$OVERLAY.dtbo is missing; this kernel may name its overlays differently.
  List them with: ls $OVERLAY_DIR | grep -i uart2"
fi

# 3. kernel console off the UART
current_console="$(sed -n 's/^console=//p' "$work" | head -n1)"
if [ "$current_console" != display ]; then
    say "console: '${current_console:-unset}' -> display (kernel messages off pins 8/10)"
    set_key console display
fi

if ! cmp -s "$ENV_TXT" "$work"; then
    CHANGED=1
    if [ "$DRY_RUN" = 1 ]; then
        say "dry run: $ENV_TXT would become:"
        cat "$work"
    else
        [ -e "$ENV_TXT.soccat.bak" ] || cp -p "$ENV_TXT" "$ENV_TXT.soccat.bak"
        cat "$work" > "$ENV_TXT"
        say "updated $ENV_TXT (original kept as $ENV_TXT.soccat.bak)"
    fi
else
    say "$ENV_TXT already set up"
fi

# 4. login prompt off the UART. Masked, not just disabled: getty.target pulls it back otherwise.
unit="serial-getty@${MOTOR_TTY}.service"
if [ "$("$SYSTEMCTL" is-enabled "$unit" 2>/dev/null || true)" = masked ]; then
    say "$unit already masked"
elif [ "$DRY_RUN" = 1 ]; then
    say "dry run: would mask $unit"
else
    say "masking $unit"
    "$SYSTEMCTL" disable --now "$unit" >/dev/null 2>&1 || true
    "$SYSTEMCTL" mask "$unit" >/dev/null
    CHANGED=1
fi

# 5. serial port permission for the user who ran sudo
target_user="${SUDO_USER:-}"
if [ -n "$target_user" ] && [ "$target_user" != root ]; then
    if id -nG "$target_user" 2>/dev/null | tr ' ' '\n' | grep -qx dialout; then
        say "$target_user is already in group dialout"
    elif [ "$DRY_RUN" = 1 ]; then
        say "dry run: would add $target_user to group dialout"
    else
        usermod -aG dialout "$target_user"
        say "added $target_user to group dialout (takes effect at next login)"
        CHANGED=1
    fi
fi

if [ "$CHANGED" = 1 ] && [ "$DRY_RUN" = 0 ]; then
    say "done. Reboot to apply: sudo reboot"
    say "after the reboot, /dev/ttyS2 is the servo bus and the serial console on pins 8/10 is gone; use SSH."
elif [ "$DRY_RUN" = 0 ]; then
    say "nothing to change"
fi
