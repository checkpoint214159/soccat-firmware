"""soccat-servo: set up and check the robot's XL330 servos.

Runs on a desktop with a U2D2 (``--port COM5`` on Windows, ``/dev/ttyUSB0`` on Linux) or on the
robot itself (``/dev/ttyS2``, the HAT's servo UART). See docs/servo-setup.md.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from typing import Callable, Optional, TextIO

from . import __version__, xl330
from .bus import Bus, BusError, DynamixelBus
from .servos import ALL_IDS, JOINTS, label, parse_ids

DEFAULT_PORT = os.environ.get("SOCCAT_PORT", "/dev/ttyS2")
DEFAULT_BAUD = int(os.environ.get("SOCCAT_BAUD", str(xl330.ROBOT_BAUD)))
POSITION_MIN, POSITION_MAX = 0, xl330.POSITION_UNITS_PER_REV - 1


class Context:
    def __init__(self, bus: Bus, out: TextIO, sleep: Callable[[float], None], confirm: Callable[[str], str]):
        self.bus = bus
        self.out = out
        self.sleep = sleep
        self.confirm = confirm

    def say(self, text: str = "") -> None:
        print(text, file=self.out)


def torque_off(bus: Bus, servo_id: int) -> None:
    """EEPROM registers (ID, baud, limits, shutdown) only accept writes with torque off."""
    bus.write(servo_id, xl330.TORQUE_ENABLE, 0)


def require(bus: Bus, servo_id: int) -> int:
    model = bus.ping(servo_id)
    if model is None:
        raise BusError(
            f"no servo answers at ID {servo_id} at {bus.baud} baud. New servos are ID 1 at "
            f"{xl330.FACTORY_BAUD} baud; try `scan --all-bauds`."
        )
    return model


def model_name(model: Optional[int]) -> str:
    if model is None:
        return "-"
    return xl330.MODEL_NAMES.get(model, f"model {model}")


# ---------------------------------------------------------------- commands


def cmd_ids(ctx: Context, args: argparse.Namespace) -> int:
    ctx.say("ID  joint                  branch")
    for j in JOINTS.values():
        ctx.say(f"{j.id:>2}  {j.name:<22} {j.branch}")
    return 0


def cmd_scan(ctx: Context, args: argparse.Namespace) -> int:
    bauds = [xl330.FACTORY_BAUD, xl330.ROBOT_BAUD] if args.all_bauds else [ctx.bus.baud]
    found = 0
    for baud in bauds:
        ctx.bus.set_baud(baud)
        ctx.say(f"Scanning IDs 0-{args.max_id} at {baud} baud...")
        for servo_id in range(args.max_id + 1):
            model = ctx.bus.ping(servo_id)
            if model is not None:
                found += 1
                ctx.say(f"  {label(servo_id):<34} {model_name(model)}")
    if not found:
        ctx.say(
            "Nothing answered. Check: battery on and reaching the hub (6.6-8.4 V on pin 2), "
            "cable pin order (1 GND, 2 VDD, 3 DATA), the port name, and try --all-bauds."
        )
        return 1
    ctx.say(f"{found} servo(s) found.")
    return 0


def cmd_set_id(ctx: Context, args: argparse.Namespace) -> int:
    old, new = args.old, args.new
    if not 0 <= new <= 252:
        raise BusError("the new ID must be 0-252")
    if old == new:
        ctx.say(f"Servo is already ID {new}.")
        return 0
    require(ctx.bus, old)
    if ctx.bus.ping(new) is not None:
        raise BusError(f"ID {new} is already taken on this bus. Unplug that servo, or pick another ID.")
    torque_off(ctx.bus, old)
    ctx.bus.write(old, xl330.ID, new)
    ctx.sleep(0.05)
    if ctx.bus.ping(new) is None:
        raise BusError(f"wrote ID {new} but nothing answers there; run scan to see where the servo is")
    ctx.say(f"ID {old} -> {label(new)}. Done.")
    return 0


def cmd_set_baud(ctx: Context, args: argparse.Namespace) -> int:
    if args.new_baud not in xl330.BAUD_CODES:
        raise BusError(f"{args.new_baud} is not a Dynamixel baud rate: {sorted(xl330.BAUD_CODES)}")
    require(ctx.bus, args.id)
    torque_off(ctx.bus, args.id)
    ctx.bus.write(args.id, xl330.BAUD_RATE, xl330.BAUD_CODES[args.new_baud])
    ctx.sleep(0.05)
    ctx.bus.set_baud(args.new_baud)
    if ctx.bus.ping(args.id) is None:
        raise BusError(f"servo {args.id} does not answer at {args.new_baud} baud after the change")
    ctx.say(
        f"{label(args.id)} now talks at {args.new_baud} baud. Every servo on one bus must use "
        "the same speed; pass --baud with the new value from now on."
    )
    return 0


def cmd_configure(ctx: Context, args: argparse.Namespace) -> int:
    """Write the battery-power settings (docs/servo-setup.md) to each servo."""
    missing = []
    for servo_id in args.ids:
        if ctx.bus.ping(servo_id) is None:
            missing.append(servo_id)
            ctx.say(f"  {label(servo_id):<34} not answering, skipped")
            continue
        torque_off(ctx.bus, servo_id)
        ctx.bus.write(servo_id, xl330.RETURN_DELAY_TIME, 0)
        ctx.bus.write(servo_id, xl330.SHUTDOWN, xl330.SHUTDOWN_VALUE)
        ctx.bus.write(servo_id, xl330.PWM_LIMIT, xl330.PWM_MAX)
        shutdown = ctx.bus.read(servo_id, xl330.SHUTDOWN)
        if shutdown & (1 << xl330.INPUT_VOLTAGE_BIT):
            raise BusError(f"servo {servo_id}: Shutdown still has the input-voltage bit set ({shutdown})")
        ctx.say(f"  {label(servo_id):<34} return delay 0, shutdown {shutdown}, PWM limit {xl330.PWM_MAX}")
    if missing:
        ctx.say(f"Not configured (not answering): {', '.join(map(str, missing))}")
        return 1
    ctx.say("All configured.")
    return 0


def read_status(bus: Bus, servo_id: int) -> dict:
    return {
        "volts": bus.read(servo_id, xl330.PRESENT_INPUT_VOLTAGE) * xl330.VOLTAGE_UNIT,
        "temp": bus.read(servo_id, xl330.PRESENT_TEMPERATURE),
        "position": xl330.to_signed(bus.read(servo_id, xl330.PRESENT_POSITION), 4),
        "torque": bus.read(servo_id, xl330.TORQUE_ENABLE),
        "errors": xl330.decode_hardware_error(bus.read(servo_id, xl330.HARDWARE_ERROR_STATUS)),
    }


def cmd_status(ctx: Context, args: argparse.Namespace) -> int:
    ctx.say(f"{'servo':<34} {'volts':>6} {'temp':>5} {'angle':>8}  torque  errors")
    bad = 0
    for servo_id in args.ids:
        if ctx.bus.ping(servo_id) is None:
            bad += 1
            ctx.say(f"{label(servo_id):<34} not answering")
            continue
        s = read_status(ctx.bus, servo_id)
        angle = xl330.position_to_degrees(s["position"])
        errors = ", ".join(s["errors"]) or "-"
        if s["errors"] and s["errors"] != ["input voltage"]:
            bad += 1
        ctx.say(
            f"{label(servo_id):<34} {s['volts']:>5.1f}V {s['temp']:>4}C {angle:>7.1f}°  "
            f"{'on ' if s['torque'] else 'off'}     {errors}"
        )
    ctx.say(
        "(An 'input voltage' flag is expected on a charged 2-cell pack: it is above the servo's "
        "7.0 V limit, and Shutdown 52 keeps the servo running.)"
    )
    return 1 if bad else 0


def pack_voltage(bus: Bus, ids: list[int]) -> tuple[float, list[int]]:
    """Average Present Input Voltage over the servos that answer. All share one pack."""
    readings, answered = [], []
    for servo_id in ids:
        try:
            v = bus.read(servo_id, xl330.PRESENT_INPUT_VOLTAGE) * xl330.VOLTAGE_UNIT
        except BusError:
            continue
        if v > 0:
            readings.append(v)
            answered.append(servo_id)
    return (sum(readings) / len(readings) if readings else 0.0), answered


def cmd_pwm_cap(ctx: Context, args: argparse.Namespace) -> int:
    count = 0
    try:
        while True:
            volts, answered = pack_voltage(ctx.bus, args.ids)
            if not answered:
                raise BusError("no servo reported a voltage; is the battery on?")
            pwm = xl330.goal_pwm_for(volts, args.motor_max_v)
            if not args.dry_run:
                for servo_id in answered:
                    ctx.bus.write(servo_id, xl330.GOAL_PWM, pwm)
            pct = 100 * pwm / xl330.PWM_MAX
            verb = "would write" if args.dry_run else "wrote"
            ctx.say(f"pack {volts:.2f} V -> Goal PWM {pwm} ({pct:.0f}%), {verb} to {len(answered)} servo(s)")
            count += 1
            if args.interval <= 0 or (args.count and count >= args.count):
                return 0
            ctx.sleep(args.interval)
    except KeyboardInterrupt:
        ctx.say("stopped")
        return 0


def cmd_wiggle(ctx: Context, args: argparse.Namespace) -> int:
    servo_id = args.id
    require(ctx.bus, servo_id)
    if not args.yes:
        answer = ctx.confirm(
            f"{label(servo_id)} will turn {args.degrees:g}° each way and back. "
            "Nothing attached to its horn? Type yes: "
        )
        if answer.strip().lower() != "yes":
            ctx.say("Cancelled.")
            return 1
    start = xl330.to_signed(ctx.bus.read(servo_id, xl330.PRESENT_POSITION), 4)
    start = min(max(start, POSITION_MIN), POSITION_MAX)
    step = xl330.degrees_to_position(args.degrees)
    targets = [start + step, start - step, start]
    ctx.bus.write(servo_id, xl330.TORQUE_ENABLE, 1)
    try:
        for target in targets:
            target = min(max(target, POSITION_MIN), POSITION_MAX)
            ctx.bus.write(servo_id, xl330.GOAL_POSITION, target)
            ctx.sleep(0.6)
            now = xl330.to_signed(ctx.bus.read(servo_id, xl330.PRESENT_POSITION), 4)
            ctx.say(f"  goal {xl330.position_to_degrees(target):7.1f}°  now {xl330.position_to_degrees(now):7.1f}°")
    finally:
        ctx.bus.write(servo_id, xl330.TORQUE_ENABLE, 0)
    ctx.say("Done; torque off.")
    return 0


# ---------------------------------------------------------------- parser


def ids_arg(text: str) -> list[int]:
    try:
        return parse_ids(text)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e)) from e


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="soccat-servo", description=__doc__.splitlines()[0])
    p.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    p.add_argument("--port", default=DEFAULT_PORT,
                   help=f"serial port: COM5, /dev/ttyUSB0, /dev/ttyS2 (default {DEFAULT_PORT}, or $SOCCAT_PORT)")
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                   help=f"bus speed (default {DEFAULT_BAUD}, or $SOCCAT_BAUD); new servos use {xl330.FACTORY_BAUD}")
    sub = p.add_subparsers(dest="command", required=True)

    sub.add_parser("ids", help="print the robot's servo ID map").set_defaults(fn=cmd_ids, needs_bus=False)

    s = sub.add_parser("scan", help="list every servo that answers")
    s.add_argument("--max-id", type=int, default=20, help="highest ID to try (default 20)")
    s.add_argument("--all-bauds", action="store_true", help=f"try {xl330.FACTORY_BAUD} and {xl330.ROBOT_BAUD}")
    s.set_defaults(fn=cmd_scan)

    s = sub.add_parser("set-id", help="change one servo's ID (only that servo on the bus)")
    s.add_argument("old", type=int)
    s.add_argument("new", type=int)
    s.set_defaults(fn=cmd_set_id)

    s = sub.add_parser("set-baud", help="change one servo's bus speed")
    s.add_argument("id", type=int)
    s.add_argument("new_baud", type=int)
    s.set_defaults(fn=cmd_set_baud)

    s = sub.add_parser("configure", help="write the battery-power settings")
    s.add_argument("ids", type=ids_arg, nargs="?", default=list(ALL_IDS), help='"all" (default), "3", "1-5,11"')
    s.set_defaults(fn=cmd_configure)

    s = sub.add_parser("status", help="voltage, temperature, angle and errors")
    s.add_argument("ids", type=ids_arg, nargs="?", default=list(ALL_IDS))
    s.set_defaults(fn=cmd_status)

    s = sub.add_parser("pwm-cap", help="cap Goal PWM so the motors see about 6 V")
    s.add_argument("ids", type=ids_arg, nargs="?", default=list(ALL_IDS))
    s.add_argument("--interval", type=float, default=0, help="repeat every N seconds (0 = once)")
    s.add_argument("--count", type=int, default=0, help=argparse.SUPPRESS)
    s.add_argument("--motor-max-v", type=float, default=xl330.MOTOR_MAX_V)
    s.add_argument("--dry-run", action="store_true", help="print the value without writing it")
    s.set_defaults(fn=cmd_pwm_cap)

    s = sub.add_parser("wiggle", help="small test move on one servo, then torque off")
    s.add_argument("id", type=int)
    s.add_argument("--degrees", type=float, default=10.0)
    s.add_argument("--yes", action="store_true", help="skip the confirmation")
    s.set_defaults(fn=cmd_wiggle)
    return p


def main(
    argv: Optional[list[str]] = None,
    bus_factory: Optional[Callable[[str, int], Bus]] = None,
    out: TextIO = sys.stdout,
    sleep: Callable[[float], None] = time.sleep,
    confirm: Callable[[str], str] = input,
) -> int:
    args = build_parser().parse_args(argv)
    if not getattr(args, "needs_bus", True):
        return args.fn(Context(None, out, sleep, confirm), args)  # type: ignore[arg-type]
    factory = bus_factory or DynamixelBus
    try:
        bus = factory(args.port, args.baud)
    except BusError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    try:
        return args.fn(Context(bus, out, sleep, confirm), args)
    except BusError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    finally:
        bus.close()


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
