"""Control table and helpers for the ROBOTIS Dynamixel XL330-M288-T (Protocol 2.0).

Addresses are from the ROBOTIS e-Manual for the XL330-M288-T. EEPROM registers can only be
written while torque is off; the servo answers a write with an access error otherwise.
"""

from __future__ import annotations

from typing import NamedTuple


class Reg(NamedTuple):
    name: str
    addr: int
    size: int  # bytes
    eeprom: bool


MODEL_NUMBER = Reg("Model Number", 0, 2, True)
ID = Reg("ID", 7, 1, True)
BAUD_RATE = Reg("Baud Rate", 8, 1, True)
RETURN_DELAY_TIME = Reg("Return Delay Time", 9, 1, True)
OPERATING_MODE = Reg("Operating Mode", 11, 1, True)
MAX_VOLTAGE_LIMIT = Reg("Max Voltage Limit", 32, 2, True)
MIN_VOLTAGE_LIMIT = Reg("Min Voltage Limit", 34, 2, True)
PWM_LIMIT = Reg("PWM Limit", 36, 2, True)
SHUTDOWN = Reg("Shutdown", 63, 1, True)
TORQUE_ENABLE = Reg("Torque Enable", 64, 1, False)
LED = Reg("LED", 65, 1, False)
HARDWARE_ERROR_STATUS = Reg("Hardware Error Status", 70, 1, False)
GOAL_PWM = Reg("Goal PWM", 100, 2, False)
GOAL_POSITION = Reg("Goal Position", 116, 4, False)
PRESENT_POSITION = Reg("Present Position", 132, 4, False)
PRESENT_INPUT_VOLTAGE = Reg("Present Input Voltage", 144, 2, False)
PRESENT_TEMPERATURE = Reg("Present Temperature", 146, 1, False)

# Model numbers as reported by ping.
XL330_M288_T = 1200
XL330_M077_T = 1190
MODEL_NAMES = {XL330_M288_T: "XL330-M288-T", XL330_M077_T: "XL330-M077-T"}

FACTORY_ID = 1
FACTORY_BAUD = 57_600
ROBOT_BAUD = 1_000_000

# Baud Rate register value for each line speed.
BAUD_CODES = {
    9_600: 0,
    57_600: 1,
    115_200: 2,
    1_000_000: 3,
    2_000_000: 4,
    3_000_000: 5,
    4_000_000: 6,
}

PWM_MAX = 885  # factory PWM Limit: 100 % duty
MOTOR_MAX_V = 6.0  # the XL330's rated maximum; what the PWM cap holds the motor to
POSITION_UNITS_PER_REV = 4096
VOLTAGE_UNIT = 0.1  # Present Input Voltage is in 0.1 V steps

# Shutdown bits: which hardware errors switch torque off.
SHUTDOWN_BITS = {
    0: "input voltage",
    2: "overheating",
    3: "motor encoder",
    4: "electrical shock",
    5: "overload",
}
INPUT_VOLTAGE_BIT = 0
# Factory value: overload, electrical shock, overheating. The input-voltage bit stays off,
# so a charged 2-cell pack (above the 7.0 V Max Voltage Limit) does not latch torque off.
SHUTDOWN_VALUE = 52

# Protocol 2.0 status packet error byte: bit 7 is the Alert flag (a hardware error is set),
# the low 7 bits are an error number for the instruction itself.
ALERT_BIT = 0x80


def goal_pwm_for(pack_volts: float, motor_max_v: float = MOTOR_MAX_V, pwm_max: int = PWM_MAX) -> int:
    """Goal PWM that holds the motor to about ``motor_max_v`` on a pack at ``pack_volts``.

    The servos are fed straight from the 2-cell battery (6.6-8.4 V). PWM scales the average
    voltage the motor sees, so 885 x 6.0 / 8.2 V = 648 on a full pack, and full 885 once the
    pack is at or below 6 V. A reading of 0 or less (no servo answered) gives the full value:
    capping blind would be guessing.
    """
    if pack_volts <= 0 or pack_volts <= motor_max_v:
        return pwm_max
    return min(pwm_max, round(pwm_max * motor_max_v / pack_volts))


def decode_bits(value: int, names: dict[int, str]) -> list[str]:
    return [name for bit, name in sorted(names.items()) if value & (1 << bit)]


def decode_hardware_error(value: int) -> list[str]:
    """Hardware Error Status uses the same bit layout as Shutdown."""
    return decode_bits(value, SHUTDOWN_BITS)


def position_to_degrees(units: int) -> float:
    return units * 360.0 / POSITION_UNITS_PER_REV


def degrees_to_position(degrees: float) -> int:
    return round(degrees * POSITION_UNITS_PER_REV / 360.0)


def to_signed(value: int, size: int) -> int:
    """Registers come back unsigned; positions and some others are two's complement."""
    bits = size * 8
    if value >= 1 << (bits - 1):
        value -= 1 << bits
    return value
