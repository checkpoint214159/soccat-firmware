import pytest

from soccat_firmware import xl330
from soccat_firmware.servos import ALL_IDS, JOINTS, parse_ids


@pytest.mark.parametrize(
    "volts, pwm",
    [(8.2, 648), (8.4, 632), (7.4, 718), (6.2, 856), (6.0, 885), (5.0, 885), (0.0, 885)],
)
def test_goal_pwm_holds_motor_near_6v(volts, pwm):
    assert xl330.goal_pwm_for(volts) == pwm


def test_goal_pwm_never_exceeds_limit():
    assert all(xl330.goal_pwm_for(v / 10) <= xl330.PWM_MAX for v in range(0, 120))


def test_shutdown_value_keeps_input_voltage_bit_off():
    assert not xl330.SHUTDOWN_VALUE & (1 << xl330.INPUT_VOLTAGE_BIT)
    assert xl330.decode_bits(xl330.SHUTDOWN_VALUE, xl330.SHUTDOWN_BITS) == [
        "overheating", "electrical shock", "overload"]


def test_decode_hardware_error():
    assert xl330.decode_hardware_error(0) == []
    assert xl330.decode_hardware_error(0b100001) == ["input voltage", "overload"]


def test_position_conversions():
    assert xl330.position_to_degrees(1024) == 90
    assert xl330.degrees_to_position(10) == 114
    assert xl330.to_signed(0xFFFFFFFF, 4) == -1
    assert xl330.to_signed(2048, 4) == 2048


def test_id_map_matches_wiring_diagram():
    assert ALL_IDS == list(range(1, 17))
    assert JOINTS[4].name == "left_knee"
    assert JOINTS[12].name == "head_pitch"
    assert JOINTS[16].name == "right_shoulder_roll"


def test_parse_ids():
    assert parse_ids("all") == list(range(1, 17))
    assert parse_ids("3") == [3]
    assert parse_ids("1-3, 11") == [1, 2, 3, 11]
    for bad in ["", "5-1", "300", "x"]:
        with pytest.raises(ValueError):
            parse_ids(bad)
