import io

import pytest

from fakebus import FakeBus, FakeServo
from soccat_firmware import xl330
from soccat_firmware.cli import main


def run(bus, *argv, confirm="yes"):
    out = io.StringIO()
    code = main(list(argv), bus_factory=lambda port, baud: bus, out=out,
                sleep=lambda s: None, confirm=lambda prompt: confirm)
    return code, out.getvalue()


def robot(volts=8.2):
    return FakeBus([FakeServo(i, xl330.ROBOT_BAUD, volts) for i in range(1, 17)], xl330.ROBOT_BAUD)


def test_ids_needs_no_bus():
    out = io.StringIO()
    def no_bus(port, baud):
        raise AssertionError("ids must not open the port")
    assert main(["ids"], bus_factory=no_bus, out=out) == 0
    assert "left_knee" in out.getvalue()


def test_scan_finds_new_servo_at_factory_baud():
    bus = FakeBus([FakeServo(1)], baud=xl330.ROBOT_BAUD)
    code, out = run(bus, "scan", "--all-bauds", "--max-id", "5")
    assert code == 0
    assert "XL330-M288-T" in out and "1 servo(s) found" in out


def test_scan_nothing():
    bus = FakeBus([])
    code, out = run(bus, "scan")
    assert code == 1 and "Nothing answered" in out
    assert bus.closed


def test_set_id_turns_torque_off_first():
    servo = FakeServo(1)
    servo.regs[xl330.TORQUE_ENABLE.addr] = 1  # EEPROM write would fail with torque on
    bus = FakeBus([servo])
    code, out = run(bus, "--baud", "57600", "set-id", "1", "4")
    assert code == 0 and servo.id == 4
    assert bus.writes[0] == (1, "Torque Enable", 0)
    assert "left_knee" in out
    assert bus.closed


def test_set_id_refuses_taken_id(capsys):
    bus = FakeBus([FakeServo(1), FakeServo(4)])
    code, _ = run(bus, "--baud", "57600", "set-id", "1", "4")
    assert code == 1
    assert "already taken" in capsys.readouterr().err


def test_set_id_missing_servo(capsys):
    code, _ = run(FakeBus([]), "--baud", "57600", "set-id", "1", "4")
    assert code == 1
    assert "no servo answers at ID 1" in capsys.readouterr().err


def test_set_baud_switches_and_confirms():
    servo = FakeServo(3)
    bus = FakeBus([servo])
    code, _ = run(bus, "--baud", "57600", "set-baud", "3", "1000000")
    assert code == 0 and servo.baud == 1_000_000 and bus.baud == 1_000_000


def test_configure_writes_battery_settings():
    servo = FakeServo(1, xl330.ROBOT_BAUD)
    servo.regs[xl330.SHUTDOWN.addr] = 53  # input-voltage bit on
    bus = FakeBus([servo], xl330.ROBOT_BAUD)
    code, out = run(bus, "configure", "1")
    assert code == 0
    assert servo.regs[xl330.RETURN_DELAY_TIME.addr] == 0
    assert servo.regs[xl330.SHUTDOWN.addr] == 52
    assert servo.regs[xl330.PWM_LIMIT.addr] == 885


def test_configure_reports_missing():
    bus = FakeBus([FakeServo(1, xl330.ROBOT_BAUD)], xl330.ROBOT_BAUD)
    code, out = run(bus, "configure", "1-2")
    assert code == 1 and "not answering" in out


def test_status_tolerates_input_voltage_flag():
    bus = robot()
    for s in bus.servos:
        s.regs[xl330.HARDWARE_ERROR_STATUS.addr] = 1
    code, out = run(bus, "status")
    assert code == 0 and "8.2V" in out and "input voltage" in out


def test_status_flags_overload():
    bus = robot()
    bus.servos[3].regs[xl330.HARDWARE_ERROR_STATUS.addr] = 1 << 5
    code, out = run(bus, "status")
    assert code == 1 and "overload" in out


def test_pwm_cap_writes_value_from_average_voltage():
    bus = robot(volts=8.2)
    bus.servos[0].regs[xl330.PRESENT_INPUT_VOLTAGE.addr] = 0  # a zero reading is ignored
    code, out = run(bus, "pwm-cap")
    assert code == 0 and "Goal PWM 648" in out
    assert all(s.regs[xl330.GOAL_PWM.addr] == 648 for s in bus.servos[1:])


def test_pwm_cap_dry_run_writes_nothing():
    bus = robot(volts=8.2)
    code, out = run(bus, "pwm-cap", "--dry-run")
    assert code == 0 and "would write" in out and bus.writes == []


def test_pwm_cap_loop():
    bus = robot(volts=7.4)
    code, out = run(bus, "pwm-cap", "--interval", "1", "--count", "3")
    assert code == 0 and out.count("Goal PWM 718") == 3


def test_wiggle_moves_and_ends_with_torque_off():
    bus = robot()
    code, out = run(bus, "wiggle", "4")
    assert code == 0
    positions = [v for sid, name, v in bus.writes if name == "Goal Position"]
    assert positions == [2048 + 114, 2048 - 114, 2048]
    assert bus.writes[-1] == (4, "Torque Enable", 0)


def test_wiggle_needs_confirmation():
    bus = robot()
    code, out = run(bus, "wiggle", "4", confirm="no")
    assert code == 1 and bus.writes == []
