"""soccat-control as a whole: the real program, on a fake servo bus, with a client on its socket."""
import signal
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

import pytest

pytest.importorskip("numpy")
pytest.importorskip("onnx")
pytest.importorskip("onnxruntime")
if sys.platform == "win32":
    pytest.skip("needs a Linux serial line", allow_module_level=True)

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "tools"), str(HERE.parent / "python"), str(HERE.parents[1])]
import control_protocol as cp  # noqa: E402
import export_policy as ex  # noqa: E402
from fake_bus import IDS, FakeBus  # noqa: E402
from fake_pack import fake_pack  # noqa: E402

CONFIG = """# a comment
port {port}
calibrated 1
d_gain 0
gyro_dps 0.0175
imu_mount 1 0 0 0 1 0 0 0 1
min_volts 6.4
max_volts 9
max_temp_c 70
link_timeout_s 0.5
""" + "".join(f"servo {i} 1 0.0\n" for i in IDS)


@pytest.fixture(scope="session")
def policies(tmp_path_factory):
    folder = tmp_path_factory.mktemp("control")
    ex.export_pack(fake_pack(folder / "pack"), folder / "out")
    return folder / "out"


class Client:
    def __init__(self, path):
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.s.settimeout(3)
        self.s.connect(str(path))
        self.hello = cp.HELLO.unpack(self.s.recv(4096))
        self.events, self.id = [], 0

    def state(self) -> cp.State:
        while True:
            data = self.s.recv(4096)
            assert data, "soccat-control closed the link"
            if data[0] == cp.STATE_KIND:
                return cp.parse_state(data)
            self.events.append(cp.parse_event(data))

    def order(self, order, wait=True, **ask):
        self.id += 1
        self.s.send(cp.pack_command(order=order, order_id=self.id, **ask))
        while wait and (s := self.state()).answered != self.id:
            pass
        return s if wait else None

    def drive(self, seconds, **ask):
        """Send commands as the API does, one per state; -> the last state."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            s = self.state()
            self.s.send(cp.pack_command(**ask))
        return s

    def on(self):
        while not self.state().has_sensors:
            pass
        s = self.order(cp.ARM)
        assert (s.mode, s.refusal) == ("arming", "")
        s = self.drive(2.2)
        assert s.mode == "on"
        return s


def connect(path, p):
    for _ in range(100):
        if path.exists():
            return Client(path)
        time.sleep(0.05)
    raise AssertionError(p.stdout.read() if p.poll() is not None else "no socket")


@pytest.fixture
def robot(program, policies, tmp_path):
    """(bus, the running program, a function that connects a client)"""
    bus = FakeBus()
    for m in bus.mem.values():
        m[64] = 1                                               # as a crash would have left them
        m[144] = 74
    (tmp_path / "robot.conf").write_text(CONFIG.format(port=bus.port))
    p = subprocess.Popen([*program("soccat-control"), str(tmp_path / "robot.conf"), str(policies), str(tmp_path / "s")],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    yield bus, p, lambda: connect(tmp_path / "s", p)
    if p.poll() is None:
        p.kill()
    p.wait()
    bus.close()


def torque(bus):
    return {bus.register(i, 64, 1) for i in IDS}


def test_starts_limp_arms_and_ends_limp(robot, policies, tmp_path):
    bus, p, connect = robot
    c = connect()
    assert c.hello[:4] == (cp.HELLO_KIND, cp.PROTOCOL, 1, 7)
    assert c.hello[4].decode() == (policies / "main.scpol").read_bytes()[20:52].hex()
    s = c.state()
    assert s.mode == "limp" and s.has_sensors and torque(bus) == {0}
    assert (tmp_path / "s").stat().st_mode & 0o777 == 0o600
    s = c.on()
    assert torque(bus) == {1} and {bus.register(i, 100, 2) for i in IDS} == {718}          # 6 V of 7.4
    before = s.tick
    s = c.drive(1.0, twist=(0.1, 0, 0))
    assert s.twist[0] == pytest.approx(0.1) and 45 <= s.tick - before <= 55
    p.send_signal(signal.SIGTERM)
    assert p.wait(5) == 0 and torque(bus) == {0}
    assert "limp: shutting down" in p.stdout.read() and not (tmp_path / "s").exists()


def test_cap_follows_the_battery_while_on(robot):
    bus, _, connect = robot
    c = connect()
    c.on()
    for i in IDS:
        bus.mem[i][144] = 82
    c.drive(1.3)
    assert {bus.register(i, 100, 2) for i in IDS} == {648}


def test_the_motors_are_protected_before_they_are_switched_on(robot):
    bus, _, connect = robot
    c = connect()
    for i in IDS:
        bus.mem[i][144] = 84                                # a full battery
        bus.mem[i][63] = 53                                 # would switch the servo off above 7 V
    bus.heard.clear()
    c.on()
    for i in IDS:
        writes = [(struct.unpack_from("<H", p, 8)[0], int.from_bytes(p[10:-2], "little")) for p in bus.heard if p[4] == i and p[7] == 3]
        switched_on = writes.index((64, 1))
        assert writes.index((63, 52)) < writes.index((100, 632)) < switched_on
        assert [v for a, v in writes if a == 100] == [632]
    for tenths, pwm in ((74, 718), (66, 805)):              # it drains: always about 6 V at the motor
        for i in IDS:
            bus.mem[i][144] = tenths
        c.drive(1.3)
        assert {bus.register(i, 100, 2) for i in IDS} == {pwm}


def test_a_regulated_supply(program, policies, tmp_path):
    bus = FakeBus()
    settings = CONFIG.replace("min_volts 6.4", "min_volts 4.5").replace("max_volts 9", "max_volts 5.5") + "max_current_a 0.6\n"
    (tmp_path / "c").write_text(settings.format(port=bus.port))

    def supply(tenths):
        for i in IDS:
            bus.mem[i][144] = tenths
    supply(74)                                              # wired to the battery by mistake
    p = subprocess.Popen([*program("soccat-control"), str(tmp_path / "c"), str(policies), str(tmp_path / "s")],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        c = connect(tmp_path / "s", p)
        while not c.state().has_sensors:
            pass
        assert "too high: 7.4 V" in c.order(cp.ARM).refusal
        assert torque(bus) == {0}
        supply(50)
        c.on()
        assert {bus.register(i, 100, 2) for i in IDS} == {565}    # from the start,
        for i in IDS:
            bus.mem[i][100:102] = struct.pack("<H", 885)
        c.drive(1.3)
        assert {bus.register(i, 100, 2) for i in IDS} == {565}    # and refreshed every second
    finally:
        p.terminate()
        p.wait(5)
        bus.close()


def test_a_lost_servo_lets_the_others_go(robot):
    bus, _, connect = robot
    c = connect()
    c.on()
    bus.silent = {5}
    start = time.monotonic()
    while c.state().mode != "limp":
        pass
    assert time.monotonic() - start < 1.0
    assert {i for i in IDS if bus.register(i, 64, 1)} <= {5}
    assert "limp: lost the sensors: a servo does not answer 5" in c.events
    assert "sensor" in c.order(cp.ARM).refusal


def test_a_client_that_goes_away_leaves_it_standing(robot):
    bus, _, connect = robot
    c = connect()
    c.on()
    assert c.drive(0.3, twist=(0.2, 0, 0), sit=True).sitting
    c.s.close()
    time.sleep(0.8)
    c = connect()
    s = c.state()
    assert s.mode == "on" and not s.twist.any() and s.sitting and torque(bus) == {1}
    s = c.order(cp.DISARM)
    assert s.mode == "limp" and torque(bus) == {0}


def test_a_client_that_stops_reading_does_not_hold_up_the_loop(robot):
    bus, _, connect = robot
    c = connect()
    c.on()
    before = c.state().tick
    time.sleep(8)                                               # more states than the socket holds
    while c.state().tick < before + 380:                        # skips to the ones that still fitted
        c.s.send(cp.pack_command())
    assert c.state().mode == "on"


def test_one_client_at_a_time_and_odd_messages_are_skipped(robot, tmp_path):
    _, _, connect = robot
    c = connect()
    c.s.send(b"hello?")
    c.s.send(b"\xff" * cp.COMMAND.size)
    c.s.send(b"x" * 5000)
    assert c.order(cp.DISARM).mode == "limp"
    second = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    second.settimeout(0.5)
    second.connect(str(tmp_path / "s"))
    with pytest.raises(socket.timeout):
        second.recv(4096)


def test_a_second_program_does_not_start(robot, program, policies, tmp_path):
    connect = robot[2]
    connect()
    other = FakeBus()
    (tmp_path / "other.conf").write_text(CONFIG.format(port=other.port))
    p = subprocess.run([*program("soccat-control"), str(tmp_path / "other.conf"), str(policies), str(tmp_path / "s")], capture_output=True, text=True)
    other.close()
    assert p.returncode == 1 and "another soccat-control is running" in p.stderr


@pytest.mark.parametrize("old, new, why", [
    ("port", "prot", "unknown setting prot"), ("max_temp_c 70\n", "", "max_temp_c is missing"), ("servo 7 1", "servo 7 2", "1 or -1"),
    ("servo 7 1 0.0\n", "", "no servo 7"), ("d_gain 0", "d_gain x", "line 4"), ("min_volts 6.4", "min_volts 6.4 7", "line 7"),
    ("d_gain 0", "d_gain 0\nmax_current_a 0", "leave it out"), ("d_gain 0", "d_gain 0\nmax_current_a 6", "at most 1.75"),
    ("d_gain 0", "d_gain 0\nmax_power_w 0", "leave it out"), ("d_gain 0", "d_gain 0\nease_end_stops 2", "line 5"),
    ("imu_mount 1", "imu_mount 2", "not a rotation"), ("imu_mount 1", "imu_mount -1", "mirror image")])
def test_wrong_settings_are_refused(program, policies, tmp_path, old, new, why):
    (tmp_path / "c").write_text(CONFIG.format(port="/dev/none").replace(old, new, 1))
    p = subprocess.run([*program("soccat-control"), str(tmp_path / "c"), str(policies), str(tmp_path / "s")], capture_output=True, text=True)
    assert p.returncode == 1 and why in p.stderr
