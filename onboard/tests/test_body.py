"""The servo and IMU driver, against a fake bus on a virtual serial line. Set MICROSOCCAT=/path/to/MicroSocCat to also
compare every message and every value with that repository's Python driver."""
import math
import os
import struct
import subprocess
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
if sys.platform == "win32":
    pytest.skip("needs a Linux serial line", allow_module_level=True)

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1])]
from fake_bus import HEAD, IDS, IMU_ID, FakeBus, packet, split  # noqa: E402
from soccat_firmware import xl330  # noqa: E402

MICROSOCCAT = os.environ.get("MICROSOCCAT")
ORDER = IDS[5:] + IDS[:5]                                   # joint order is not ID order
SIGN = [1 if i % 3 else -1 for i in range(16)]
ZERO = [round(0.15 * math.sin(i), 5) for i in range(16)]
MOUNT = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]
TICK = 2 * math.pi / 4096


def test_the_fake_bus_speaks_the_documented_protocol():
    assert packet(1, 1).hex() == "fffffd0001030001194e"                               # ROBOTIS' ping example
    assert packet(1, 2, struct.pack("<HH", 132, 4)).hex() == "fffffd00010700028400040" + "01d15"     # and read example


@pytest.fixture
def bus():
    b = FakeBus()
    yield b
    b.close()


class Driver:
    """The C++ driver, one call at a time."""

    def __init__(self, program, port, max_amps=0, max_watts=0):
        self.p = subprocess.Popen([*program("body-tool"), port], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.p.stdin.write(f"400 0 {max_amps} {max_watts} " + " ".join(f"{i} {s} {z}" for i, s, z in zip(ORDER, SIGN, ZERO)) + " "
                           + " ".join(str(v) for row in MOUNT for v in row) + "\n")

    def __call__(self, line: str) -> str:
        self.p.stdin.write(line + "\n")
        self.p.stdin.flush()
        return self.p.stdout.readline().strip()

    def read(self):
        """Joint positions, speeds, gyro, gravity, yaw, alerts."""
        w = self("read").split()
        assert w[:2] == ["read", "ok"], w
        v = np.array(w[3:-1], float)
        return v[:16], v[16:32], v[32:35], v[35:38], v[38], int(w[-1], 16)

    def write(self, targets) -> str:
        return self("write " + " ".join(f"{t:.9g}" for t in targets))

    def close(self):
        self.p.stdin.close()
        assert self.p.wait(10) == 0


@pytest.fixture
def driver(program, bus):
    d = Driver(program, bus.port)
    yield d
    if d.p.poll() is None:
        d.close()


def joints(*ids) -> str:
    """The driver's bit mask for these servo IDs."""
    return f"{sum(1 << ORDER.index(i) for i in ids):x}"


# -- normal work ---------------------------------------------------------------------------------------------
def test_reads_joint_angles_speeds_and_the_imu(bus, driver):
    for k, i in enumerate(ORDER):
        bus.mem[i][128:132], bus.mem[i][132:136] = struct.pack("<i", 10 * k - 70), struct.pack("<i", 1500 + 70 * k)
    turn = math.radians(30)                                 # the sensor turned about its own x axis
    bus.imu = struct.pack("<3h", 100, -200, 300) + struct.pack("<3e", math.sin(turn / 2), 0, 0)
    pos, vel, gyro, gravity, yaw, alerts = driver.read()
    s, z, k = np.array(SIGN), np.array(ZERO), np.arange(16)
    assert np.allclose(pos, s * (1500 + 70 * k - 2048) * TICK - z, atol=1e-6)
    assert np.allclose(vel, s * (10 * k - 70) * 0.229 * 2 * math.pi / 60, atol=1e-6)
    m, unit = np.array(MOUNT), math.radians(0.0175)
    assert np.allclose(gyro, m @ [101 * unit, -200 * unit, 300 * unit], atol=1e-6)
    world = np.array([[1, 0, 0], [0, math.cos(turn), -math.sin(turn)], [0, math.sin(turn), math.cos(turn)]]) @ m.T
    assert np.allclose(gravity, -world[2], atol=2e-3)       # half floats
    assert yaw == pytest.approx(math.atan2(world[1, 0], world[0, 0]), abs=2e-3)
    assert alerts == 0


def test_write_sends_every_target_in_one_message(bus, driver):
    targets = np.linspace(-1, 1, 16)
    targets[3], targets[4] = 9, -9                          # far outside: held at the end of the servo's range
    assert driver.write(targets) == "write ok 0"
    driver.read()                                           # answered, so the write has arrived
    assert len(bus.heard) == 2
    for k, i in enumerate(ORDER):
        want = min(4095, max(0, round(SIGN[k] * (targets[k] + ZERO[k]) / TICK + 2048)))
        assert bus.register(i, 116, 4) == want


def test_a_target_that_is_not_a_number_is_not_sent(bus, driver):
    assert driver.write([0.0] * 7 + [math.nan] + [0.0] * 8).startswith("write failed")
    driver.read()
    assert len(bus.heard) == 1


def test_setup_and_the_6_volt_cap(bus, driver):
    assert driver("setup") == "setup ok"
    for i in IDS:
        assert [bus.register(i, *r) for r in ((9, 1), (11, 1), (63, 1), (80, 2), (82, 2), (84, 2))] == [0, 3, 52, 0, 0, 400]
        assert bus.register(i, 100, 2) == xl330.goal_pwm_for(8.2) == 648
        assert bus.register(i, 64, 1) == 0                  # it does not switch the torque on
    permanent = [p for p in bus.heard if p[7] == 3 and struct.unpack_from("<H", p, 8)[0] < 64]
    assert len(permanent) == 2 * 16
    bus.heard.clear()
    assert driver("setup") == "setup ok"                    # they wear out: written only where they differ
    assert not [p for p in bus.heard if p[7] == 3 and struct.unpack_from("<H", p, 8)[0] < 64]


def test_the_cap_follows_the_battery_like_soccat_servo(bus, driver):
    for tenths in range(50, 90):
        for i in IDS:
            bus.mem[i][144:146] = struct.pack("<H", tenths)
        volts = float(driver("health").split()[3])
        assert volts == pytest.approx(tenths / 10)
        assert driver(f"cap {volts}") == "cap ok 0"
        driver.read()
        assert {bus.register(i, 100, 2) for i in IDS} == {xl330.goal_pwm_for(volts)}


@pytest.mark.parametrize("tenths, amps, pwm", [
    (50, 0.6, 565), (50, 1.47, 885), (50, 1.75, 885),       # 885 * sqrt(0.6 / 1.47); a stalled motor draws 1.47 A at 5 V
    (45, 0.6, 596), (82, 0.6, 442), (82, 1.75, 648)])       # the lower of this and the 6 V cap
def test_the_current_limit(program, bus, tenths, amps, pwm):
    for i in IDS:
        bus.mem[i][144:146] = struct.pack("<H", tenths)
    d = Driver(program, bus.port, amps)
    assert d("setup") == "setup ok"
    assert {bus.register(i, 100, 2) for i in IDS} == {pwm}
    for i in IDS:
        bus.mem[i][100:102] = struct.pack("<H", 885)
    assert d(f"cap {tenths / 10}") == "cap ok 0"
    d.read()
    d.close()
    assert {bus.register(i, 100, 2) for i in IDS} == {pwm}
    assert pwm <= 885 and (pwm / 885) ** 2 * tenths / 10 / (5 / 1.47) <= amps + 0.002


@pytest.mark.parametrize("tenths, watts, pwm", [(84, 8, 550), (74, 8, 624), (66, 8, 699), (50, 8, 885), (84, 11, 632)])
def test_the_power_limit_follows_the_battery(program, bus, tenths, watts, pwm):
    for i in IDS:
        bus.mem[i][144:146] = struct.pack("<H", tenths)
    d = Driver(program, bus.port, max_watts=watts)
    assert d("setup") == "setup ok"
    assert {bus.register(i, 100, 2) for i in IDS} == {pwm}      # 8 W: always about 5.2 V at the motor
    for i in IDS:
        bus.mem[i][100:102] = struct.pack("<H", 885)
    assert d(f"cap {tenths / 10}") == "cap ok 0"
    d.read()
    d.close()
    assert {bus.register(i, 100, 2) for i in IDS} == {pwm}
    assert (pwm / 885 * tenths / 10) ** 2 / (5 / 1.47) <= watts + 0.02


def test_setup_stops_without_a_voltage_or_with_torque_on(bus, driver):
    for i in IDS:
        bus.mem[i][144:146] = b"\0\0"
    assert "supply voltage" in driver("setup")
    for i in IDS:
        bus.mem[i][64], bus.mem[i][63] = 1, 53
    assert f"servo {ORDER[0]} refuses" in driver("setup")


def test_motors_are_let_go_when_the_program_ends(bus, driver):
    assert driver("on") == "torque ok 0"
    assert {bus.register(i, 64, 1) for i in IDS} == {1}
    driver.close()
    assert {bus.register(i, 64, 1) for i in IDS} == {0}


def test_torque_tells_every_servo_and_names_the_silent_ones(bus, driver):
    driver("on")
    bus.silent = {3, 9}
    assert driver("off") == f"torque failed {joints(3, 9)}"
    assert {i for i in IDS if bus.register(i, 64, 1)} == {3, 9}
    bus.silent = set()


# -- a bad line ----------------------------------------------------------------------------------------------
def test_silent_devices_are_named(bus, driver):
    bus.silent = {2, 16}
    assert driver("read").startswith(f"read failed {joints(2, 16)} a servo does not answer")
    assert driver("health") == f"health failed {joints(2, 16)}"
    bus.silent = {IMU_ID}
    assert driver("read") == "read failed 0 the IMU does not answer"
    bus.silent = set()
    driver.read()


@pytest.mark.parametrize("kind", ["flipped bit", "cut short", "lost length", "wrong size"])
def test_one_damaged_answer_costs_only_that_answer(bus, driver, kind):
    def damage(device, answer):
        if device != 5:
            return answer
        if kind == "flipped bit":
            return answer[:12] + bytes([answer[12] ^ 4]) + answer[13:]
        if kind == "cut short":
            return answer[:9]
        if kind == "lost length":
            return answer[:5] + b"\xff\x01" + answer[7:]    # claims 511 bytes
        return packet(device, 0x55, b"\0" * 5)
    bus.damage = damage
    assert driver("read").startswith(f"read failed {joints(5)} ")
    bus.damage = lambda device, answer: answer
    driver.read()


def test_noise_and_echoes_are_skipped(bus, driver):
    want = driver.read()
    bus.echo = True
    bus.damage = lambda device, answer: b"\x00\xff\xff\xfd" + answer + b"\xff"
    got = driver.read()
    assert np.array_equal(got[0], want[0]) and np.array_equal(got[3], want[3])


def test_header_bytes_inside_the_data_survive(bus, driver):
    bus.mem[7][128:136] = struct.pack("<i", -3) + struct.pack("<i", -131073)     # FD FF FF FF, FF FF FD FF
    assert HEAD[:3] in bytes(bus.mem[7][128:136])
    pos, vel, *_ = driver.read()
    k = ORDER.index(7)
    assert vel[k] == pytest.approx(SIGN[k] * -3 * 0.229 * 2 * math.pi / 60)
    assert pos[k] == pytest.approx(SIGN[k] * (-131073 - 2048) * TICK - ZERO[k], rel=1e-6)


def test_an_alert_is_passed_on(bus, driver):
    bus.alert = {4, 12}
    assert f"{driver.read()[5]:x}" == joints(4, 12)


def test_imu_without_orientation_or_frozen(bus, driver):
    good, bus.imu = bus.imu, bytes(12)
    assert "no orientation yet" in driver("read")
    bus.imu = good
    gravity = driver.read()[3]
    bus.imu = bytes(12)                                     # drops out later: the last orientation stands
    assert np.array_equal(driver.read()[3], gravity)
    bus.imu, bus.imu_moves = good, False
    results = [driver("read") for _ in range(27)]
    assert all(r.startswith("read ok") for r in results[:25]) and "same sample" in results[26]


def test_a_line_that_goes_away(program):
    b = FakeBus()
    d = Driver(program, b.port)
    d.read()
    b.close()
    assert "line is gone" in d("read")
    assert d.write([0.0] * 16).startswith("write failed")
    d.close()


@pytest.mark.skipif(os.geteuid() == 0 if hasattr(os, "geteuid") else False, reason="the lock does not hold root back")
def test_a_line_in_use_is_refused(program, bus, driver):
    driver.read()
    p = subprocess.run([*program("body-tool"), bus.port], input="", capture_output=True, text=True)
    assert p.returncode == 1 and "cannot open" in p.stdout


def test_a_missing_line_is_refused(program):
    p = subprocess.run([*program("body-tool"), "/dev/none"], input="", capture_output=True, text=True)
    assert p.returncode == 1 and "cannot open /dev/none" in p.stdout


# -- soccat-bus ------------------------------------------------------------------------------------------------
def test_soccat_bus_only_reads(program, bus):
    def run(*args):
        p = subprocess.run([*program("soccat-bus"), *args], capture_output=True, text=True)
        return p.returncode, p.stdout
    assert run("scan", bus.port)[0] == 0
    text = run("watch", bus.port, "1")[1]
    assert "50 steps, 0 failed reads" in text
    assert "50 steps, 0 failed reads" in run("watch", bus.port, "1", "3")[1]
    bus.silent = {7}
    code, text = run("scan", bus.port)
    assert code == 1 and "16 of 17 answer" in text
    code, text = run("watch", bus.port, "1")
    assert code == 1 and "ID 7 was silent 50 times" in text
    assert run("watch", bus.port, "1", "0")[0] == 2
    assert {p[7] for p in bus.heard} == {0x02, 0x82}


# -- MicroSocCat's Python driver ----------------------------------------------------------------------------------
@pytest.mark.skipif(not MICROSOCCAT, reason="set MICROSOCCAT to a checkout of clear-nus/MicroSocCat")
def test_same_messages_and_values_as_the_python_driver(bus, driver, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(MICROSOCCAT) / "runtime"))
    from soccat_runtime.bus import Body

    start = {i: bytes(m) for i, m in bus.mem.items()}
    bus.imu_moves = False

    def scenes():
        """The same 200 random states of the robot, every time."""
        r = np.random.default_rng(1)
        for _ in range(200):
            q = r.normal(size=4)
            q /= np.linalg.norm(q) * (1 if q[0] >= 0 else -1)
            yield ({i: r.integers([-2000, -9000], [2000, 9000]) for i in IDS}, r.integers(-32768, 32767, 3), q[1:],
                   r.uniform(-4, 4, 16))

    def play(setup, torque, read, write, health):
        for i in IDS:
            bus.mem[i][:] = start[i]
        bus.heard.clear()
        setup()
        torque(True)
        out = []
        for servos, gyro, q, targets in scenes():
            for i, (v, p) in servos.items():
                bus.mem[i][128:136] = struct.pack("<ii", v, p)
            bus.imu = struct.pack("<3h", *gyro) + struct.pack("<3e", *q)
            out.append(read())
            write(np.float32(targets))
        temps = health()
        torque(False)
        return list(bus.heard), np.array(out), temps

    def cpp_read():
        pos, vel, gyro, gravity, yaw, _ = driver.read()
        return [*pos, *vel, *gyro, *gravity, yaw]

    def cpp(call):
        def run(*_):
            assert " ok" in driver(call), call
        return run

    def cpp_health():
        w = driver("health").split()
        return float(w[3]), [int(t) for t in w[4:]]
    heard, values, health = play(cpp("setup"), lambda on: cpp("on" if on else "off")(), cpp_read, driver.write, cpp_health)
    driver.close()

    body = Body(bus.port, "xl330", ORDER, 400, {"directions": dict(zip(ORDER, SIGN)), "zero_offsets": dict(zip(ORDER, ZERO)),
                                                "imu_mount": MOUNT})

    def py_read():
        s = body.read()
        return [*s.pos, *s.vel, *s.gyro, *s.gravity, s.yaw]

    def py_health():
        h = body.slow()
        return h.volts, h.temps
    want_heard, want_values, want_health = play(body.setup, body.torque, py_read, body.write, py_health)
    body.close()

    # The Python driver has no 6 V cap: the C++ one reads the voltage and writes Goal PWM once more per servo, in setup.
    first_torque = next(k for k, p in enumerate(heard) if p[7] == 3 and struct.unpack_from("<H", p, 8)[0] == 64)
    cap = heard[first_torque - 17:first_torque]
    assert cap[0] == want_heard[-17] and all(struct.unpack_from("<H", p, 8)[0] == 100 for p in cap[1:])
    assert heard[:first_torque - 17] + heard[first_torque:] == want_heard
    assert np.abs(values - want_values).max() < 1e-6 * max(1, np.abs(want_values).max())
    assert health == (pytest.approx(want_health[0]), want_health[1])
