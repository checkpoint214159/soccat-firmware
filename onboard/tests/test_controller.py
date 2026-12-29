"""The loop's logic, on a made-up robot and clock. Set MICROSOCCAT=/path/to/MicroSocCat to also compare it, step by step,
with the Python runtime it replaces."""
import math
import os
import struct
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("onnx")
pytest.importorskip("onnxruntime")

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "tools"), str(HERE.parents[1])]
import export_policy as ex  # noqa: E402
from fake_pack import fake_pack  # noqa: E402
from soccat_firmware.servos import JOINTS  # noqa: E402

MICROSOCCAT = os.environ.get("MICROSOCCAT")
NAMES = [JOINTS[i].name for i in range(1, 17)]
UPPER = ["neck_yaw", "head_pitch", "left_shoulder_pitch", "left_shoulder_roll", "right_shoulder_pitch", "right_shoulder_roll"]
STEP_IN, STEP_OUT = struct.Struct("<2d38f2f3f6f4B8B"), struct.Struct("<16f2I5B3x160s400s")
UPRIGHT, ON_ITS_SIDE = (0, 0, -1), (0, 1, 0)
DT = 0.02


@pytest.fixture(scope="session")
def policies(tmp_path_factory):
    folder = tmp_path_factory.mktemp("controller")
    ex.export_pack(fake_pack(folder / "pack"), folder / "out")
    return folder / "out"


class Stepper:
    def __init__(self, program, folder):
        self.p = subprocess.Popen([*program("controller-tool"), str(folder)], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.now, self.yaw, self.volts, self.celsius = 100.0, 0.0, 7.4, 30
        self.pos, self.vel = np.zeros(16), np.zeros(16)
        self.gyro, self.gravity = np.zeros(3), UPRIGHT
        self.calibrated, self.linked = True, True
        self.ease = False
        self.read_fails = self.write_fails = self.torque_fails = False
        self.ask = dict(twist=(0, 0, 0), upper={}, sit=False, stairs=False, kick=0, hold_heading=True)
        self.log = []

    def step(self, arm=False, disarm=False):
        if not arm:
            self.now += DT
        a = self.ask
        self.p.stdin.write(STEP_IN.pack(
            self.now, self.yaw, *self.pos, *self.vel, *self.gyro, *self.gravity, self.volts, self.celsius, *a["twist"],
            *(a["upper"].get(n, math.nan) for n in UPPER), a["sit"], a["stairs"], a["kick"], a["hold_heading"], self.linked, arm, disarm,
            self.read_fails, self.write_fails, self.torque_fails, self.calibrated, self.ease))
        self.p.stdin.flush()
        v = STEP_OUT.unpack(self.p.stdout.read(STEP_OUT.size))
        text, events = (b.split(b"\0", 1)[0].decode() for b in v[23:25])
        self.log += events.splitlines()
        self.out = SimpleNamespace(target=np.array(v[:16]), writes=v[16], caps=v[17], mode=("limp", "arming", "on")[v[18]],
                                   driving=("main", "stairs", "kick")[v[19]], fallen=bool(v[20]), sitting=bool(v[21]), torque=bool(v[22]), text=text)
        return self.out

    def go(self, seconds):
        for _ in range(round(seconds / DT)):
            self.step()
        return self.out

    def arm(self) -> str:
        """Why not, or an empty string."""
        out = self.step(arm=True)
        return "" if out.mode == "arming" else out.text

    def on(self):
        self.go(0.1)
        assert self.arm() == ""
        assert self.go(2.1).mode == "on"
        return self


@pytest.fixture
def robot(program, policies):
    s = Stepper(program, policies)
    yield s
    s.p.stdin.close()
    assert s.p.wait(10) == 0


# -- switching on ----------------------------------------------------------------------------------------------
def test_nothing_moves_before_arm(robot):
    robot.ask["twist"] = (0.2, 0, 0)
    out = robot.go(1)
    assert out.mode == "limp" and out.writes == 0 and not out.torque and out.caps == 0


@pytest.mark.parametrize("change, why", [
    (dict(calibrated=False), "not calibrated"), (dict(read_fails=True), "no sensor data"), (dict(volts=6.0), "too low: 6.0 V"),
    (dict(volts=9.5), "too high: 9.5 V"),
    (dict(celsius=75), "too hot"), (dict(pos=np.eye(16)[3] * 2.0), "left_knee"), (dict(write_fails=True), "serial line"),
    (dict(torque_fails=True), "not every servo")])
def test_arm_is_refused(robot, change, why):
    for k, v in change.items():
        setattr(robot, k, v)
    robot.go(0.1)
    assert why in robot.arm()
    out = robot.go(0.1)
    assert out.mode == "limp" and not out.torque


def test_ramp_starts_where_the_robot_is(robot):
    robot.pos = np.full(16, 1.6)                              # a little outside its range of 1.5
    robot.go(0.1)
    assert robot.arm() == ""
    assert np.allclose(robot.out.target, 1.6, atol=1e-6)
    path = np.array([robot.step().target for _ in range(100)])
    assert np.abs(np.diff(path, axis=0)).max() < 0.05 and robot.out.mode in ("arming", "on")
    assert np.abs(path[-1] - [round(0.1 * math.sin(i), 3) for i in range(16)]).max() < 1e-3
    out = robot.go(1)
    assert out.mode == "on" and np.abs(out.target).max() <= 1.5


# -- trouble ---------------------------------------------------------------------------------------------------
def test_a_few_lost_reads_are_ridden_out(robot):
    robot.on()
    robot.read_fails = True
    writes = robot.out.writes
    out = robot.go(0.18)
    assert out.mode == "on" and out.writes == writes + 9
    out = robot.go(0.04)
    assert out.mode == "limp" and not out.torque and "a servo does not answer 12" in out.text
    assert "limp: lost the sensors: a servo does not answer 12" in robot.log
    robot.read_fails = False
    assert robot.go(1).mode == "limp"                          # it does not switch itself on again


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_an_invalid_number_lets_go(robot, bad):
    robot.on()
    robot.vel = np.full(16, bad)
    out = robot.step()
    assert out.mode == "limp" and not out.torque and "invalid number" in out.text and np.isfinite(out.target).all()


def test_a_dead_line_lets_go(robot):
    robot.on()
    robot.write_fails = True
    assert robot.step().mode == "limp"


def test_torque_off_is_tried_until_confirmed(robot):
    robot.on()
    robot.torque_fails = True
    out = robot.step(disarm=True)
    assert out.mode == "limp" and out.torque and any("NOT CONFIRMED" in e for e in robot.log)
    robot.torque_fails = False
    assert not robot.step().torque and robot.log[-1] == "torque off confirmed"


@pytest.mark.parametrize("change, why", [(dict(volts=6.0), "servo supply low (6.0 V)"), (dict(volts=9.5), "servo supply high (9.5 V)"),
                                          (dict(celsius=80), "servo hot (80 deg C)")])
def test_a_bad_supply_or_heat_sits_down_then_lets_go(robot, change, why):
    robot.on()
    robot.ask["twist"] = (0.2, 0, 0)
    for k, v in change.items():
        setattr(robot, k, v)
    out = robot.go(3.5)
    assert out.mode == "on" and not out.sitting               # a short dip is ridden out
    out = robot.go(3)
    assert out.mode == "on" and out.sitting and f"{why}: sitting down" in robot.log
    out = robot.go(3)
    assert out.mode == "limp" and out.text == why


def test_the_cap_is_refreshed_every_second(robot):
    robot.on()
    caps = robot.out.caps
    assert robot.go(5.1).caps in (caps + 4, caps + 5)


def test_standing_still_without_a_link(robot, policies):
    """Without commands it does what it does when asked to stand still, and keeps running the policy."""
    robot.on()
    robot.ask["twist"], robot.ask["upper"] = (0.2, 0, 0), {"neck_yaw": 1.0}
    robot.go(1)
    robot.linked = False
    before = robot.go(0.48)
    assert before.target[NAMES.index("neck_yaw")] == pytest.approx(1.0)
    writes = robot.go(0.06).writes
    assert robot.log[-1] == "no commands arrive: standing still"
    out = robot.go(1)
    assert out.mode == "on" and out.writes == writes + 50 and out.target[NAMES.index("neck_yaw")] != pytest.approx(1.0)


def test_a_command_with_an_infinite_number_is_ignored(robot):
    robot.on()
    robot.ask["twist"] = (math.nan, 0, 0)
    assert robot.go(1).mode == "on" and robot.log[-1] == "no commands arrive: standing still"


# -- falling ----------------------------------------------------------------------------------------------------
def test_fall_and_get_up(robot):
    robot.on()
    robot.ask["sit"] = True
    assert robot.go(1).sitting
    robot.gravity = ON_ITS_SIDE
    out = robot.step()
    assert out.mode == "on" and out.fallen and not out.sitting
    robot.ask["sit"] = False
    robot.gravity = UPRIGHT
    assert robot.go(0.5).fallen
    assert not robot.go(0.2).fallen and robot.log[-1].startswith("up again")


@pytest.mark.parametrize("ease", [False, True])
def test_targets_and_the_end_stops(program, policies, ease):
    """The fake pack's joints go 1.5 rad each way. Absurd joint speeds make its network ask for far more."""
    robot = Stepper(program, policies)
    robot.ease = ease                                         # like the settings file: fixed from the start
    robot.on()
    robot.vel = np.linspace(-300, 300, 16)

    def farthest(at):
        robot.pos = np.full(16, float(at))
        t = np.array([robot.step().target for _ in range(10)])
        assert robot.out.mode == "on"
        return pytest.approx((t.min(), t.max()), abs=1e-5)
    assert farthest(0) == ((-2.9, 2.9) if ease else (-1.5, 1.5))
    assert farthest(1.3) == ((-2.9, 2.1) if ease else (-1.5, 1.5))
    assert farthest(-1.45) == ((-1.65, 2.9) if ease else (-1.5, 1.5))
    assert farthest(1.55) == ((-2.9, 1.5) if ease else (-1.5, 1.5))    # past the stop: only back
    robot.pos, robot.read_fails = np.zeros(16), True          # where the joint is now is not known
    robot.step()
    assert np.abs(robot.step().target).max() <= 1.5 + 1e-6
    robot.p.stdin.close()
    assert robot.p.wait(10) == 0


def test_gives_up_after_30_seconds(robot):
    robot.on()
    robot.gravity = ON_ITS_SIDE
    assert robot.go(29).mode == "on"
    out = robot.go(1.5)
    assert out.mode == "limp" and out.text == "could not get up"


# -- other models ------------------------------------------------------------------------------------------------
def test_stairs_and_kick(robot):
    robot.on()
    robot.ask["stairs"] = True
    assert robot.step().driving == "stairs"
    robot.ask["twist"] = (-0.1, 0, 0)                          # the stairs model does not walk backwards
    assert robot.step().driving == "main"
    robot.ask.update(twist=(0, 0, 0), stairs=False, kick=1)
    robot.step()
    default = [round(0.1 * math.sin(i), 3) for i in range(16)]
    assert robot.out.driving == "kick" and np.allclose(robot.out.target, default, atol=1e-6)
    assert robot.go(1.8).driving == "kick" and not np.allclose(robot.out.target, default, atol=1e-2)
    assert robot.go(0.2).driving == "main"                     # once per request
    assert robot.go(3).driving == "main"
    robot.ask["kick"] = 2
    assert robot.step().driving == "kick"


def test_policy_files_for_different_robots_are_refused(program, policies, tmp_path):
    for f in policies.iterdir():
        (tmp_path / f.name).write_bytes(f.read_bytes())
    pack = fake_pack(tmp_path / "pack")
    meta = (pack / "pack.json").read_text().replace('"control_hz": 50', '"control_hz": 100')
    (pack / "pack.json").write_text(meta)
    (tmp_path / "kick.scpol").write_bytes((ex.export_pack(pack, tmp_path / "other")["kick"]).read_bytes())
    s = Stepper(program, tmp_path)
    with pytest.raises((struct.error, BrokenPipeError)):
        s.step()
    assert s.p.wait(10) == 1


# -- the Python runtime ----------------------------------------------------------------------------------------
@pytest.fixture(scope="session")
def trained(tmp_path_factory):
    if not MICROSOCCAT:
        pytest.skip("set MICROSOCCAT to a checkout of clear-nus/MicroSocCat")
    sys.path.insert(0, str(Path(MICROSOCCAT) / "runtime"))
    import soccat
    folder = tmp_path_factory.mktemp("trained")
    pack = soccat.build_pack(folder / "pack", "t", {r: Path(MICROSOCCAT) / f"policies/soccat-v15/{r}.onnx" for r in ("main", "stairs", "kick")})
    ex.export_pack(pack, folder / "out")
    return pack, folder / "out"


@pytest.mark.parametrize("seed", range(6))
def test_same_targets_as_the_python_runtime(program, trained, seed):
    """Two minutes of random requests, falls, lost reads and headings: the same joint targets, 50 times a second."""
    from soccat_runtime import config, control
    from soccat_runtime.bus import BusError, Health, Sensors
    from soccat_runtime.pack import Pack
    pack, s = Pack(trained[0]), Stepper(program, trained[1])
    rng = np.random.default_rng(seed)

    class FakeBody:
        health, sent = Health(7.4, [30] * 16), None

        def read(self):
            if s.read_fails:
                raise BusError("no answer")
            return Sensors(np.float32(s.pos), np.float32(s.vel), np.float32(s.gyro), np.float32(s.gravity), s.yaw)

        def write(self, t):
            self.sent = np.array(t)

        def slow(self):
            return self.health

        def torque(self, on):
            pass
        setup = slow
    body = FakeBody()
    r = control.Robot(body, pack, *config.limits(config.DEFAULT), clock=lambda: s.now)
    r.log = lambda text: None

    def python_step():
        r.touch()
        r.tick()
        a = r.action
        upper = r.upper if s.now < r.upper_until else {}
        s.ask = dict(twist=r.cmd, upper=dict(upper), sit=r.sit, stairs=r.stairs_mode,
                     kick=1 + a.id % 255 if a and a.kind == "kick" else 0, hold_heading=a is None or a.kind == "command")

    def ask():
        """One random request, as the API would pass it on."""
        k = rng.integers(12)
        speed = rng.uniform([-0.2, -0.15, -1], [0.3, 0.15, 1]) * (rng.random(3) < 0.6)
        try:
            if k < 4:
                r.command(*speed, rng.uniform(1, 6))
            elif k == 4:
                r.turn(rng.uniform(-2, 2), True)
            elif k == 5:
                r.set_sit(not r.sit)                            # told to stand while standing, Python also un-mirrors for 2 s
            elif k == 6:
                (r.wave if rng.integers(2) else r.raise_hand)(("left", "right")[rng.integers(2)])
            elif k == 7:
                r.look(rng.uniform(-1, 1), rng.uniform(-0.4, 0.4), rng.uniform(0.5, 4))
            elif k == 8:
                r.stairs_mode = not r.stairs_mode
            elif k == 9 and not r.sit and s.now - r.posture_t > 2:
                r.kick()
            elif k == 10:
                r.stop()
        except control.Refused:
            pass

    s.pos = pack.default + rng.normal(0, 0.1, 16)
    worst, fell, drove = 0.0, 0, set()
    for n in range(6000):
        s.now += DT
        if n == 5:
            s.now -= DT
            r.arm()
            assert s.arm() == ""
            continue
        s.pos = pack.default + 0.3 * np.sin(n * 0.11 + np.arange(16)) + rng.normal(0, 0.02, 16)
        s.vel, s.gyro = rng.normal(0, 1, 16), rng.normal(0, 0.5, 3)
        s.yaw = (0.4 * math.sin(n / 40) + n / 300 + math.pi) % (2 * math.pi) - math.pi
        down = 2000 < n < 2150 or 4300 < n < 4350
        s.gravity = (0.9, 0.1, 0.42) if down else (0.05 * math.sin(n / 7), 0, -0.99)
        s.read_fails = n % 700 in (100, 101, 102)
        if n > 150 and n % 60 == 0:
            ask()
        python_step()
        s.now -= DT
        out = s.step()
        assert (out.mode, out.fallen) == (r.mode, r.fallen), n
        if r.mode != "limp":
            worst = max(worst, np.abs(out.target - body.sent).max())
            assert worst < 1e-3, f"step {n}: {np.abs(out.target - body.sent).max()} rad apart, {r.action and r.action.kind}"
        fell += out.fallen
        drove.add(out.driving)
    assert fell > 100 and "main" in drove
    s.p.stdin.close()
