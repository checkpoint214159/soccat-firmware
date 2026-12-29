"""The whole robot in simulation: MicroSocCat's API, soccat-control, and MicroSocCat's simulated robot on a virtual serial
line. Needs MICROSOCCAT=/path/to/MicroSocCat and soccat_rl's environment."""
import json
import math
import os
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

MICROSOCCAT = os.environ.get("MICROSOCCAT")
if not MICROSOCCAT:
    pytest.skip("set MICROSOCCAT to a checkout of clear-nus/MicroSocCat", allow_module_level=True)

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "tools"), str(HERE.parent / "python"), str(HERE.parents[1]), str(Path(MICROSOCCAT) / "runtime")]
import export_policy as ex  # noqa: E402
import sim_robot  # noqa: E402
import soccat  # noqa: E402
import soccat_onboard  # noqa: E402
from soccat_runtime import config  # noqa: E402

PORT = 8791


@pytest.fixture(scope="session")
def packs(tmp_path_factory):
    folder = tmp_path_factory.mktemp("packs")
    pack = soccat.build_pack(folder / "pack", "t", {r: Path(MICROSOCCAT) / f"policies/soccat-v15/{r}.onnx" for r in ("main", "stairs", "kick")})
    ex.export_pack(pack, folder / "out")
    return pack, folder / "out"


class World:
    def __init__(self, program, packs, folder, **servo):
        self.pack, policies = packs
        self.sim = sim_robot.SimRobot(json.loads((self.pack / "pack.json").read_text()), "xl330")
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.sim.run, args=(self.stop.is_set,), daemon=True)
        self.thread.start()
        self.yaml, self.socket = folder / "robot.yaml", folder / "s"
        cfg = self.sim.calibration()
        cfg["servo"] = {**cfg["servo"], **servo}
        config.save(self.yaml, cfg)
        (folder / "robot.conf").write_text(soccat_onboard.control_config(config.load(self.yaml), soccat_onboard.PackInfo(self.pack)))
        self.control = subprocess.Popen([*program("soccat-control"), str(folder / "robot.conf"), str(policies), str(self.socket)])
        self.api = None
        self.start_api()

    def start_api(self):
        self.api = subprocess.Popen([sys.executable, str(HERE.parent / "python/soccat_onboard.py"), "serve", str(self.yaml), str(self.pack),
                                     str(self.socket), "--port", str(PORT)],
                                    env={**os.environ, "PYTHONPATH": str(Path(MICROSOCCAT) / "runtime")})
        self.until(lambda: self.get().get("ticks"), 15)

    def get(self) -> dict:
        try:
            s = json.load(urllib.request.urlopen(f"http://127.0.0.1:{PORT}/state", timeout=3))
            return {**s, "ticks": s["health"]["ticks"]}
        except OSError:
            return {}

    def post(self, route, **body) -> dict:
        r = urllib.request.Request(f"http://127.0.0.1:{PORT}/{route}", json.dumps(body).encode())
        try:
            return json.load(urllib.request.urlopen(r, timeout=70))
        except urllib.error.HTTPError as e:
            return json.load(e)

    def until(self, ok, seconds, beat=False):
        end = time.monotonic() + seconds
        while not (r := ok()):
            assert time.monotonic() < end, self.get()
            if beat:
                self.post("heartbeat")
            time.sleep(0.1)
        return r

    def run(self, seconds):
        """Time passes, with the laptop there."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.post("heartbeat")
            time.sleep(0.1)

    def on(self):
        """Switched on and standing. With its motors off it had slumped to the floor, so it first gets up."""
        assert self.post("arm")["mode"] == "arming"
        self.until(lambda: self.get()["mode"] == "on", 4, beat=True)
        self.run(1)
        self.until(lambda: not self.get()["robot"]["fallen"] and self.sim.truth()["up"] > 0.95, 30, beat=True)
        self.run(1.5)

    def close(self):
        for p in (self.api, self.control):
            p.terminate()
            p.wait(10)
        self.stop.set()
        self.thread.join()


@pytest.fixture
def world(program, packs, tmp_path):
    w = World(program, packs, tmp_path)
    yield w
    w.close()


def test_walks_turns_sits_and_survives_trouble(world):
    w = world
    assert "arm it first" in w.post("command", vx=0.2, duration=1)["error"]
    w.on()

    start = w.sim.truth()
    w.post("command", vx=0.2, duration=5)
    w.run(5.5)
    now = w.sim.truth()
    assert math.hypot(now["x"] - start["x"], now["y"] - start["y"]) > 0.5 and now["up"] > 0.9

    yaw = now["yaw_deg"]
    w.post("turn", heading_deg=90, relative=True)
    w.until(lambda: w.get()["behaviour"]["status"] != "running", 15, beat=True)
    assert w.get()["behaviour"]["status"] == "done"
    assert abs((w.sim.truth()["yaw_deg"] - yaw + 180) % 360 - 180 - 90) < 20

    high = w.sim.truth()["z"]
    w.post("sit")
    w.run(4)
    assert w.get()["robot"]["posture"] == "sit" and w.sim.truth()["z"] < high - 0.012

    w.api.kill()                                                # the page's program crashes: still sitting, still balanced
    w.api.wait()
    time.sleep(1.5)
    assert w.sim.truth()["up"] > 0.9 and w.sim.servos[1].mem[64] == 1
    w.start_api()
    assert w.get()["mode"] == "on" and w.get()["robot"]["posture"] == "sit"
    w.post("stand_up")
    w.run(4)
    assert w.sim.truth()["z"] > high - 0.006

    w.post("command", vx=0.2, duration=30)                      # the laptop goes away while it walks
    time.sleep(1.5)
    s = w.get()
    assert s["behaviour"]["status"] == "failed" and "contact" in s["behaviour"]["message"] and s["mode"] == "on"

    w.sim.dead = {4}
    w.until(lambda: w.get()["mode"] == "limp", 3)
    assert "servo does not answer 4" in w.get()["limp_because"]
    assert not any(w.sim.servos[i].mem[64] for i in w.sim.ids if i != 4)


def test_gets_up_and_kicks(world):
    w = world
    w.on()
    w.post("kick")
    w.run(3.2)
    assert w.get()["behaviour"]["status"] == "done"
    w.sim.shove = ([0, 14.0, 0], 0.3)
    w.until(lambda: w.get()["robot"]["fallen"], 5, beat=True)
    w.until(lambda: not w.get()["robot"]["fallen"], 30, beat=True)
    assert w.sim.truth()["up"] > 0.9 and w.get()["mode"] == "on"


def test_gets_up_with_eased_targets(program, packs, tmp_path):
    w = World(program, packs, tmp_path, ease_end_stops=True)
    try:
        assert "\nmax_power_w 8.0\nease_end_stops 1\n" in (tmp_path / "robot.conf").read_text()
        w.on()                                                  # from the floor
        cap = {int.from_bytes(w.sim.servos[i].mem[100:102], "little") for i in w.sim.ids}
        assert max(cap) < 700                                   # 6 V alone would allow 718 at 7.4 V
        assert w.sim.truth()["up"] > 0.9
    finally:
        w.close()


def test_the_client_refuses_another_pack(world, packs, tmp_path):
    other = soccat.build_pack(tmp_path / "other", "o", {"main": Path(MICROSOCCAT) / "policies/soccat-v15/walk-quiet.onnx"})
    r = soccat_onboard.RemoteRobot(str(world.socket), soccat_onboard.PackInfo(other), *config.limits(config.DEFAULT))
    world.api.terminate()
    world.api.wait()
    time.sleep(0.2)
    assert not r._connect() and "another model" in r.why_limp


def test_config_refuses_other_hardware(packs):
    pack = soccat_onboard.PackInfo(packs[0])
    cfg = config.load("/nonexistent")
    assert soccat_onboard.control_config(cfg, pack).count("\nservo ") == 16
    assert "min_volts 6.4\nmax_volts 9.0\n" in soccat_onboard.control_config(cfg, pack)
    assert "max_current_a" not in soccat_onboard.control_config(cfg, pack)
    assert "ease_end_stops" not in soccat_onboard.control_config(cfg, pack) and "max_power_w" not in soccat_onboard.control_config(cfg, pack)
    for asked, line in ((None, "\nmax_power_w 8.0\nease_end_stops 1\n"), (5, "\nmax_power_w 5.0\nease_end_stops 1\n")):
        eased = {**cfg, "servo": {**cfg["servo"], "ease_end_stops": True, "max_power_w": asked}}
        assert line in soccat_onboard.control_config(eased, pack)
    cfg["servo"]["bus_volts"] = 5
    for asked, line in ((None, "\nmax_current_a 0.6\n"), (0.8, "\nmax_current_a 0.8\n")):
        cfg["servo"]["max_current_a"] = asked
        assert line in soccat_onboard.control_config(cfg, pack)
    cfg["servo"]["max_current_a"] = 0                       # switched off on purpose
    assert "max_current_a" not in soccat_onboard.control_config(cfg, pack)
    assert "min_volts 4.5\nmax_volts 5.5\n" in soccat_onboard.control_config(cfg, pack)
    cfg["servo"]["kind"] = "hd1910"
    with pytest.raises(ValueError, match="XL330"):
        soccat_onboard.control_config(cfg, pack)
