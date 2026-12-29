"""The Python side of soccat-control: MicroSocCat's control page and API, driving the C++ program.

    python soccat_onboard.py config ROBOT_YAML PACK OUT        write the settings soccat-control reads
    python soccat_onboard.py serve ROBOT_YAML PACK SOCKET      the page and API on 127.0.0.1:8765

Needs MicroSocCat's `runtime` folder on PYTHONPATH; not onnxruntime. `serve` may stop, crash or restart at any time:
the robot then stands still and keeps its balance.
"""
from __future__ import annotations

import argparse
import json
import math
import signal
import socket
import struct
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from control_protocol import (ARM, DISARM, EVENT_KIND, HELLO, HELLO_KIND, PROTOCOL, ROLES, STATE_KIND, State, pack_command, parse_event,
                              parse_state)
from soccat_runtime import config
from soccat_runtime.bus import BusError, Health, Sensors
from soccat_runtime.control import IN_PLACE, UPPER, Refused, Robot
from soccat_runtime.pack import PackError

CONVERTER_AMPS = 0.6    # of each motor at stall, behind a converter. A starting value: not measured on a real motor yet
EASE_WATTS = 8.0        # of each motor at stall, with ease_end_stops. From simulation only
ANSWER_S = 15.0     # to switch on or off; a bus full of silent servos takes this long to give up on


class PackInfo:
    """What the API needs to know of a model pack, without loading its networks."""

    def __init__(self, folder: Path):
        self.meta = m = json.loads((Path(folder) / "pack.json").read_text())
        if m.get("format") != 1:
            raise PackError(f"pack format {m.get('format')}, this program reads 1")
        joints = m["robot"]["joints"]
        self.name, self.version, self.hz, self.kp = m["name"], m["version"], int(m["robot"]["control_hz"]), float(m["robot"]["xl330_p_gain"])
        self.joints, self.servo_ids = [j["name"] for j in joints], [int(j["servo"]) for j in joints]
        self.default = np.array([j["default"] for j in joints], np.float32)
        self.policies = {}
        for role, file in m["roles"].items():
            p = m["policies"][file]
            self.policies[role] = SimpleNamespace(sha256=p["sha256"], sit_index=p.get("sit_index"), gets_up=bool(p.get("gets_up_unasked")),
                                                  limits={k: tuple(v) for k, v in p["limits"].items()})

    def info(self) -> dict:
        return {"name": self.name, "version": self.version, "robot_model": self.meta["robot"]["version"], "roles": self.meta["roles"]}


class RemoteRobot(Robot):
    """control.Robot with the loop taken out. It keeps the actions (walk to, wave, ...) and sends what each asks for now;
    soccat-control balances, blends in gestures, and does everything about safety but noticing that the laptop is gone."""

    def __init__(self, path: str, pack: PackInfo, safety: dict, odometry: dict, calibrated: bool = True):
        super().__init__(SimpleNamespace(health=Health(temps=[0] * len(pack.joints))), pack, safety, odometry, calibrated)
        self.path, self.sock, self.why_limp = path, None, "waiting for soccat-control"
        self.order, self.order_id, self.answered = 0, 0, threading.Condition()
        self.state: State | None = None

    # -- requests ------------------------------------------------------------------------------------
    def _order(self, order: int) -> dict:
        with self.answered:
            if self.sock is None:
                raise Refused("soccat-control is not running")
            self.order, self.order_id = order, self.order_id + 1
            mine = self.order_id
            if not self.answered.wait_for(lambda: self.sock is None or (self.state and self.state.answered >= mine), ANSWER_S):
                raise Refused("soccat-control does not answer")
            if self.sock is None:
                raise Refused("soccat-control stopped")
            refusal, mode = self.state.refusal, self.state.mode
        if refusal:
            raise Refused(refusal)
        return {"mode": mode}

    def arm(self) -> dict:
        with self.lock:
            if self.mode != "limp":
                return {"mode": self.mode}
            self.sit, self.fallen, self.action = False, False, None
            self.cmd[:] = 0
            self.upper = {}
        return self._order(ARM)

    def disarm(self, why="asked to") -> dict:
        return self._order(DISARM)

    # -- the link --------------------------------------------------------------------------------------
    def run(self, stop: threading.Event):
        while not stop.is_set():
            if self.sock is None and not self._connect():
                stop.wait(0.5)
                continue
            try:
                data = self.sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                data = b""
            try:
                self._message(data)
            except (BusError, struct.error) as e:
                self._gone(str(e))
        self._gone("shutting down")

    def _connect(self) -> bool:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        s.settimeout(0.5)
        try:
            s.connect(self.path)
            hello = s.recv(4096)
            if len(hello) != HELLO.size:
                raise BusError("soccat-control speaks another version of the protocol")
            kind, protocol, calibrated, policies, sha = HELLO.unpack(hello)
            if (kind, protocol) != (HELLO_KIND, PROTOCOL):
                raise BusError("soccat-control speaks another version of the protocol")
            if sha.decode() != self.main.sha256:
                raise BusError("soccat-control runs another model than this pack's")
            if [r for i, r in enumerate(ROLES) if policies >> i & 1] != [r for r in ROLES if r in self.pack.policies]:
                raise BusError("soccat-control has other policies than this pack")
        except (OSError, BusError) as e:
            s.close()
            why = str(e) if isinstance(e, BusError) else "soccat-control is not running, or has another client"
            if why != self.why_limp:
                self.log(why)
            self.why_limp = why
            return False
        with self.answered:
            self.sock, self.state, self.order, self.order_id, self.calibrated = s, None, 0, 0, bool(calibrated)
        self.log("connected to soccat-control")
        return True

    def _gone(self, why):
        with self.answered:
            if self.sock is None:
                return
            self.sock.close()
            self.sock, self.state = None, None
            self.answered.notify_all()
        with self.lock:
            self.mode, self.why_limp, self.sensors = "limp", why, None
            if self.action:
                self._end("failed", why)
        self.log(f"no link to soccat-control: {why}")

    def _message(self, data: bytes):
        if not data:
            raise BusError("soccat-control stopped")
        kind = struct.unpack_from("<I", data)[0]
        if kind == EVENT_KIND:
            self.log(parse_event(data))
        elif kind == STATE_KIND:
            s = parse_state(data)
            with self.lock:
                self._take(s)
                command = self._next_command(self.clock())
            try:
                self.sock.send(command)
            except socket.timeout:
                pass
            except OSError:
                raise BusError("soccat-control stopped") from None
            with self.answered:
                self.state = s
                self.answered.notify_all()

    def _take(self, s: State):
        now = self.clock()
        if self.state is None:                                  # this program may have been restarted while the robot sat
            self.sit = s.sitting
        if s.has_sensors:
            self.sensors = Sensors(s.pos, s.vel, s.gyro, s.gravity, s.yaw)
        self.mode, self.target, self.total_fails, self.late, self.ticks = s.mode, s.target, s.failed_reads, s.late, s.tick
        if s.mode == "limp":
            self.why_limp = s.why_limp
            if self.action:
                self._end("failed", s.why_limp)
        self.work_ms.append(s.work_ms)
        h = self.body.health
        h.volts, h.temps = s.volts, s.celsius
        h.errors = {i: 128 for k, i in enumerate(self.pack.servo_ids) if s.alerts >> k & 1}
        self.driving = self.pack.policies[s.driving]
        if s.power_trouble:
            self.sit = True
            if self.action:
                self._end("failed", "servo supply too low or too high, or a servo is hot")
        if s.fallen and not self.fallen:
            self.fallen_t, self.sit, a = now, False, self.action
            self.cmd[:] = 0
            if a:
                a.falls += 1
                if not a.dont_stop or a.falls >= 5 or not self.main.gets_up:
                    self._end("failed", "robot fell")
        self.fallen = s.fallen

    # -- one step: the part of Robot._act that decides what to ask for ---------------------------------------
    def _next_command(self, now) -> bytes:
        kick = 0
        if self.mode == "on":
            self._step_action(now)
            a = self.action
            if a and a.kind == "kick" and not self.fallen and now - self.posture_t >= 2.0:
                kick = 1 + a.id % 255
            self._count_steps()
        else:
            self.cmd[:] = 0
        plain = self.action is None or self.action.kind == "command"
        upper = self.upper if now < self.upper_until else {}
        return pack_command(self.cmd, [upper.get(n, math.nan) for n in UPPER], sit=self.sit, stairs=self.stairs_mode, hold_heading=plain,
                            kick=kick, order=self.order, order_id=self.order_id)

    def _step_action(self, now):
        a = self.action
        if a and a.kind not in IN_PLACE and now - self.contact > self.safety["link_timeout_s"]:
            self._end("failed", "lost contact with the laptop")
            self.log("link lost: standing still")
            a = None
        asked = None
        if a and not self.fallen:
            if self.sit and a.kind not in IN_PLACE:             # asked to go somewhere: stand up first
                self.sit, self.posture_t = False, now
            if now - self.posture_t < 2.0 and a.kind not in IN_PLACE:
                a.t0 = now
            elif now - a.t0 > a.timeout:
                self._end(*(("done", "duration elapsed") if a.kind == "command" else ("failed", "timed out")))
            else:
                asked = a.step(now, now - a.t0)
        if asked is None:
            self.cmd[:] = 0
        else:
            self.cmd = np.array([np.clip(v, *self.main.limits[k]) for v, k in zip(asked, ("vx", "vy", "wz"))], np.float32)

    def _count_steps(self):
        if np.hypot(*self.cmd[:2]) >= 0.1:
            yaw, v = self.yaw, self.cmd[:2] * (self.gain["vx"], self.gain["vy"])
            self.xy += np.array([math.cos(yaw) * v[0] - math.sin(yaw) * v[1], math.sin(yaw) * v[0] + math.cos(yaw) * v[1]]) * self.dt


def control_config(cfg: dict, pack: PackInfo) -> str:
    """robot.yaml as soccat-control reads it."""
    if cfg["servo"]["kind"] != "xl330" or cfg["imu"]["protocol"] not in (None, "dxl"):
        raise ValueError("soccat-control only knows XL330 servos and an IMU board in Dynamixel mode")
    safety, supply = config.limits(cfg)[0], cfg["servo"]["bus_volts"]
    # Behind a converter, 10% over its voltage means it has failed or the servos are wired to the battery.
    safety["max_volts"] = 9.0 if supply is None else round(1.1 * float(supply), 2)
    p_gain, amps = cfg["servo"]["p_gain"], cfg["servo"].get("max_current_a")
    if amps is None and supply is not None:
        amps = CONVERTER_AMPS
    ease, watts = bool(cfg["servo"].get("ease_end_stops")), cfg["servo"].get("max_power_w")
    if watts is None and ease:
        watts = EASE_WATTS
    lines = ["# Written by soccat_onboard.py from robot.yaml; change that instead.",
             f"port {cfg['servo']['port']}", f"calibrated {int(cfg['calibrated'])}",
             *([f"p_gain {round(p_gain)}"] if p_gain else []), f"d_gain {int(cfg['servo']['d_gain'])}",
             *([f"max_current_a {float(amps)}"] if amps else []),
             *([f"max_power_w {float(watts)}"] if watts else []), *(["ease_end_stops 1"] if ease else []),
             f"gyro_dps {cfg['imu']['gyro_dps']}", "imu_mount " + " ".join(str(float(v)) for row in cfg["imu_mount"] for v in row),
             *(f"{k} {float(safety[k])}" for k in ("min_volts", "max_volts", "max_temp_c", "link_timeout_s")),
             *(f"servo {i} {cfg['directions'].get(i, 1)} {float(cfg['zero_offsets'].get(i, 0.0))}" for i in pack.servo_ids)]
    return "\n".join(lines) + "\n"


def serve(a):
    from soccat_runtime.api import Api
    from soccat_runtime.api import serve as listen
    pack, cfg = PackInfo(a.pack), config.load(a.robot_yaml)
    robot, stop = RemoteRobot(a.socket, pack, *config.limits(cfg), cfg["calibrated"]), threading.Event()

    def reload(give_up_bus=False):
        raise Refused("not possible yet with soccat-control: restart its service instead")
    server = listen(Api(robot, pack, reload), port=a.port)
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *_: stop.set())
    robot.log(f"ready on 127.0.0.1:{a.port}")
    robot.run(stop)
    server.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name, last in (("config", "out"), ("serve", "socket")):
        p = sub.add_parser(name)
        p.add_argument("robot_yaml", type=Path)
        p.add_argument("pack", type=Path)
        p.add_argument(last)
        if name == "serve":
            p.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    try:
        if a.cmd == "config":
            Path(a.out).write_text(control_config(config.load(a.robot_yaml), PackInfo(a.pack)))
        else:
            serve(a)
    except (PackError, ValueError, OSError) as e:
        sys.exit(f"error: {e}")


if __name__ == "__main__":
    main()
