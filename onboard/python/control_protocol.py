"""The messages soccat-control exchanges with its client. src/protocol.hpp describes them; this must match it."""
import struct
from collections import namedtuple

import numpy as np

PROTOCOL = 1
HELLO_KIND, STATE_KIND, EVENT_KIND = 1, 2, 3
ARM, DISARM = 1, 2                                          # orders

HELLO = struct.Struct("<4I64s")                             # kind, protocol, calibrated, policies, main model's sha256
STATE = struct.Struct("<2Id48f9f2f4I16s6B6x160s160s")
EVENT = struct.Struct("<I160s")
COMMAND = struct.Struct("<3I3f6f4B")

MODES, ROLES = ("limp", "arming", "on"), ("main", "stairs", "kick")
State = namedtuple("State", "tick yaw pos vel target gyro gravity twist volts work_ms alerts failed_reads late answered celsius "
                            "mode driving has_sensors fallen sitting power_trouble why_limp refusal")


def _text(b: bytes) -> str:
    return b.split(b"\0", 1)[0].decode(errors="replace")


def parse_state(data: bytes) -> State:
    v = STATE.unpack(data)
    f = np.array(v[3:60], np.float32)
    return State(v[1], v[2], f[:16], f[16:32], f[32:48], f[48:51], f[51:54], f[54:57], *v[60:66], list(v[66]), MODES[v[67]], ROLES[v[68]],
                 *map(bool, v[69:73]), _text(v[73]), _text(v[74]))


def parse_event(data: bytes) -> str:
    return _text(EVENT.unpack(data)[1])


def pack_command(twist=(0, 0, 0), upper=(float("nan"),) * 6, sit=False, stairs=False, hold_heading=True, kick=0, order=0, order_id=0) -> bytes:
    """upper: rad for each head and arm joint, NaN to leave it to the policy. kick: 0, or a number
    from 1 to 255 that differs from the last kick's. A new order_id has its order carried out once."""
    return COMMAND.pack(PROTOCOL, order_id, order, *map(float, twist), *map(float, upper), sit, stairs, hold_heading, kick)
