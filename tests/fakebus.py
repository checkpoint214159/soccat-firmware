"""An in-memory servo bus that behaves like XL330s for the parts the tools use."""

from soccat_firmware import xl330
from soccat_firmware.bus import BusError


class FakeServo:
    def __init__(self, servo_id, baud=xl330.FACTORY_BAUD, volts=7.4):
        self.regs = {
            xl330.ID.addr: servo_id,
            xl330.BAUD_RATE.addr: xl330.BAUD_CODES[baud],
            xl330.RETURN_DELAY_TIME.addr: 250,
            xl330.PWM_LIMIT.addr: xl330.PWM_MAX,
            xl330.SHUTDOWN.addr: xl330.SHUTDOWN_VALUE,
            xl330.TORQUE_ENABLE.addr: 0,
            xl330.HARDWARE_ERROR_STATUS.addr: 0,
            xl330.GOAL_PWM.addr: xl330.PWM_MAX,
            xl330.GOAL_POSITION.addr: 2048,
            xl330.PRESENT_POSITION.addr: 2048,
            xl330.PRESENT_INPUT_VOLTAGE.addr: round(volts * 10),
            xl330.PRESENT_TEMPERATURE.addr: 30,
        }

    @property
    def id(self):
        return self.regs[xl330.ID.addr]

    @property
    def baud(self):
        return {v: k for k, v in xl330.BAUD_CODES.items()}[self.regs[xl330.BAUD_RATE.addr]]


class FakeBus:
    def __init__(self, servos, baud=xl330.FACTORY_BAUD):
        self.servos = list(servos)
        self.baud = baud
        self.writes = []
        self.closed = False

    def _find(self, servo_id):
        hits = [s for s in self.servos if s.id == servo_id and s.baud == self.baud]
        return hits[0] if len(hits) == 1 else None

    def ping(self, servo_id):
        return xl330.XL330_M288_T if self._find(servo_id) else None

    def read(self, servo_id, reg):
        s = self._find(servo_id)
        if not s:
            raise BusError(f"read {reg.name} on servo {servo_id}: timeout")
        return s.regs.get(reg.addr, 0)

    def write(self, servo_id, reg, value):
        s = self._find(servo_id)
        if not s:
            raise BusError(f"write {reg.name} on servo {servo_id}: timeout")
        if reg.eeprom and s.regs[xl330.TORQUE_ENABLE.addr]:
            raise BusError(f"write {reg.name} on servo {servo_id}: access error (torque on)")
        self.writes.append((servo_id, reg.name, value))
        s.regs[reg.addr] = value
        if reg is xl330.GOAL_POSITION:
            s.regs[xl330.PRESENT_POSITION.addr] = value

    def set_baud(self, baud):
        self.baud = baud

    def close(self):
        self.closed = True
