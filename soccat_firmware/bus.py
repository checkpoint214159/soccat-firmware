"""Talking to the servo bus.

``DynamixelBus`` wraps the ROBOTIS Dynamixel SDK. The rest of the package only uses the small
``Bus`` interface, so tests can run against a fake bus with no hardware.
"""

from __future__ import annotations

from typing import Optional, Protocol

from . import xl330
from .xl330 import Reg


class BusError(RuntimeError):
    """A servo did not answer, or answered with an error."""


class Bus(Protocol):
    baud: int

    def ping(self, servo_id: int) -> Optional[int]:
        """Model number if the servo answers, else None."""

    def read(self, servo_id: int, reg: Reg) -> int: ...

    def write(self, servo_id: int, reg: Reg, value: int) -> None: ...

    def set_baud(self, baud: int) -> None: ...

    def close(self) -> None: ...


class DynamixelBus:
    """A serial port with Protocol 2.0 servos on it (U2D2 on a desktop, /dev/ttyS2 on the robot)."""

    def __init__(self, port: str, baud: int):
        try:
            import dynamixel_sdk as sdk
        except ImportError as e:  # pragma: no cover - depends on the install
            raise BusError("the Dynamixel SDK is not installed: pip install dynamixel-sdk") from e
        self._sdk = sdk
        self._port = sdk.PortHandler(port)
        self._packet = sdk.PacketHandler(2.0)
        try:
            opened = self._port.openPort()
        except Exception as e:  # pyserial raises SerialException rather than returning False
            opened, reason = False, e
        else:
            reason = None
        if not opened:
            raise BusError(
                f"could not open {port}. Check the port name, that nothing else holds it "
                "(on the robot: the serial console, see docs/board-setup.md), and permissions "
                f"(group dialout). ({reason or 'port refused'})"
            )
        self.baud = 0
        self.set_baud(baud)

    def set_baud(self, baud: int) -> None:
        if baud not in xl330.BAUD_CODES:
            raise BusError(f"{baud} is not a Dynamixel baud rate")
        try:
            ok = self._port.setBaudRate(baud)
        except Exception as e:
            raise BusError(f"the serial port refused {baud} baud: {e}") from e
        if not ok:
            raise BusError(f"the serial port refused {baud} baud")
        self.baud = baud

    def close(self) -> None:
        self._port.closePort()

    def _check(self, what: str, servo_id: int, comm: int, error: int) -> None:
        if comm != self._sdk.COMM_SUCCESS:
            raise BusError(f"{what} on servo {servo_id}: {self._packet.getTxRxResult(comm)}")
        # The Alert bit only says a hardware error is latched (read Hardware Error Status);
        # the instruction itself still worked. Any other bit means it did not.
        if error & ~xl330.ALERT_BIT:
            raise BusError(f"{what} on servo {servo_id}: {self._packet.getRxPacketError(error)}")

    def ping(self, servo_id: int) -> Optional[int]:
        model, comm, error = self._packet.ping(self._port, servo_id)
        if comm != self._sdk.COMM_SUCCESS:
            return None
        return model

    def read(self, servo_id: int, reg: Reg) -> int:
        fn = {
            1: self._packet.read1ByteTxRx,
            2: self._packet.read2ByteTxRx,
            4: self._packet.read4ByteTxRx,
        }[reg.size]
        value, comm, error = fn(self._port, servo_id, reg.addr)
        self._check(f"read {reg.name}", servo_id, comm, error)
        return value

    def write(self, servo_id: int, reg: Reg, value: int) -> None:
        fn = {
            1: self._packet.write1ByteTxRx,
            2: self._packet.write2ByteTxRx,
            4: self._packet.write4ByteTxRx,
        }[reg.size]
        if value < 0:
            value += 1 << (8 * reg.size)
        comm, error = fn(self._port, servo_id, reg.addr, value)
        self._check(f"write {reg.name}={value}", servo_id, comm, error)
