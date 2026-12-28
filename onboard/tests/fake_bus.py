"""16 XL330 servos and the IMU board behind a virtual serial line, answering real protocol 2.0 packets.

Written from ROBOTIS' protocol description, not from the C++ or MicroSocCat's Python driver, so that it can catch
mistakes in either.
"""
import os
import pty
import select
import struct
import threading
import tty

HEAD = b"\xff\xff\xfd\x00"
IMU_ID = 200
IDS = list(range(1, 17))


def crc16(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = (c << 1 ^ 0x8005 if c & 0x8000 else c << 1) & 0xFFFF
    return c


def packet(device: int, instruction: int, params: bytes = b"") -> bytes:
    body = (bytes([instruction]) + params).replace(b"\xff\xff\xfd", b"\xff\xff\xfd\xfd")
    p = HEAD + bytes([device]) + struct.pack("<H", len(body) + 2) + body
    return p + struct.pack("<H", crc16(p))


def split(stream: bytes) -> list[bytes]:
    """The packets in a clean stream."""
    out = []
    while stream:
        size = 7 + struct.unpack_from("<H", stream, 5)[0]
        assert stream.startswith(HEAD) and len(stream) >= size and crc16(stream[:size - 2]) == struct.unpack("<H", stream[size - 2:size])[0]
        out.append(stream[:size])
        stream = stream[size:]
    return out


class FakeBus:
    def __init__(self):
        self.mem = {i: bytearray(256) for i in IDS}
        for m in self.mem.values():                         # as from the factory
            m[0:2], m[9], m[11], m[63] = struct.pack("<H", 1200), 250, 3, 53
            m[100:102] = struct.pack("<H", 885)
            m[132:136], m[144:146], m[146] = struct.pack("<i", 2048), struct.pack("<H", 82), 30
        self.imu = struct.pack("<3h", 0, 0, 0) + struct.pack("<3e", 0, 0, 0.01)
        self.imu_moves = True                               # its lowest gyro bit flickers, as a real one's does
        self.silent, self.alert = set(), set()
        self.damage = lambda device, answer: answer         # change one answer on its way
        self.echo = False                                   # some adapters send back what they send
        self.heard = []                                     # every packet received
        self.master, self._slave = pty.openpty()
        tty.setraw(self.master)
        tty.setraw(self._slave)
        self.port = os.ttyname(self._slave)
        self._stop, self._stopper = os.pipe()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def close(self):
        os.write(self._stopper, b"x")
        self._thread.join()
        for fd in (self.master, self._slave, self._stop, self._stopper):
            os.close(fd)

    def register(self, device: int, address: int, size: int) -> int:
        return int.from_bytes(self.mem[device][address:address + size], "little")

    def _run(self):
        buf = b""
        while True:
            ready = select.select([self.master, self._stop], [], [])[0]
            if self._stop in ready:
                return
            buf += os.read(self.master, 4096)
            while len(buf) >= 7 and len(buf) >= (size := 7 + struct.unpack_from("<H", buf, 5)[0]):
                p, buf = buf[:size], buf[size:]
                split(p)
                self.heard.append(p)
                answer = (p if self.echo else b"") + self._answer(p)
                if answer:
                    os.write(self.master, answer)

    def _status(self, device, data=b"", error=0):
        if device in self.silent:
            return b""
        return self.damage(device, packet(device, 0x55, bytes([error | (0x80 if device in self.alert else 0)]) + data))

    def _read(self, device, address, size):
        if device != IMU_ID:
            return bytes(self.mem[device][address:address + size])
        if self.imu_moves:
            self.imu = bytes([self.imu[0] ^ 1]) + self.imu[1:]
        return self.imu[:size]

    def _answer(self, p: bytes) -> bytes:
        device, instruction = p[4], p[7]
        params = p[8:-2].replace(b"\xff\xff\xfd\xfd", b"\xff\xff\xfd")
        address = struct.unpack_from("<H", params)[0]
        if instruction == 0x82:                             # sync read
            size = struct.unpack_from("<H", params, 2)[0]
            return b"".join(self._status(i, self._read(i, address, size)) for i in params[4:])
        if instruction == 0x83:                             # sync write: nobody answers
            size = struct.unpack_from("<H", params, 2)[0]
            for k in range(4, len(params), size + 1):
                self.mem[params[k]][address:address + size] = params[k + 1:k + 1 + size]
            return b""
        if device not in self.mem:
            return b""
        if instruction == 0x02:
            return self._status(device, self._read(device, address, struct.unpack_from("<H", params, 2)[0]))
        assert instruction == 0x03
        if address < 64 and self.mem[device][64]:           # permanent registers are locked while torque is on
            return self._status(device, error=7)
        if device not in self.silent:
            self.mem[device][address:address + len(params) - 2] = params[2:]
        return self._status(device)
