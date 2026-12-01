"""Bounded STS transactions through the direct USB adapter (not ESP32 UART)."""
import time

import serial
from .motor_speed import MAX_SPEED_RAW, DEFAULT_ACCELERATION, validate_acceleration


class ServoFault(RuntimeError):
    def __init__(self, message, ident=None, error_code=None, inhibit_writes=False, feedback=None):
        super().__init__(message)
        self.ident = ident
        self.error_code = error_code
        self.inhibit_writes = inhibit_writes or error_code is not None
        self.feedback = feedback


class ServoBus:
    def __init__(self, port):
        self.serial = serial.Serial(port=None, baudrate=1000000, timeout=0.005,
                                    write_timeout=0.1)
        self.serial.dtr = False
        self.serial.rts = False
        self.serial.port = port
        self.serial.open()

    def close(self):
        self.serial.close()

    def transact(self, ident, instruction, params=()):
        if not 1 <= ident <= 253 or len(params) > 24:
            raise ValueError("Invalid unicast ID or packet length")
        body = bytes((ident, len(params) + 2, instruction, *params))
        self.serial.reset_input_buffer()
        packet = b"\xff\xff" + body + bytes(((~sum(body)) & 255,))
        if self.serial.write(packet) != len(packet):
            raise ServoFault(f"ID{ident}: incomplete write", ident)
        received = bytearray()
        deadline = time.monotonic() + 0.08
        while time.monotonic() < deadline:
            received.extend(self.serial.read(max(1, min(64, self.serial.in_waiting))))
            if len(received) > 256:
                raise ServoFault(f"ID{ident}: excess bus data", ident)
            for offset in range(max(0, len(received) - 1)):
                if received[offset:offset+2] != b"\xff\xff" or offset+4 > len(received):
                    continue
                length = received[offset+3]
                end = offset + length + 4
                if length < 2 or end > len(received):
                    continue
                reply = received[offset:end]
                if reply[2] != ident or (sum(reply[2:]) & 255) != 255:
                    continue
                if reply[4]:
                    raise ServoFault(f"ID{ident}: servo error 0x{reply[4]:02X}", ident, reply[4])
                return bytes(reply[5:-1])
        raise ServoFault(f"ID{ident}: response timeout/checksum failure", ident)

    def read(self, ident, address, length):
        data = self.transact(ident, 2, (address, length))
        if len(data) != length:
            raise ServoFault(f"ID{ident}: incorrect response size", ident)
        return data

    def write(self, ident, address, data):
        if self.transact(ident, 3, (address, *data)):
            raise ServoFault(f"ID{ident}: incorrect write acknowledgement", ident)

    def feedback(self, ident):
        data = self.read(ident, 56, 8)
        load = int.from_bytes(data[4:6], "little")
        return {"raw": int.from_bytes(data[:2], "little"),
                "load": load & 0x3ff, "voltage": data[6] / 10,
                "temperature": data[7]}

    def position(self, ident, raw, speed=10, *, acceleration=DEFAULT_ACCELERATION):
        if not isinstance(raw, int) or not 0 <= raw <= 4095:
            raise ValueError("Invalid single-turn position")
        if not isinstance(speed, int) or not 1 <= speed <= MAX_SPEED_RAW:
            raise ValueError(f"Speed must be 1–{MAX_SPEED_RAW} counts/s")
        # Default holds retain 10 counts/s. Motion explicitly supplies its cap.
        # A zero servo speed would select unrestricted speed; never send zero.
        self.write(ident, 41, (validate_acceleration(acceleration), raw & 255, raw >> 8, 0, 0, speed & 255, speed >> 8))

    def goal(self, ident, raw):
        """Update only the target; retain initialized low speed/acceleration."""
        if not isinstance(raw, int) or not 0 <= raw <= 4095:
            raise ValueError("Invalid single-turn position")
        self.write(ident, 42, (raw & 255, raw >> 8))
