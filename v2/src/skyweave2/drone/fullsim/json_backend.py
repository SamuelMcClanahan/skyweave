"""ArduPilot's SITL JSON interface, the physics side ([X4]).

Read in ``libraries/SITL/SIM_JSON.cpp``, ``SIM_JSON.h`` and
``examples/JSON/readme.md`` at tag Copter-4.7.0 (2026-12-18), and checked
against the pinned 4.7.0 binary by the closed-loop test.

- ArduPilot runs with ``--model JSON``. Each physics frame it sends one UDP
  datagram to ``127.0.0.1:9002 + 10 x instance`` and then blocks until a
  reply arrives. That is the lock step: ArduPilot's clock is the physics
  clock, and neither side can run ahead.
- The datagram is little-endian: ``uint16 magic``, ``uint16 frame_rate``,
  ``uint32 frame_count``, then 16 ``uint16`` PWM values (magic 18458) or 32
  (magic 29569, with ``SERVO_32_ENABLE``).
- ``frame_count`` rises by one per frame. The same count again means
  ArduPilot sent the frame again after 1 s without a reply. A lower count
  means ArduPilot started again.
- The reply goes to the datagram's source address. It is one JSON object
  with a newline before and after it. ``timestamp`` is the physics time in
  seconds; ArduPilot advances its clock by the difference between replies.
- ArduPilot makes its own barometer, GPS and compass readings from the
  position, velocity and attitude in the reply, and adds its own sensor
  errors (``SIM_*`` parameters). The gyro and the accelerometer come from
  the reply's ``imu`` fields, and ArduPilot adds its IMU errors to them.
"""

from __future__ import annotations

import json
import socket
import struct
from collections.abc import Sequence
from dataclasses import dataclass

MAGIC_16 = 18458
MAGIC_32 = 29569
BASE_PORT = 9002  # SITL_cmdline.cpp SIM_OUT_PORT; plus 10 per instance

_HEADER = struct.Struct("<HHI")


class ProtocolError(ValueError):
    """A datagram is not an ArduPilot servo packet."""


@dataclass(frozen=True)
class ServoPacket:
    frame_rate: int  # Hz, the physics rate ArduPilot expects
    frame_count: int
    pwm: tuple[int, ...]  # us, 16 or 32 channels


def backend_port(instance: int) -> int:
    return BASE_PORT + 10 * instance


def decode_servo(data: bytes) -> ServoPacket:
    if len(data) < _HEADER.size:
        raise ProtocolError(f"servo packet too short: {len(data)} bytes")
    magic, frame_rate, frame_count = _HEADER.unpack_from(data)
    channels = {MAGIC_16: 16, MAGIC_32: 32}.get(magic)
    if channels is None:
        raise ProtocolError(f"unknown magic {magic}")
    if len(data) != _HEADER.size + 2 * channels:
        raise ProtocolError(f"magic {magic} needs {_HEADER.size + 2 * channels} bytes")
    pwm = struct.unpack_from(f"<{channels}H", data, _HEADER.size)
    return ServoPacket(frame_rate, frame_count, pwm)


def _vec(v: Sequence[float]) -> list[float]:
    return [float(x) for x in v]


def encode_state(
    *,
    timestamp_s: float,
    gyro_b: Sequence[float],
    accel_b: Sequence[float],
    pos_ned: Sequence[float],
    vel_ned: Sequence[float],
    quat: Sequence[float],
    voltage: float | None = None,
    current: float | None = None,
    wind_ned: Sequence[float] | None = None,
) -> bytes:
    """One reply. ``quat`` is ``(w, x, y, z)``, body in NED."""
    doc: dict[str, object] = {
        "timestamp": float(timestamp_s),
        "imu": {"gyro": _vec(gyro_b), "accel_body": _vec(accel_b)},
        "position": _vec(pos_ned),
        "velocity": _vec(vel_ned),
        "quaternion": _vec(quat),
    }
    if voltage is not None and current is not None:
        doc["battery"] = {"voltage": float(voltage), "current": float(current)}
    if wind_ned is not None:
        doc["velocity_wind"] = _vec(wind_ned)
    return b"\n" + json.dumps(doc, separators=(",", ":")).encode() + b"\n"


class JsonBackendSocket:
    """The physics side's UDP socket: loopback only."""

    def __init__(self, instance: int = 0, *, host: str = "127.0.0.1") -> None:
        self.port = backend_port(instance)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((host, self.port))
        self._peer: tuple[str, int] | None = None

    def recv(self, timeout_s: float) -> ServoPacket | None:
        """The next servo packet, or ``None`` after ``timeout_s`` without one.

        A datagram that is not a servo packet is dropped.
        """
        self._sock.settimeout(timeout_s)
        try:
            data, peer = self._sock.recvfrom(256)
        except TimeoutError:
            return None
        try:
            packet = decode_servo(data)
        except ProtocolError:
            return None
        self._peer = peer
        return packet

    def send(self, reply: bytes) -> None:
        if self._peer is not None:
            self._sock.sendto(reply, self._peer)

    def close(self) -> None:
        self._sock.close()
