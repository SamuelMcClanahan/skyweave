"""Provisional loopback picture service ([X18]).

Each message starts with two network-order uint32 lengths (JSON header, body).
The UTF-8 header carries a version and a type. Only frame replies carry a body:
tightly packed, row-major RGB8 on the negotiated camera grid.
"""

from __future__ import annotations

import json
import math
import socket
import struct
import time
from collections.abc import Sequence
from contextlib import suppress
from dataclasses import asdict, dataclass
from typing import Any, Protocol

import numpy as np

from skyweave2.drone.camera import CameraModel

PICTURE_BASE_PORT = 18507
LOOPBACK = "127.0.0.1"
VERSION = 1
HOLD_TIMEOUT_S = 10.0  # Provisional: includes transfer and client-side processing.
CLIENT_TIMEOUT_S = 60.0  # The first render can also need to warm up RTX.
_PREFIX = struct.Struct("!II")
_MAX_HEADER = 65536


class PictureError(RuntimeError):
    """The picture exchange could not be completed."""


@dataclass(frozen=True)
class PicturePose:
    """Capture pose in NED metres and FRD-in-NED 3-2-1 Euler angles (radians)."""

    pos_ned: tuple[float, float, float]
    attitude_rpy: tuple[float, float, float]


@dataclass(frozen=True)
class PictureObject:
    name: str
    pos_ned: tuple[float, float, float]
    width_m: float
    height_m: float


class PictureMaker(Protocol):
    def make(
        self, camera: CameraModel, pose: PicturePose, objects: Sequence[PictureObject]
    ) -> np.ndarray: ...


def picture_port(instance: int) -> int:
    return PICTURE_BASE_PORT + 10 * instance


def _encode(message_type: str, body: bytes = b"", **fields: Any) -> bytes:
    header = json.dumps(
        {"version": VERSION, "type": message_type, **fields}, separators=(",", ":"), allow_nan=False
    ).encode("utf-8")
    if len(header) > _MAX_HEADER:
        raise PictureError("picture header too large")
    return _PREFIX.pack(len(header), len(body)) + header + body


def _lengths(prefix: bytes | bytearray, max_body: int) -> tuple[int, int]:
    header_size, body_size = _PREFIX.unpack_from(prefix)
    if not 0 < header_size <= _MAX_HEADER or body_size > max_body:
        raise PictureError("invalid picture message lengths")
    return header_size, body_size


def _decode(data: bytes | bytearray) -> dict[str, Any]:
    try:
        header = json.loads(data.decode("utf-8"))
    except (ValueError, RecursionError) as exc:
        raise PictureError("invalid picture JSON header") from exc
    if not isinstance(header, dict):
        raise PictureError("picture header must be an object")
    version = header.get("version")
    if type(version) is not int or version != VERSION:
        raise PictureError("unsupported picture protocol version")
    return header


def _numbers(data: Any, count: int) -> tuple[float, ...]:
    if (
        not isinstance(data, (list, tuple))
        or len(data) != count
        or any(type(value) not in (int, float) or not math.isfinite(value) for value in data)
    ):
        raise ValueError(f"expected {count} finite numbers")
    return tuple(float(value) for value in data)


def _camera_fields(camera: CameraModel) -> dict[str, Any]:
    return {
        "width": camera.width, "height": camera.height, "f_px": camera.f_px,
        "cx": camera.cx, "cy": camera.cy, "dist": camera.dist,
        # [C3]'s stored matrix maps camera vectors into FRD. The wire maps FRD into camera.
        "r_cam_body": camera.rotation().T.tolist(),
    }  # fmt: skip


def _camera_from_header(header: dict[str, Any]) -> CameraModel:
    width, height = header["width"], header["height"]
    if type(width) is not int or type(height) is not int:
        raise ValueError("camera width and height must be integers")
    f_px, cx, cy = _numbers((header["f_px"], header["cx"], header["cy"]), 3)
    axes = tuple(_numbers(row, 3) for row in header["r_cam_body"])
    return CameraModel(
        width=width, height=height, f_px=f_px, cx=cx, cy=cy,
        dist=_numbers(header["dist"], 5),
        r_body_cam=tuple(zip(*axes, strict=True)),
        mount="picture_service", lens="picture_service",
    )  # fmt: skip


def _frame_from_header(header: dict[str, Any]) -> tuple[int, PicturePose, list[PictureObject]]:
    k, t_cap = header["k"], header["t_cap_ms"]
    if type(k) is not int or k < 0 or type(t_cap) is not int or t_cap < 0:
        raise ValueError("frame index and capture time must be non-negative integers")
    pose = PicturePose(_numbers(header["pos_ned"], 3), _numbers(header["attitude_rpy"], 3))
    items = header["objects"]
    if not isinstance(items, list):
        raise ValueError("expected a list of picture objects")
    objects = []
    names = set()
    for item in items:
        name = item["name"]
        width, height = _numbers((item["width_m"], item["height_m"]), 2)
        if not isinstance(name, str) or not name or name in names or min(width, height) <= 0:
            raise ValueError("picture objects need unique names and positive sizes")
        names.add(name)
        objects.append(PictureObject(name, _numbers(item["pos_ned"], 3), width, height))
    return k, pose, objects


@dataclass
class PictureCounters:
    frames: int = 0
    released: int = 0
    disconnected: int = 0  # disconnects that ended a hold
    timed_out: int = 0  # holds that expired before release
    refused: int = 0


class PictureServer:
    """A single client, polled on the bridge thread. All socket I/O is nonblocking."""

    def __init__(
        self,
        maker: PictureMaker,
        *,
        kind: str,
        scene: str,
        instance: int = 0,
        hold_timeout_s: float = HOLD_TIMEOUT_S,
    ) -> None:
        if not math.isfinite(hold_timeout_s) or hold_timeout_s <= 0:
            raise ValueError("picture hold timeout must be finite and positive")
        self.maker = maker
        self.hello = {"kind": kind, "scene": scene, "unhonoured": [], "status": "Provisional"}
        self.hold_timeout_s = hold_timeout_s
        self.counters = PictureCounters()
        self._client: socket.socket | None = None
        self._camera: CameraModel | None = None
        self._input = bytearray()
        self._output = memoryview(b"")
        self._refusing = False
        self._held_k: int | None = None
        self._deadline = 0.0
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._listener.bind((LOOPBACK, picture_port(instance)))
            self._listener.listen(1)
            self._listener.setblocking(False)
        except BaseException:
            self._listener.close()
            raise

    @property
    def held(self) -> bool:
        return self._held_k is not None

    def _disconnect(self) -> None:
        if self._client is not None:
            self._client.close()
        self._client = self._camera = self._held_k = None
        self._input.clear()
        self._output = memoryview(b"")
        self._refusing = False

    def close(self) -> None:
        self._disconnect()
        self._listener.close()

    def _reply(self, header: dict[str, Any]) -> bytes:
        kind = header.get("type")
        if kind == "hello" and self._camera is None:
            self._camera = _camera_from_header(header)
            return _encode("hello", **self.hello)
        if kind == "frame" and self._camera is not None and not self.held:
            k, pose, objects = _frame_from_header(header)
            camera = self._camera
            self._held_k = k
            image = self.maker.make(camera, pose, objects)
            if (
                not isinstance(image, np.ndarray)
                or image.dtype != np.uint8
                or image.shape != (camera.height, camera.width, 3)
            ):
                raise PictureError("maker returned wrong picture size or dtype")
            self._deadline = time.monotonic() + self.hold_timeout_s
            self.counters.frames += 1
            return _encode("frame", image.tobytes(), k=k)
        k = header.get("k")
        if kind == "release" and self.held and type(k) is int and k == self._held_k:
            self._held_k = None
            self.counters.released += 1
            return _encode("release", k=k)
        raise PictureError(f"unexpected picture message: {kind!r}")

    def _receive(self, client: socket.socket) -> None:
        data = client.recv(_MAX_HEADER + _PREFIX.size)
        if not data:
            self.counters.refused += bool(self._input)
            self.counters.disconnected += self.held
            self._disconnect()
            return
        self._input.extend(data)
        if len(self._input) < _PREFIX.size:
            return
        header_size, _ = _lengths(self._input, 0)
        end = _PREFIX.size + header_size
        if len(self._input) < end:
            return
        if len(self._input) != end:
            raise PictureError("picture requests must wait for their reply")
        header = _decode(self._input[_PREFIX.size : end])
        self._input.clear()
        self._output = memoryview(self._reply(header))

    def poll(self) -> None:
        """Accept, move one request/reply forward, or expire an abandoned hold."""
        if self.held and time.monotonic() >= self._deadline:
            self.counters.timed_out += 1
            self._disconnect()
        client = self._client
        try:
            if client is None:
                self._client, _ = self._listener.accept()
                self._client.setblocking(False)
                self._client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                return
            if not self._output:
                self._receive(client)
            if self._output:
                self._output = self._output[client.send(self._output) :]
                if not self._output and self._refusing:
                    self._disconnect()
        except BlockingIOError:
            return
        except OSError:
            self.counters.disconnected += self.held
            self._disconnect()
        except (RuntimeError, ValueError, KeyError, TypeError, OverflowError) as exc:
            self.counters.refused += 1
            self._held_k = None
            self._refusing = True
            self._output = memoryview(_encode("error", message=str(exc)[:512]))


def _read_exact(sock: socket.socket, size: int) -> bytearray:
    data = bytearray(size)
    remaining = memoryview(data)
    while remaining:
        received = sock.recv_into(remaining)
        if received == 0:
            raise PictureError("picture service closed before completing a message")
        remaining = remaining[received:]
    return data


class PictureClient:
    """One synchronous exchange at a time, owned by the companion loop."""

    def __init__(self, instance: int, camera: CameraModel) -> None:
        self._shape = (camera.height, camera.width, 3)
        self._held_k: int | None = None
        address = (LOOPBACK, picture_port(instance))
        try:
            self._sock = socket.create_connection(address, timeout=CLIENT_TIMEOUT_S)
        except OSError as exc:
            raise PictureError(f"cannot connect to picture service at {address}: {exc}") from exc
        try:
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.hello, _ = self._exchange("hello", **_camera_fields(camera))
            if (
                self.hello.get("kind") not in ("painted", "isaac")
                or not isinstance(self.hello.get("scene"), str)
                or not isinstance(self.hello.get("unhonoured"), list)
            ):
                raise PictureError("invalid picture hello reply")
        except BaseException:
            self.close()
            raise

    def _exchange(
        self, kind: str, *, body_size: int = 0, **fields: Any
    ) -> tuple[dict[str, Any], bytearray]:
        try:
            self._sock.sendall(_encode(kind, **fields))
            header_size, received_size = _lengths(_read_exact(self._sock, _PREFIX.size), body_size)
            header = _decode(_read_exact(self._sock, header_size))
            if header.get("type") == "error":
                raise PictureError(f"picture service refused {kind}: {header.get('message')}")
            if (
                header.get("type") != kind
                or header.get("k") != fields.get("k")
                or received_size != body_size
            ):
                raise PictureError(f"unexpected {kind} reply or wrong picture size")
            return header, _read_exact(self._sock, body_size)
        except OSError as exc:
            self.close()
            raise PictureError(f"picture {kind} I/O: {exc}") from exc
        except (PictureError, ValueError):
            self.close()
            raise

    def frame(
        self, k: int, t_cap_ms: int, pose: PicturePose, objects: Sequence[PictureObject]
    ) -> np.ndarray:
        _, body = self._exchange(
            "frame", body_size=math.prod(self._shape), k=k, t_cap_ms=t_cap_ms,
            **asdict(pose), objects=[asdict(obj) for obj in objects],
        )  # fmt: skip
        self._held_k = k
        return np.frombuffer(body, dtype=np.uint8).reshape(self._shape)

    def release(self) -> None:
        if self._held_k is not None:
            self._exchange("release", k=self._held_k)
            self._held_k = None

    def close(self) -> None:
        self._held_k = None
        with suppress(OSError):
            self._sock.shutdown(socket.SHUT_RDWR)
        self._sock.close()
