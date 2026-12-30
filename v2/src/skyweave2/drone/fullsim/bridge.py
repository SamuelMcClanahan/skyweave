"""The lock-step loop: ArduPilot <-> force model <-> plant ([X4], [X6]).

One physics step::

    servo packet (PWM) --ForceModel--> force, torque --Plant--> motion
        --> JSON reply (time, IMU, position, velocity, attitude, battery, wind)

:class:`Simulator` is that step without a socket: it is also what the
open-loop plant comparison uses. :class:`SimBridge` serves it to ArduPilot.

Time. The physics rate is fixed when the bridge is built (ArduPilot's
``SIM_RATE_HZ`` default is 1200). The simulator's time is ``step count /
rate``; nothing here reads a clock for a scored value. ArduPilot takes its
own clock from the reply's timestamp.

Run :meth:`SimBridge.serve` on the main thread when the plant is Isaac Sim
(its application must own the main thread), and on any thread otherwise.
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Sequence
from contextlib import AbstractContextManager, nullcontext
from dataclasses import dataclass, field

import numpy as np

from skyweave2.drone.fullsim.forces import Environment, ForceModel, Wind, Wrench
from skyweave2.drone.fullsim.frames import cross3, quat_to_rot
from skyweave2.drone.fullsim.json_backend import JsonBackendSocket, ServoPacket, encode_state
from skyweave2.drone.fullsim.model import VehicleModel
from skyweave2.drone.fullsim.picture_service import PictureServer
from skyweave2.drone.fullsim.rigid_body import Plant, PlantState

DEFAULT_PHYSICS_HZ = 1200


@dataclass(frozen=True)
class Sample:
    """Everything known about one physics step (truth; for logs and checks)."""

    t: float  # s, simulator time after the step
    pwm: tuple[int, ...]
    state: PlantState
    wrench: Wrench
    wind_ned: np.ndarray
    accel_imu_b: np.ndarray  # specific force at the IMU


class Simulator:
    """Force model plus plant, stepped at a fixed rate. No I/O."""

    def __init__(
        self,
        model: VehicleModel,
        plant: Plant,
        *,
        env: Environment | None = None,
        wind: Wind | None = None,
        physics_hz: int = DEFAULT_PHYSICS_HZ,
    ) -> None:
        self.model = model
        self.plant = plant
        self.forces = ForceModel(model, env)
        self.wind = wind or Wind()
        self.physics_hz = int(physics_hz)
        self.dt = 1.0 / self.physics_hz
        self._imu_arm = model.imu_pos_m - model.com_m
        self.reset()

    def reset(self) -> None:
        self.steps = 0
        self.forces.reset()
        self.wind.reset()
        self.state = self.plant.reset()

    @property
    def t(self) -> float:
        return self.steps / self.physics_hz

    def step(self, pwm: Sequence[int]) -> Sample:
        n = self.model.n_motors
        s = self.state
        wind = self.wind.step(self.dt)
        wrench = self.forces.step(
            np.asarray(pwm[:n], dtype=float), s.vel_ned, quat_to_rot(s.quat), s.gyro_b, wind,
            self.dt,
        )  # fmt: skip
        self.state = s = self.plant.step(wrench.force_b, wrench.torque_b, self.dt)
        self.steps += 1
        arm = self._imu_arm
        accel_imu = s.accel_b + cross3(s.ang_accel_b, arm) + cross3(s.gyro_b, cross3(s.gyro_b, arm))
        return Sample(self.t, tuple(int(p) for p in pwm[:n]), s, wrench, wind, accel_imu)


def simulate_open_loop(
    sim: Simulator, pwm_at: Callable[[float], Sequence[int]], duration_s: float
) -> list[Sample]:
    """Run ``sim`` from a reset with scripted PWM; the plant A/B check uses this."""
    sim.reset()
    out = []
    for _ in range(int(round(duration_s * sim.physics_hz))):
        out.append(sim.step(pwm_at(sim.t)))
    return out


@dataclass
class BridgeCounters:
    frames: int = 0  # physics steps taken for ArduPilot
    duplicates: int = 0  # the same frame_count again: reply sent again, no step
    skipped: int = 0  # frame_count jumped ahead
    restarts: int = 0  # frame_count went back: ArduPilot started again
    rate_mismatch: int = 0  # frames whose frame_rate was not the bridge's rate


@dataclass
class SimBridge:
    """Serve one :class:`Simulator` to one ArduPilot SITL instance."""

    sim: Simulator
    instance: int = 0
    on_sample: Callable[[Sample], None] | None = None
    counters: BridgeCounters = field(default_factory=BridgeCounters)
    step_gate: AbstractContextManager[object] | None = None
    picture_service: PictureServer | None = None

    def __post_init__(self) -> None:
        self._sock = JsonBackendSocket(self.instance)
        self._last_count: int | None = None
        self._last_reply: bytes | None = None
        self._pending: ServoPacket | None = None

    def _reply(self, sample: Sample) -> bytes:
        s = sample.state
        return encode_state(
            timestamp_s=sample.t,
            gyro_b=s.gyro_b,
            accel_b=sample.accel_imu_b,
            pos_ned=s.pos_ned,
            vel_ned=s.vel_ned,
            quat=s.quat,
            voltage=sample.wrench.voltage,
            current=sample.wrench.current,
            wind_ned=sample.wind_ned,
        )

    def poll(self, timeout_s: float = 0.1) -> Sample | None:
        """Handle at most one servo packet. Returns the step's sample, if one ran."""
        pictures = self.picture_service
        if pictures is not None:
            pictures.poll()
        held = pictures is not None and pictures.held
        if self._pending is not None and not held:
            packet, self._pending = self._pending, None
        else:
            packet = self._sock.recv(timeout_s)
        if packet is None:
            return None
        c = self.counters
        last = self._last_count
        if last is not None and packet.frame_count == last and self._last_reply is not None:
            c.duplicates += 1
            self._sock.send(self._last_reply)
            return None
        if held:
            # SITL waits for this step's reply. Keep the request so it can
            # resume immediately on release even before its next retry.
            if self._pending is None:
                self._pending = packet
            return None
        # Receive outside the gate. A repeat can be answered without moving time.
        with self.step_gate if self.step_gate is not None else nullcontext():
            if last is not None and packet.frame_count < last:
                c.restarts += 1
                self.sim.reset()
            elif last is not None and packet.frame_count > last + 1:
                c.skipped += packet.frame_count - last - 1
            if abs(packet.frame_rate - self.sim.physics_hz) > 2:
                c.rate_mismatch += 1
            sample = self.sim.step(packet.pwm)
            self._last_count = packet.frame_count
            self._last_reply = self._reply(sample)
            self._sock.send(self._last_reply)
            c.frames += 1
        if self.on_sample is not None:
            self.on_sample(sample)
        return sample

    def serve(self, stop: threading.Event) -> None:
        """Serve until ``stop`` is set."""
        # When pictures are enabled, bound the UDP wait before servicing TCP again.
        timeout_s = 0.1 if self.picture_service is None else 0.001
        while not stop.is_set():
            self.poll(timeout_s)

    def close(self) -> None:
        try:
            self._sock.close()
        finally:
            if self.picture_service is not None:
                self.picture_service.close()
