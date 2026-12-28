"""Our own force model: motors, battery, thrust, torque, drag and wind ([X2]).

This is the physics the rigid-body engine does not have. A rigid-body engine
(PhysX in Isaac Sim, or ``rigid_body.ReferencePlant`` here) integrates
motion and handles gravity and contact. It knows nothing about air or
motors. Each physics step, :class:`ForceModel` turns the motor commands and
the vehicle's motion into one force and one torque on the body, and the
engine applies them.

All vectors are in the body frame FRD unless a name ends in ``_ned``. The
force and the torque are about the centre of mass. Gravity is not in them.

Per step, in this order:

1. Battery. Open-circuit voltage falls in a straight line with the charge
   used. Terminal voltage is that minus ``current x resistance``, with the
   current of the step before.
2. Motors. A PWM value becomes a command fraction. ``cmd_min`` to ``cmd_max``
   of that fraction is the range where the ESC changes thrust; it maps to
   0-1 on the motor table. The table gives the steady rotor speed at the
   reference voltage; the speed scales with ``voltage / ref_voltage``. The
   rotor speed follows it as a first-order lag, with one time constant for
   speeding up and one for slowing down.
3. Thrust and rotor torque come from the table at the present rotor speed
   (not at the command), so the lag shapes them.
4. Inflow. Air that moves through the rotor along the thrust axis lowers
   thrust: ``thrust x (1 - inflow_gain x v_axial / v_pitch)``, where
   ``v_pitch = prop_pitch x speed / (2 pi)``. The factor is held in
   [0, :data:`INFLOW_FACTOR_MAX`].
5. Rotor drag. Each rotor adds ``-rotor_drag_coef x speed x v_side`` at its
   hub, where ``v_side`` is the air speed across the rotor axis.
6. Body drag. ``-0.5 rho |v| (CdA * v)`` per body axis, applied at the
   centre of pressure ``cp_pos_m``, so drag also turns the vehicle.
7. Torques. Lever arms of the forces above; the rotor reaction torque (the
   table torque plus ``rotor inertia x speed rate``); the gyroscopic torque
   of the spinning rotors; and a linear rotation damping.

Sign rules (checked against ArduCopter on SITL by the closed-loop test): a
rotor that turns counter-clockwise seen from above pushes the body
clockwise seen from above, which is positive yaw (about body z, down).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from skyweave2.drone.fullsim.frames import cross3, skew
from skyweave2.drone.fullsim.model import VehicleModel

GRAVITY_MSS = 9.80665  # ArduPilot's GRAVITY_MSS
INFLOW_FACTOR_MAX = 1.3
"""Upper limit of the inflow thrust factor in a descent. Provisional: the
straight-line model is wrong in a fast descent through the vehicle's own wash."""


@dataclass(frozen=True, kw_only=True)
class Environment:
    air_density: float = 1.225  # kg/m^3, sea level, 15 C
    gravity: float = GRAVITY_MSS


@dataclass
class Wind:
    """Steady wind plus seeded gusts, as the air's velocity in NED (m/s).

    The gust on each axis is a first-order Gauss-Markov process with standard
    deviation ``gust_sigma`` and correlation time ``gust_tau_s``. It depends
    only on the seed and on the sequence of step lengths, so a run with a
    fixed physics rate repeats exactly.
    """

    mean_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    gust_sigma: float = 0.0
    gust_tau_s: float = 2.0
    seed: int = 0
    _gust: np.ndarray = field(init=False, repr=False)
    _rng: np.random.Generator = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._rng = np.random.default_rng([self.seed, 0x57494E44])
        self._gust = np.zeros(3)

    def step(self, dt: float) -> np.ndarray:
        """Advance by ``dt`` and return the air velocity in NED."""
        if self.gust_sigma > 0.0:
            a = math.exp(-dt / self.gust_tau_s)
            noise = self._rng.standard_normal(3)
            self._gust = a * self._gust + self.gust_sigma * math.sqrt(1.0 - a * a) * noise
        return np.asarray(self.mean_ned, dtype=float) + self._gust


@dataclass(frozen=True)
class Wrench:
    """One step's result: the load on the body and the propulsion state."""

    force_b: np.ndarray  # N, body FRD, without gravity
    torque_b: np.ndarray  # N m about the CoM, body FRD
    thrust_n: np.ndarray  # per motor, after inflow
    rotor_speed: np.ndarray  # rad/s per motor
    voltage: float  # battery terminal voltage, V
    current: float  # battery current, A


def _moment(arm: np.ndarray, force: np.ndarray) -> np.ndarray:
    """Sum over the rows of ``arm x force``."""
    rx, ry, rz = arm[:, 0], arm[:, 1], arm[:, 2]
    fx, fy, fz = force[:, 0], force[:, 1], force[:, 2]
    return np.array(
        [(ry * fz - rz * fy).sum(), (rz * fx - rx * fz).sum(), (rx * fy - ry * fx).sum()]
    )


class ForceModel:
    """Motor, battery and aerodynamic state of one vehicle."""

    def __init__(self, model: VehicleModel, env: Environment | None = None) -> None:
        self.model = model
        self.env = env or Environment()
        m = model
        self._arm = m.motor_pos_m - m.com_m  # (n, 3) lever arms
        self._cp_arm = m.cp_pos_m - m.com_m
        # +1 for a rotor that turns counter-clockwise seen from above. Its angular
        # momentum is along the thrust axis; its reaction on the body is against it.
        self._spin = np.where(m.motor_spin_ccw, 1.0, -1.0)
        self._t_cmd = m.motor_table[:, 0]
        self._t_speed = m.motor_table[:, 1]
        self._t_thrust = m.motor_table[:, 2]
        self._t_torque = m.motor_table[:, 3]
        self.reset()

    def reset(self) -> None:
        self.rotor_speed = np.zeros(self.model.n_motors)
        self.used_ah = 0.0
        self.current = 0.0
        self.voltage = self.model.batt_v_full

    def command(self, pwm_us: np.ndarray) -> np.ndarray:
        """PWM (us) to the 0-1 motor-table command of each motor."""
        m = self.model
        raw = (np.asarray(pwm_us, dtype=float) - m.pwm_min_us) / (m.pwm_max_us - m.pwm_min_us)
        return np.clip((raw - m.cmd_min) / (m.cmd_max - m.cmd_min), 0.0, 1.0)

    def step(
        self,
        pwm_us: np.ndarray,
        vel_ned: np.ndarray,
        r_nb: np.ndarray,
        gyro_b: np.ndarray,
        wind_ned: np.ndarray,
        dt: float,
    ) -> Wrench:
        """Advance the motors and the battery by ``dt`` and return the load.

        ``r_nb`` rotates body vectors into NED. ``pwm_us`` holds one value per
        motor, in the autopilot's motor order.
        """
        m = self.model
        # 1. battery
        soc = 1.0 - min(self.used_ah / m.batt_capacity_ah, 1.0)
        v_open = m.batt_v_empty + (m.batt_v_full - m.batt_v_empty) * soc
        voltage = max(v_open - self.current * m.batt_resistance_ohm, 0.5 * m.batt_v_empty)

        # 2. motors
        target = np.interp(self.command(pwm_us), self._t_cmd, self._t_speed)
        target = target * (voltage / m.ref_voltage_v)
        tau = np.where(target > self.rotor_speed, m.motor_tau_up_s, m.motor_tau_down_s)
        new_speed = self.rotor_speed + (target - self.rotor_speed) * (1.0 - np.exp(-dt / tau))
        speed_rate = (new_speed - self.rotor_speed) / dt
        self.rotor_speed = new_speed

        # 3. static thrust and rotor torque at the present speed
        thrust = np.interp(new_speed, self._t_speed, self._t_thrust)
        q_aero = np.interp(new_speed, self._t_speed, self._t_torque)

        # air velocity at each hub, body frame
        v_air_b = r_nb.T @ (np.asarray(vel_ned, dtype=float) - wind_ned)
        v_hub = v_air_b + self._arm @ skew(gyro_b).T  # v + gyro x arm, per hub
        v_axial = np.einsum("ij,ij->i", v_hub, m.motor_axis)

        # 4. inflow
        v_pitch = m.prop_pitch_m * new_speed / (2.0 * math.pi)
        spinning = v_pitch > 1e-6
        ratio = v_axial / np.where(spinning, v_pitch, 1.0)
        factor = np.where(spinning, 1.0 - m.inflow_gain * ratio, 0.0)
        thrust = thrust * np.clip(factor, 0.0, INFLOW_FACTOR_MAX)
        f_thrust = thrust[:, None] * m.motor_axis

        # 5. rotor drag
        v_side = v_hub - v_axial[:, None] * m.motor_axis
        f_rotor = f_thrust - (m.rotor_drag_coef * new_speed)[:, None] * v_side

        # 6. body drag
        f_body = -0.5 * self.env.air_density * np.linalg.norm(v_air_b) * (m.body_cda_m2 * v_air_b)

        # 7. torques
        q_motor = q_aero + m.rotor_inertia_kg_m2 * speed_rate
        momentum = (m.rotor_inertia_kg_m2 * self._spin * new_speed)[:, None] * m.motor_axis
        torque = (
            _moment(self._arm, f_rotor)
            + cross3(self._cp_arm, f_body)
            - ((self._spin * q_motor)[:, None] * m.motor_axis).sum(axis=0)
            - cross3(gyro_b, momentum.sum(axis=0))
            - m.rot_damping_nm_s * gyro_b
        )
        force = f_rotor.sum(axis=0) + f_body

        # battery current for the next step
        power = float(np.sum(q_aero * new_speed)) / m.drive_efficiency
        self.current = power / voltage
        self.used_ah += self.current * dt / 3600.0
        self.voltage = voltage
        return Wrench(force, torque, thrust, new_speed.copy(), voltage, self.current)
