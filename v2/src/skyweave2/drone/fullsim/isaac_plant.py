"""PhysX in Isaac Sim as the plant ([X7]).

NOT RUN. This file was written on a machine with no NVIDIA GPU. It has never
been executed. The first step on a GPU machine is ``python -m
skyweave2.drone.fullsim plant-check --plant isaac`` (README.md, "GPU day"):
it compares this plant with the reference plant and shows a wrong frame, unit
or time step at once.

Run it with Isaac Sim's own Python (3.12). It imports only ``model``,
``forces``, ``frames``, ``rigid_body`` and ``bridge`` from this package, and
those need only numpy and PyYAML.

What it rests on (finding SIM-F36: the source of Isaac Sim at tag v6.3.0 and
the 6.3 documentation, read on 2026-12-21; nothing was run):

- The stage is written with plain USD (``pxr``): physics scene, gravity,
  ground, the rigid body, its mass, inertia and collision box. PhysX
  settings are written by attribute name.
- Runtime calls use the Core Experimental API, the supported one in 6.x
  (``isaacsim.core.api`` and its ``World`` are deprecated since 6.0).
- Read in the 6.3 source: ``RigidPrim.get_world_poses()`` gives positions and
  quaternions ``wxyz`` in the world frame; ``get_velocities()`` gives linear
  and angular velocity, the angular one in rad/s; results are Warp arrays
  with ``.numpy()``; ``apply_forces_and_torques_at_pos(forces, torques, *,
  positions, indices, local_frame)`` takes world-frame vectors with
  ``local_frame=False``; ``SimulationManager.step(steps=1)`` calls the
  engine once with the scene's own time step and no wall clock.
- From the PhysX schema, not from a run: an applied force is cleared after
  one step (``physxRigidBody:retainAccelerations`` is false by default), so
  it is applied again before each step. ``maxAngularVelocity`` is in degrees
  per second, and the default angular damping is 0.05, not 0.
- Still NOT confirmed, so the A/B check must confirm them (each is marked
  ``UNVERIFIED`` below): that the velocities are in the world frame, that
  ``app.update()`` after ``play`` does no harm to the start state, and that
  the scene's ``timeStepsPerSecond`` is what the step uses.

World and body frames: Isaac world is ENU (x east, y north, z up), Isaac body
is FLU. The plant interface is NED / FRD; ``frames`` converts. The body's
origin is its centre of mass, so "force at the origin" is "force at the
centre of mass".
"""

from __future__ import annotations

from typing import Any

import numpy as np

from skyweave2.drone.fullsim.forces import GRAVITY_MSS
from skyweave2.drone.fullsim.frames import (
    enu_to_ned,
    flu_to_frd,
    frd_to_flu,
    inertia_frd_to_flu,
    quat_enu_flu_to_ned_frd,
    quat_from_euler,
    quat_ned_frd_to_enu_flu,
    quat_to_rot,
    rot_to_quat,
)
from skyweave2.drone.fullsim.model import VehicleModel
from skyweave2.drone.fullsim.rigid_body import PlantState

VEHICLE_PATH = "/World/vehicle"
CAMERA_PATH = "/World/vehicle/camera"  # made by isaac_world.IsaacCamera
ZERO_DELAY_KIT = "isaacsim.exp.base.zero_delay.kit"
# The collision box that stands in for the airframe until the CAD mesh is in.
BODY_BOX_M = (0.21, 0.21, 0.06)  # x, y, z extent; Provisional
GROUND_GAP_M = 0.002  # start this far above the ground, then settle


def start_app(*, headless: bool = True, zero_delay: bool = True) -> Any:
    """Start Isaac Sim. Call this before any other function here.

    ``zero_delay`` starts the experience that makes the renderer wait for each frame
    (``hydraEngine.waitIdle``), so a picture shows the state of the step it was asked
    at. Isaac Sim's own frame-delay test starts it this way. If the file is not
    there, the default experience is used and the report of a run says so.
    """
    import os

    from isaacsim import SimulationApp

    config = {"headless": headless}
    kit = os.path.join(os.environ.get("EXP_PATH", ""), ZERO_DELAY_KIT)
    if zero_delay and os.path.isfile(kit):
        return SimulationApp(config, experience=kit)
    return SimulationApp(config)


def rigid_prim(path: str) -> Any:
    """The runtime handle of one rigid body (Core Experimental API). Valid for one run
    of the timeline: take a new one after each stop and play."""
    from isaacsim.core.experimental.prims import RigidPrim

    return RigidPrim(path)


class IsaacPlant:
    """One rigid body in PhysX, driven by one force and one torque per step."""

    def __init__(
        self,
        app: Any,
        model: VehicleModel,
        *,
        physics_hz: int,
        gravity: float = GRAVITY_MSS,
        yaw0_rad: float = 0.0,
    ) -> None:
        self.app = app
        self.model = model
        self.physics_hz = int(physics_hz)
        self.gravity = gravity
        self.yaw0 = yaw0_rad
        self._rest_z = BODY_BOX_M[2] / 2.0 + GROUND_GAP_M
        self._build_stage()
        self._body: Any = None
        self._prev_vel = np.zeros(3)
        self._prev_gyro = np.zeros(3)

    # -- stage (plain USD) ------------------------------------------------------

    def _build_stage(self) -> None:
        import omni.usd
        from pxr import Gf, Sdf, UsdGeom, UsdPhysics

        omni.usd.get_context().new_stage()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.Xform.Define(stage, "/World")

        scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
        scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        scene.CreateGravityMagnitudeAttr().Set(float(self.gravity))
        for name, kind, value in (
            ("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt, self.physics_hz),
            # The same run must repeat; one small body needs no GPU solver.
            ("physxScene:enableEnhancedDeterminism", Sdf.ValueTypeNames.Bool, True),
            ("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool, False),
        ):
            scene.GetPrim().CreateAttribute(name, kind).Set(value)

        ground = UsdGeom.Cube.Define(stage, "/World/ground")
        ground.CreateSizeAttr(1.0)
        g = UsdGeom.Xformable(ground.GetPrim())
        g.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.5))
        g.AddScaleOp().Set(Gf.Vec3f(2000.0, 2000.0, 1.0))
        UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

        body = UsdGeom.Xform.Define(stage, VEHICLE_PATH)
        prim = body.GetPrim()
        self._translate = body.AddTranslateOp()
        self._orient = body.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
        UsdPhysics.RigidBodyAPI.Apply(prim)
        mass = UsdPhysics.MassAPI.Apply(prim)
        mass.CreateMassAttr(float(self.model.mass_kg))
        mass.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.0))
        # USD takes the principal moments and the rotation of the principal axes.
        moments, axes = np.linalg.eigh(inertia_frd_to_flu(self.model.inertia_kg_m2))
        if np.linalg.det(axes) < 0.0:
            axes[:, 2] = -axes[:, 2]
        qw, qx, qy, qz = (float(c) for c in rot_to_quat(axes))
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*(float(v) for v in moments)))
        mass.CreatePrincipalAxesAttr(Gf.Quatf(qw, qx, qy, qz))
        # PhysX adds its own damping and limits by default; the force model owns those.
        for name, kind, value in (
            ("physxRigidBody:linearDamping", Sdf.ValueTypeNames.Float, 0.0),
            ("physxRigidBody:angularDamping", Sdf.ValueTypeNames.Float, 0.0),
            ("physxRigidBody:maxAngularVelocity", Sdf.ValueTypeNames.Float, 1.0e6),  # deg/s
            ("physxRigidBody:maxLinearVelocity", Sdf.ValueTypeNames.Float, 1.0e5),
            ("physxRigidBody:sleepThreshold", Sdf.ValueTypeNames.Float, 0.0),
            ("physxRigidBody:stabilizationThreshold", Sdf.ValueTypeNames.Float, 0.0),
        ):
            prim.CreateAttribute(name, kind).Set(value)

        box = UsdGeom.Cube.Define(stage, VEHICLE_PATH + "/collision")
        box.CreateSizeAttr(1.0)
        UsdGeom.Xformable(box.GetPrim()).AddScaleOp().Set(Gf.Vec3f(*BODY_BOX_M))
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())

        self._set_start_pose()

    def _set_start_pose(self) -> None:
        from pxr import Gf

        w, x, y, z = (
            float(c) for c in quat_ned_frd_to_enu_flu(quat_from_euler(0.0, 0.0, self.yaw0))
        )
        self._translate.Set(Gf.Vec3d(0.0, 0.0, self._rest_z))
        self._orient.Set(Gf.Quatd(w, x, y, z))

    def origin_enu(self) -> np.ndarray:
        """The vehicle's start point in the Isaac world: the origin of every NED position.
        Before the first reset it is the point where the stage puts the vehicle."""
        return np.asarray(getattr(self, "_origin_enu", (0.0, 0.0, self._rest_z)), dtype=float)

    # -- runtime (Core Experimental API) -----------------------------------------

    def reset(self) -> PlantState:
        import omni.timeline
        from isaacsim.core.simulation_manager import SimulationManager

        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        self.app.update()
        self._set_start_pose()
        SimulationManager.set_device("cpu")
        timeline.play()
        # The 6.3 examples update once after play "to allow physics to initialize".
        # UNVERIFIED: this may advance physics by a frame; the settle below absorbs it.
        self.app.update()
        self._body = rigid_prim(VEHICLE_PATH)
        self._prev_vel = np.zeros(3)
        self._prev_gyro = np.zeros(3)
        zero = np.zeros(3)
        for _ in range(self.physics_hz // 4):  # settle on the ground
            self.step(zero, zero, 1.0 / self.physics_hz)
        self._origin_enu = self._pose()[0]
        return self.step(zero, zero, 1.0 / self.physics_hz)

    def _pose(self) -> tuple[np.ndarray, np.ndarray]:
        positions, orientations = self._body.get_world_poses()  # world frame, wxyz
        return (
            np.asarray(positions.numpy()[0], dtype=float),
            np.asarray(orientations.numpy()[0], dtype=float),
        )

    def step(self, force_b: np.ndarray, torque_b: np.ndarray, dt: float) -> PlantState:
        from isaacsim.core.simulation_manager import SimulationManager

        if abs(dt * self.physics_hz - 1.0) > 1e-6:
            raise ValueError("IsaacPlant steps only at its own physics rate")
        _, quat_enu_flu = self._pose()
        r_wb = quat_to_rot(quat_enu_flu)  # FLU body to ENU world
        force_w = r_wb @ frd_to_flu(force_b)
        torque_w = r_wb @ frd_to_flu(torque_b)
        # World-frame load at the body origin (the centre of mass). PhysX clears it
        # after the step (module text), so each step applies its own.
        self._body.apply_forces_and_torques_at_pos(
            forces=force_w[None].astype(np.float32),
            torques=torque_w[None].astype(np.float32),
            local_frame=False,
        )
        # One engine step of the scene's own time step (UNVERIFIED: that this is the
        # timeStepsPerSecond written above; the climb row of the A/B check shows it).
        SimulationManager.step(steps=1)

        pos_enu, quat_enu_flu = self._pose()
        linear, angular = self._body.get_velocities()
        vel_enu = np.asarray(linear.numpy()[0], dtype=float)
        # rad/s. UNVERIFIED: taken as world frame (the source does not say).
        gyro_w = np.asarray(angular.numpy()[0], dtype=float)
        r_wb = quat_to_rot(quat_enu_flu)
        gyro_b = flu_to_frd(r_wb.T @ gyro_w)
        # An accelerometer reads acceleration minus gravity. Taken from the
        # velocity change, so ground contact is in it too.
        accel_w = (vel_enu - self._prev_vel) / dt + np.array([0.0, 0.0, self.gravity])
        ang_accel_b = (gyro_b - self._prev_gyro) / dt
        self._prev_vel, self._prev_gyro = vel_enu, gyro_b
        origin = getattr(self, "_origin_enu", pos_enu)
        height = pos_enu[2] - origin[2]
        return PlantState(
            enu_to_ned(pos_enu - origin),
            enu_to_ned(vel_enu),
            quat_enu_flu_to_ned_frd(quat_enu_flu),
            gyro_b,
            flu_to_frd(r_wb.T @ accel_w),
            ang_accel_b,
            bool(height < 0.005),
        )
