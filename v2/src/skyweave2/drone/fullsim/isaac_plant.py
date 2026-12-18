"""PhysX in Isaac Sim as the plant ([X7]).

NOT RUN. This file was written on a machine with no GPU, against the Isaac
Sim 6.3 documentation as read on 2026-12-18. It has never been executed.
The first step on a GPU machine is ``python -m skyweave2.drone.fullsim
plant-check --plant isaac`` (README.md, "GPU day"): it compares this plant
with the reference plant and shows a wrong frame, unit or time step at once.

Run it with Isaac Sim's own Python (3.12). It imports only ``model``,
``forces``, ``frames``, ``rigid_body`` and ``bridge`` from this package, and
those need only numpy and PyYAML.

What is certain and what is not:

- The stage is written with plain USD (``pxr``): physics scene, gravity,
  ground, the rigid body, its mass, inertia and collision box, the camera.
  PhysX settings are written by attribute name, so no PhysX Python schema
  module is needed.
- Runtime calls use the Core Experimental API, the supported one in 6.x
  (``isaacsim.core.api`` and its ``World`` are deprecated since 6.0).
  Read in the docs: ``RigidPrim(paths)``, ``apply_forces_and_torques_at_pos(
  forces, torques, *, positions, indices, local_frame)``, ``get_world_poses()``,
  ``get_velocities()``, results as Warp arrays with ``.numpy()``, and
  ``SimulationManager.step(steps=1)``.
- NOT confirmed in the docs, so the A/B check must confirm them (each is
  marked ``UNVERIFIED`` below): the quaternion order of ``get_world_poses``
  (assumed ``wxyz``), the unit of the angular velocity (assumed rad/s, world
  frame), that an applied force lasts exactly one physics step, that
  ``SimulationManager.step`` advances exactly ``1 / physics_hz``, and the
  camera sensor calls.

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
    usd_camera_optics,
    usd_camera_rotation,
)
from skyweave2.drone.fullsim.model import VehicleModel
from skyweave2.drone.fullsim.rigid_body import PlantState

VEHICLE_PATH = "/World/vehicle"
CAMERA_PATH = "/World/vehicle/camera"
# The collision box that stands in for the airframe until the CAD mesh is in.
BODY_BOX_M = (0.21, 0.21, 0.06)  # x, y, z extent; Provisional
GROUND_GAP_M = 0.002  # start this far above the ground, then settle


def start_app(*, headless: bool = True) -> Any:
    """Start Isaac Sim. Call this before any other function here."""
    from isaacsim import SimulationApp

    return SimulationApp({"headless": headless})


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
        camera: Any | None = None,
    ) -> None:
        self.app = app
        self.model = model
        self.physics_hz = int(physics_hz)
        self.gravity = gravity
        self.yaw0 = yaw0_rad
        self._rest_z = BODY_BOX_M[2] / 2.0 + GROUND_GAP_M
        self._build_stage(camera)
        self._body: Any = None
        self._prev_vel = np.zeros(3)
        self._prev_gyro = np.zeros(3)

    # -- stage (plain USD) ------------------------------------------------------

    def _build_stage(self, camera: Any | None) -> None:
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
        scene.GetPrim().CreateAttribute(
            "physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt
        ).Set(self.physics_hz)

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
            ("physxRigidBody:maxAngularVelocity", Sdf.ValueTypeNames.Float, 1.0e5),
            ("physxRigidBody:maxLinearVelocity", Sdf.ValueTypeNames.Float, 1.0e5),
            ("physxRigidBody:sleepThreshold", Sdf.ValueTypeNames.Float, 0.0),
        ):
            prim.CreateAttribute(name, kind).Set(value)

        box = UsdGeom.Cube.Define(stage, VEHICLE_PATH + "/collision")
        box.CreateSizeAttr(1.0)
        UsdGeom.Xformable(box.GetPrim()).AddScaleOp().Set(Gf.Vec3f(*BODY_BOX_M))
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())

        if camera is not None:  # a drone.camera.CameraModel
            cam = UsdGeom.Camera.Define(stage, CAMERA_PATH)
            focal, h_ap, v_ap = usd_camera_optics(camera.f_px, camera.width, camera.height)
            cam.CreateFocalLengthAttr(focal)
            cam.CreateHorizontalApertureAttr(h_ap)
            cam.CreateVerticalApertureAttr(v_ap)
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 5000.0))
            r_cam = usd_camera_rotation(np.array(camera.r_body_cam))
            cw, cx, cy, cz = (float(c) for c in rot_to_quat(r_cam))
            UsdGeom.Xformable(cam.GetPrim()).AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
                Gf.Quatd(cw, cx, cy, cz)
            )
        self._set_start_pose()

    def _set_start_pose(self) -> None:
        from pxr import Gf

        w, x, y, z = (
            float(c) for c in quat_ned_frd_to_enu_flu(quat_from_euler(0.0, 0.0, self.yaw0))
        )
        self._translate.Set(Gf.Vec3d(0.0, 0.0, self._rest_z))
        self._orient.Set(Gf.Quatd(w, x, y, z))

    # -- runtime (Core Experimental API) -----------------------------------------

    def reset(self) -> PlantState:
        import omni.timeline
        from isaacsim.core.experimental.prims import RigidPrim

        timeline = omni.timeline.get_timeline_interface()
        timeline.stop()
        self.app.update()
        self._set_start_pose()
        timeline.play()
        self.app.update()
        self._body = RigidPrim(VEHICLE_PATH)
        self._prev_vel = np.zeros(3)
        self._prev_gyro = np.zeros(3)
        zero = np.zeros(3)
        for _ in range(self.physics_hz // 4):  # settle on the ground
            self.step(zero, zero, 1.0 / self.physics_hz)
        self._origin_enu = self._pose()[0]
        return self.step(zero, zero, 1.0 / self.physics_hz)

    def _pose(self) -> tuple[np.ndarray, np.ndarray]:
        positions, orientations = self._body.get_world_poses()
        # UNVERIFIED: quaternion order assumed (w, x, y, z).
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
        # World-frame load at the body origin (the centre of mass).
        # UNVERIFIED: the load must act for this one physics step only.
        self._body.apply_forces_and_torques_at_pos(
            forces=force_w[None].astype(np.float32),
            torques=torque_w[None].astype(np.float32),
            local_frame=False,
        )
        # UNVERIFIED: must advance exactly one physics step of 1 / physics_hz.
        SimulationManager.step(steps=1)

        pos_enu, quat_enu_flu = self._pose()
        linear, angular = self._body.get_velocities()
        vel_enu = np.asarray(linear.numpy()[0], dtype=float)
        # UNVERIFIED: angular velocity assumed rad/s in the world frame.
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


class IsaacCamera:
    """RGB frames from the vehicle's camera prim. UNVERIFIED API (see module text).

    From the 6.x migration guide: ``CameraSensor(RtxCamera(path, tick_rate=...),
    resolution=(height, width), annotators=["rgb"])`` and
    ``data, info = sensor.get_data("rgb")``. The docs read here do not state
    the full signatures or how a frame is rendered from a script.
    """

    def __init__(self, app: Any, camera: Any, *, fps: float) -> None:
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera

        self.app = app
        self._sensor = CameraSensor(
            RtxCamera(CAMERA_PATH, tick_rate=float(fps)),
            resolution=(camera.height, camera.width),
            annotators=["rgb"],
        )

    def capture(self) -> np.ndarray:
        """Render now and return the frame as ``(height, width, channels)`` uint8."""
        self.app.update()  # UNVERIFIED: may also advance physics; check on GPU day
        data, _info = self._sensor.get_data("rgb")
        return np.asarray(data.numpy() if hasattr(data, "numpy") else data)
