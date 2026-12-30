"""The world of ``world.py`` in Isaac Sim: scene, balloon, camera ([X11]).

First run on 2026-12-28 on Isaac Sim 6.3.0 (findings SIM-F42 and SIM-F44), with
``python -m skyweave2.drone.fullsim isaac-smoke`` (README.md, "GPU day").

What it adds to ``isaac_plant.IsaacPlant`` (the vehicle in PhysX):

- the scene of a ``scenes.SceneSpec`` (``scene_usd``, plain USD);
- the balloon as a second rigid body. PhysX integrates it in the same step
  as the vehicle. Its gravity is off; ``balloon.BalloonModel`` gives its
  load, which is applied before each step;
- the camera's pictures for ``world.World``: an ``RtxCamera`` with the
  OpenCV pinhole lens schema, set as in Isaac Sim's own example
  ``camera_opencv_pinhole.py``, read through a ``CameraSensor``.

Order matters at start: the stage (vehicle, scene, balloon, camera) is
complete before the timeline plays. :func:`build_world` keeps that order.

The smoke run
checks the camera as a whole: it finds the red balloon in each picture and
compares its place with the truth box, which ``world.py`` computes from the
lens model alone. A wrong mount rotation, lens, principal point or a late
picture shows there as a number of pixels.
"""

from __future__ import annotations

import json
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any

import numpy as np

from skyweave2.drone.camera import CameraModel
from skyweave2.drone.fullsim.balloon import BalloonModel
from skyweave2.drone.fullsim.bridge import Simulator
from skyweave2.drone.fullsim.forces import Environment, Wind
from skyweave2.drone.fullsim.frames import (
    enu_to_ned,
    frd_to_flu,
    ned_to_enu,
    quat_from_euler,
    quat_ned_frd_to_enu_flu,
    quat_to_rot,
    rot_to_quat,
    usd_camera_optics,
    usd_camera_rotation,
)
from skyweave2.drone.fullsim.isaac_plant import CAMERA_PATH, IsaacPlant
from skyweave2.drone.fullsim.model import VehicleModel
from skyweave2.drone.fullsim.picture_service import PictureObject, PicturePose
from skyweave2.drone.fullsim.scene_usd import build_scene, exposure
from skyweave2.drone.fullsim.scenes import SceneSpec
from skyweave2.drone.fullsim.sensor import SensorModel
from skyweave2.drone.fullsim.world import FrameRecord, World, red_centre, sim_camera

BALLOON_PATH = "/World/balloon"
GROUND_PATH = "/World/ground"  # made by isaac_plant
PICTURE_CAMERA_PATH = "/World/picture_camera"
PICTURE_OBJECTS_PATH = "/World/picture_objects"
BALLOON_COLOUR = (0.85, 0.05, 0.05)

# The smoke run's limits (README, "GPU day", step 2). Provisional: set before any
# picture existed. The balloon is tens of pixels wide, so a right camera is well inside.
SMOKE_MIN_SEEN = 0.95  # share of the frames with the balloon in view in which it is found
SMOKE_MAX_MEDIAN_PX = 3.0  # red balloon to truth box, median over the run
SMOKE_MAX_PX = 10.0  # the same, worst frame


def _balloon_material(stage: Any, prim: Any) -> None:
    """Provisional thin latex shell. The upward view sees daylight through both walls."""
    from pxr import Gf, Sdf, UsdShade

    material = UsdShade.Material.Define(stage, "/World/looks/balloon")
    shader = UsdShade.Shader.Define(stage, "/World/looks/balloon/surface")
    shader.SetSourceAsset(Sdf.AssetPath("OmniSurface.mdl"), "mdl")
    shader.SetSourceAssetSubIdentifier("OmniSurface", "mdl")
    for name in ("diffuse_reflection_color", "specular_transmission_color"):
        shader.CreateInput(name, Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*BALLOON_COLOUR))
    shader.CreateInput("thin_walled", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("enable_specular_transmission", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("specular_transmission_weight", Sdf.ValueTypeNames.Float).Set(0.9)
    shader.CreateInput("specular_reflection_roughness", Sdf.ValueTypeNames.Float).Set(0.45)
    material.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)


def _smooth_ball(radius: float) -> tuple[np.ndarray, np.ndarray, list[int], list[int]]:
    """Points, normals, face sizes and face indices of a ball of 64 by 32 patches."""
    around, down = 64, 32
    theta = np.linspace(0.0, np.pi, down + 1)[:, None]
    phi = np.arange(around)[None, :] * (2.0 * np.pi / around)
    normals = np.stack(
        [np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta) + 0.0 * phi],
        axis=-1,
    ).reshape(-1, 3)
    faces = [
        (i * around + j, (i + 1) * around + j, (i + 1) * around + k, i * around + k)
        for i in range(down)
        for j, k in ((j, (j + 1) % around) for j in range(around))
    ]
    return radius * normals, normals, [4] * len(faces), [v for face in faces for v in face]


def _balloon_skin(stage: Any, path: str, radius: float) -> Any:
    """Smooth render mesh with the balloon material, shared by both cameras."""
    from pxr import Gf, UsdGeom, Vt

    points, normals, counts, indices = _smooth_ball(radius)
    skin = UsdGeom.Mesh.Define(stage, path)
    skin.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
    skin.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals.astype(np.float32)))
    skin.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    skin.CreateFaceVertexCountsAttr(counts)
    skin.CreateFaceVertexIndicesAttr(indices)
    skin.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    skin.CreateDisplayColorAttr([Gf.Vec3f(*BALLOON_COLOUR)])
    _balloon_material(stage, skin.GetPrim())
    return skin


def add_balloon_prim(
    stage: Any, model: BalloonModel, pos_enu: np.ndarray, *, air_density: float
) -> None:
    """The balloon as a rigid body with its engine mass, gravity off (plain USD).

    Two children: a sphere that only collides, and a smooth mesh that only shows. The
    renderer draws a USD sphere as a coarse polygon, 3 px too narrow at 6 m (SIM-F42).
    """
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics

    radius = model.diameter_m / 2.0
    xf = UsdGeom.Xform.Define(stage, BALLOON_PATH)
    xf.AddTranslateOp().Set(Gf.Vec3d(*(float(c) for c in pos_enu)))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
    prim = xf.GetPrim()

    collider = UsdGeom.Sphere.Define(stage, BALLOON_PATH + "/collision")
    collider.CreateRadiusAttr(radius)
    collider.MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(collider.GetPrim())

    _balloon_skin(stage, BALLOON_PATH + "/skin", radius)

    UsdPhysics.RigidBodyAPI.Apply(prim)
    # PhysX reads disableGravity at first play, before the runtime RigidPrim
    # handle exists. Plain USD builds can still author the named attributes.
    try:
        from pxr import PhysxSchema
    except ImportError:
        pass
    else:
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(model.body_mass_kg(air_density)))
    for name, kind, value in (
        ("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool, True),
        ("physxRigidBody:linearDamping", Sdf.ValueTypeNames.Float, 0.0),
        ("physxRigidBody:angularDamping", Sdf.ValueTypeNames.Float, 0.0),
        ("physxRigidBody:sleepThreshold", Sdf.ValueTypeNames.Float, 0.0),
    ):
        prim.CreateAttribute(name, kind).Set(value)


class IsaacBalloonBody:
    """The balloon in PhysX (``world.BalloonBody``).

    ``origin_enu`` gives the vehicle's start point in the Isaac world, the origin of
    every NED position. It is asked at each reset, because the plant's reset restarts
    the timeline, and a runtime handle belongs to one run of it.
    """

    def __init__(
        self,
        model: BalloonModel,
        *,
        pos_ned: tuple[float, float, float],
        origin_enu: Callable[[], np.ndarray],
        air_density: float = 1.225,
    ) -> None:
        self.model = model
        self.air_density = air_density
        self._start_ned = np.asarray(pos_ned, dtype=float)
        self._origin = origin_enu
        self._origin_enu = np.zeros(3)
        self._body: Any = None

    def start_enu(self) -> np.ndarray:
        return np.asarray(self._origin(), dtype=float) + ned_to_enu(self._start_ned)

    def reset(self) -> None:
        """Call after the plant's reset: take a fresh handle and put the balloon back."""
        from skyweave2.drone.fullsim.isaac_plant import rigid_prim

        self._origin_enu = np.asarray(self._origin(), dtype=float)
        self._body = rigid_prim(BALLOON_PATH)
        self._body.set_world_poses(positions=self.start_enu()[None].astype(np.float32))
        zero = np.zeros((1, 3), dtype=np.float32)
        self._body.set_velocities(linear_velocities=zero, angular_velocities=zero)

    def advance(self, wind_ned: np.ndarray, dt: float) -> None:
        linear, _angular = self._body.get_velocities()
        vel_ned = enu_to_ned(np.asarray(linear.numpy()[0], dtype=float))
        force_ned = self.model.force_ned(vel_ned, wind_ned, self.air_density)
        # World-frame load at the centre. It must act for the coming step only
        # (isaac_plant.IsaacPlant.step has the same need and the same check).
        self._body.apply_forces_and_torques_at_pos(
            forces=ned_to_enu(force_ned)[None].astype(np.float32),
            local_frame=False,
        )

    def position_ned(self) -> np.ndarray:
        positions, _orientations = self._body.get_world_poses()
        return enu_to_ned(np.asarray(positions.numpy()[0], dtype=float) - self._origin_enu)


def _lens_attributes(camera: CameraModel) -> dict[str, Any]:
    from pxr import Gf

    lens = "omni:lensdistortion:opencvPinhole:"
    k1, k2, p1, p2, k3 = (float(c) for c in camera.dist)  # OpenCV order ([V-D11])
    # [C2] counts from the first pixel centre. RTX counts from the image
    # corner (checked with a target on the optical axis, SIM-F42).
    return {
        lens + "fx": float(camera.f_px), lens + "fy": float(camera.f_px),
        lens + "cx": float(camera.cx) + 0.5, lens + "cy": float(camera.cy) + 0.5,
        lens + "k1": k1, lens + "k2": k2, lens + "p1": p1, lens + "p2": p2, lens + "k3": k3,
        lens + "k4": 0.0, lens + "k5": 0.0, lens + "k6": 0.0,
        lens + "imageSize": Gf.Vec2i(int(camera.width), int(camera.height)),
    }  # fmt: skip


class IsaacCamera:
    """An RTX camera with the lens of a ``CameraModel``, with pictures on demand."""

    WARM_UP_RENDERS = 60

    def __init__(
        self,
        camera: CameraModel,
        *,
        pos_b: tuple[float, float, float] = (0.0, 0.0, 0.0),
        path: str = CAMERA_PATH,
    ) -> None:
        import carb
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera

        self.model = camera
        translation = frd_to_flu(np.asarray(pos_b, dtype=float))[None]
        orientation = rot_to_quat(usd_camera_rotation(np.asarray(camera.r_body_cam)))[None]
        self._camera = RtxCamera(
            path,
            schemas=["OmniLensDistortionOpenCvPinholeAPI"],
            attributes=_lens_attributes(camera),
            translations=translation,
            orientations=orientation,
        )
        prim = self._camera.prims[0]
        prim.GetAttribute("omni:lensdistortion:model").Set("opencvPinhole")
        # For the attached camera this is relative to the vehicle. The
        # constructor also writes a world pose, so set the local pose (SIM-F36).
        self._camera.set_local_poses(translations=translation, orientations=orientation)
        self._write_usd_optics(camera)
        # Exposure gain belongs to sensor.py. Raw levels vary with light (SIM-F42).
        carb.settings.get_settings().set("/rtx/post/histogram/enabled", False)
        # Reinhard preserves the shadow detail on the underside of the balloon.
        carb.settings.get_settings().set_int("/rtx/post/tonemap/op", 2)
        self._sensor = CameraSensor(
            self._camera, resolution=(int(camera.height), int(camera.width)), annotators=["rgb"]
        )
        self.renders = 0

    def _write_usd_optics(self, camera: CameraModel) -> None:
        from pxr import Gf, UsdGeom

        # The OpenCV schema controls projection (SIM-F42). Keep USD optics
        # consistent for readers that ignore the schema.
        focal, h_aperture, v_aperture = usd_camera_optics(camera.f_px, camera.width, camera.height)
        usd = UsdGeom.Camera(self._camera.prims[0])
        usd.CreateFocalLengthAttr().Set(float(focal))
        usd.CreateHorizontalApertureAttr().Set(float(h_aperture))
        usd.CreateVerticalApertureAttr().Set(float(v_aperture))
        usd.CreateClippingRangeAttr().Set(Gf.Vec2f(0.02, 5000.0))

    def set_lens(self, camera: CameraModel) -> None:
        if camera != self.model:
            prim = self._camera.prims[0]
            for name, value in _lens_attributes(camera).items():
                prim.GetAttribute(name).Set(value)
            self._write_usd_optics(camera)
            self.model = camera

    def set_pose(self, position: np.ndarray, orientation: np.ndarray) -> None:
        self._camera.set_local_poses(translations=position[None], orientations=orientation[None])

    def capture(self) -> np.ndarray:
        """Render now and return the picture, ``(height, width, 3)`` ``uint8``.

        On Isaac Sim 6.3 the first RGB read after a pose change still shows
        the previous pose, even in the zero-delay experience (SIM-F42).
        Render twice with physics held. Only the second read is current.
        """
        from isaacsim.core.rendering_manager import RenderingManager

        RenderingManager.render()
        self.renders += 1
        for _ in range(self.WARM_UP_RENDERS):
            RenderingManager.render()
            self.renders += 1
            data, _info = self._sensor.get_data("rgb")
            if data is not None:
                return np.asarray(data.numpy())
        raise RuntimeError(f"the camera gave no picture in {self.WARM_UP_RENDERS} renders")


def picture_camera_transform(
    origin_enu: np.ndarray, camera: CameraModel, pose: PicturePose
) -> tuple[np.ndarray, np.ndarray]:
    """ENU translation and wxyz USD camera orientation at the capture pose ([X5])."""
    position = origin_enu + ned_to_enu(pose.pos_ned)
    body_enu = quat_ned_frd_to_enu_flu(quat_from_euler(*pose.attitude_rpy))
    rotation = quat_to_rot(body_enu) @ usd_camera_rotation(camera.rotation())
    return position, rot_to_quat(rotation)


def picture_object_transform(
    origin_enu: np.ndarray, obj: PictureObject
) -> tuple[np.ndarray, tuple[float, float, float]]:
    """Set the ENU centre and scale of an upright unit-radius ellipsoid."""
    radius = obj.width_m / 2.0
    return origin_enu + ned_to_enu(obj.pos_ned), (radius, radius, obj.height_m / 2.0)


class IsaacPictureMaker:
    """Provisional [X18] scene view from a free camera at the past capture pose.

    The picture shows the configured scene and the red ellipsoids requested by
    the harness. The PhysX vehicle's collision box is invisible. This route
    creates no physical balloon body, and the ellipsoids have no colliders.
    """

    def __init__(
        self, spec: SceneSpec, origin_enu: Callable[[], np.ndarray], *, assets: Path | None = None
    ) -> None:
        import omni.usd
        from pxr import UsdGeom

        self._stage = omni.usd.get_context().get_stage()
        build_scene(self._stage, spec, ground_path=GROUND_PATH, assets=assets)
        UsdGeom.Scope.Define(self._stage, PICTURE_OBJECTS_PATH)
        self._origin_enu = origin_enu
        self._camera: IsaacCamera | None = None
        self._objects: dict[str, tuple[Any, Any, Any]] = {}
        self._visible: set[str] = set()

    def make(
        self, camera: CameraModel, pose: PicturePose, objects: Sequence[PictureObject]
    ) -> np.ndarray:
        from pxr import Gf, UsdGeom

        if self._camera is None:
            self._camera = IsaacCamera(camera, path=PICTURE_CAMERA_PATH)
        else:
            self._camera.set_lens(camera)
        origin = self._origin_enu()
        self._camera.set_pose(*picture_camera_transform(origin, camera, pose))

        visible = {obj.name for obj in objects}
        for name in self._visible - visible:
            self._objects[name][0].MakeInvisible()
        for obj in objects:
            if obj.name not in self._objects:
                path = f"{PICTURE_OBJECTS_PATH}/object_{len(self._objects)}"
                skin = _balloon_skin(self._stage, path, 1.0)
                xf = UsdGeom.Xformable(skin.GetPrim())
                self._objects[obj.name] = (skin, xf.AddTranslateOp(), xf.AddScaleOp())
            skin, translate, scale = self._objects[obj.name]
            position, radii = picture_object_transform(origin, obj)
            translate.Set(Gf.Vec3d(*(float(value) for value in position)))
            scale.Set(Gf.Vec3f(*radii))
            if obj.name not in self._visible:
                skin.MakeVisible()
        self._visible = visible
        return self._camera.capture()


def build_world(
    app: Any,
    model: VehicleModel,
    spec: SceneSpec,
    *,
    physics_hz: int,
    balloon: BalloonModel | None = None,
    balloon_pos_ned: tuple[float, float, float] = (1.0, 0.0, -6.0),
    camera_pos_b: tuple[float, float, float] = (0.0, 0.0, 0.0),
    wind: Wind | None = None,
    env: Environment | None = None,
    sensor: SensorModel | None = None,
    render: bool = True,
    seed: int = 0,
    assets: Path | None = None,
) -> World:
    """Vehicle, scene, balloon and camera in one stage, ready to step. ``assets`` as in
    ``scene_usd.build_scene``."""
    import omni.usd

    env = env or Environment()
    camera = sim_camera()
    plant = IsaacPlant(app, model, physics_hz=physics_hz, gravity=env.gravity)
    stage = omni.usd.get_context().get_stage()
    build_scene(stage, spec, ground_path=GROUND_PATH, assets=assets)
    body = None
    if balloon is not None:
        body = IsaacBalloonBody(
            balloon,
            pos_ned=balloon_pos_ned,
            origin_enu=plant.origin_enu,
            air_density=env.air_density,
        )
        add_balloon_prim(stage, balloon, body.start_enu(), air_density=env.air_density)
    shots = IsaacCamera(camera, pos_b=camera_pos_b) if render else None
    # Simulator() resets the plant: the timeline plays and the vehicle settles. World()
    # resets once more, and then the balloon takes its handle from that run.
    sim = Simulator(model, plant, env=env, wind=wind, physics_hz=physics_hz)
    return World(
        sim,
        balloon=body,
        camera=camera,
        camera_pos_b=camera_pos_b,
        render=shots.capture if shots is not None else None,
        sensor=sensor,
        seed=seed,
    )


def _save_picture(path: Path, image: np.ndarray) -> str:
    """PNG when Pillow is there (Isaac Sim's Python has it), else a numpy file."""
    try:
        from PIL import Image
    except ImportError:
        out = path.with_suffix(".npy")
        np.save(out, image)
        return out.name
    Image.fromarray(image).save(path.with_suffix(".png"))
    return path.with_suffix(".png").name


def _frame_obj(frame: FrameRecord) -> dict[str, Any]:
    truth = frame.truth
    seen = red_centre(frame.image) if frame.image is not None else None
    error = None
    if truth is not None and seen is not None:
        du, dv = seen[0] - truth.centre_px[0], seen[1] - truth.centre_px[1]
        error = round(float(np.hypot(du, dv)), 2)
    return {
        "index": frame.index,
        "t_s": frame.t_s,
        "raw_mean": frame.raw_mean,
        "gain": frame.gain,
        "balloon": None
        if truth is None
        else {
            "centre_px": [round(c, 2) for c in truth.centre_px],
            "size_px": [round(c, 2) for c in truth.size_px],
            "range_m": round(truth.range_m, 3),
            "in_view": truth.in_view,
        },
        "has_picture": frame.image is not None,
        "red_px": None if seen is None else [round(seen[0], 2), round(seen[1], 2), seen[2]],
        "red_minus_truth_px": error,
    }


def judge(rows: list[dict[str, Any]], expected_frames: int) -> list[str]:
    """What is wrong with a smoke run's frames; an empty list is a pass.

    It fails on: fewer frames than the run's length gives, a frame with no picture, no
    frame with the balloon in view, the balloon not found in a frame where the truth box
    says it is in view (more than 5 % of them), and a distance from the red balloon to
    the truth box over the limits. The mean level is not judged: it sets the lights.
    """
    problems = []
    if len(rows) < expected_frames:
        problems.append(f"{len(rows)} frames, {expected_frames} expected")
    blank = sum(1 for r in rows if not r["has_picture"])
    if blank:
        problems.append(f"{blank} frames have no picture")
    in_view = [r for r in rows if r["balloon"] is not None and r["balloon"]["in_view"]]
    if not in_view:
        problems.append("the balloon is in view in no frame: nothing was checked")
        return problems
    seen = [r for r in in_view if r["red_minus_truth_px"] is not None]
    if len(seen) < SMOKE_MIN_SEEN * len(in_view):
        problems.append(
            f"the balloon was found in {len(seen)} of the {len(in_view)} frames where"
            " the truth box has it in view"
        )
    if seen:
        errors = [r["red_minus_truth_px"] for r in seen]
        median, worst = float(np.median(errors)), float(np.max(errors))
        if median > SMOKE_MAX_MEDIAN_PX:
            problems.append(
                f"red balloon to truth box: median {median:.1f} px,"
                f" limit {SMOKE_MAX_MEDIAN_PX:g}"
            )
        if worst > SMOKE_MAX_PX:
            problems.append(
                f"red balloon to truth box: worst frame {worst:.1f} px, limit {SMOKE_MAX_PX:g}"
            )
    return problems


def smoke(
    world: World,
    spec: SceneSpec,
    out_dir: Path,
    *,
    seconds: float,
    pwm: int,
    assets: Path | None = None,
) -> dict:
    """Step the world with all motors at ``pwm`` and write what the camera saw.

    The report's ``passed`` and ``problems`` are :func:`judge`'s verdict; the command
    ends with a non-zero status when it did not pass.

    Saves the first, the middle and the last picture and ``report.json``. Read two
    things in the report:

    - ``red_minus_truth_px``: the distance from the red balloon in the picture to the
      truth box. A few pixels at most is right. A large constant value is a wrong
      mount, lens or principal point; a value that grows with the balloon's speed
      across the picture is a late picture.
    - ``raw_mean``: the mean level before the sensor step. Far from 50 to 150 means that
      ``scene_usd.exposure`` does not fit the scene.
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    steps = int(round(seconds * world.sim.physics_hz))
    frames: list[FrameRecord] = []
    t0 = time.perf_counter()
    sample = None
    for _ in range(steps):
        sample, frame = world.step([pwm] * world.sim.model.n_motors)
        if frame is not None:
            frames.append(frame)
    wall = time.perf_counter() - t0
    saved = []
    picks = (frames[0], frames[len(frames) // 2], frames[-1]) if frames else ()
    for frame in {f.index: f for f in picks}.values():
        if frame.image is not None:
            saved.append(_save_picture(out_dir / f"frame-{frame.index:04d}", frame.image))
    rows = [_frame_obj(f) for f in frames]
    problems = judge(rows, steps // world.frame_every)
    errors = [r["red_minus_truth_px"] for r in rows if r["red_minus_truth_px"] is not None]
    levels = [r["raw_mean"] for r in rows if r["raw_mean"] is not None]
    state = sample.state if sample is not None else None
    report = {
        "scene": spec.to_obj(),
        "scene_id": spec.scene_id(),
        "look": "plain shapes" if assets is None else "nvidia assets",
        "exposure": exposure(spec.light_state),
        "model": world.sim.model.name,
        "model_id": world.sim.model.model_id(),
        "camera": world.camera.to_obj(),
        "physics_hz": world.sim.physics_hz,
        "steps": steps,
        "sim_seconds": steps / world.sim.physics_hz,
        "wall_seconds": round(wall, 3),
        "speed_against_real_time": round(steps / world.sim.physics_hz / wall, 3),
        "pwm": pwm,
        "vehicle_pos_ned": None if state is None else [round(float(c), 4) for c in state.pos_ned],
        "vehicle_vel_ned": None if state is None else [round(float(c), 4) for c in state.vel_ned],
        "passed": not problems,
        "problems": problems,
        "frames_expected": steps // world.frame_every,
        "frames_with_balloon_seen": len(errors),
        "red_minus_truth_px_median": round(float(np.median(errors)), 2) if errors else None,
        "red_minus_truth_px_max": round(float(np.max(errors)), 2) if errors else None,
        "raw_mean_median": round(float(np.median(levels)), 2) if levels else None,
        "frames": rows,
        "pictures": saved,
    }
    (out_dir / "report.json").write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    return report
