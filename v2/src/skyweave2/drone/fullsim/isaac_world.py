"""The world of ``world.py`` in Isaac Sim: scene, balloon, camera ([X11]).

NOT RUN. Like ``isaac_plant.py``, this file was written on a machine with no
NVIDIA GPU, against the source of Isaac Sim at tag v6.3.0 (finding SIM-F36).
The first run is ``python -m skyweave2.drone.fullsim isaac-smoke``
(README.md, "GPU day"), after the plant A/B check has passed.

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

Each line that no source confirms is marked ``UNVERIFIED``. The smoke run
checks the camera as a whole: it finds the red balloon in each picture and
compares its place with the truth box, which ``world.py`` computes from the
lens model alone. A wrong mount rotation, lens, principal point or a late
picture shows there as a number of pixels.
"""

from __future__ import annotations

import json
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np

from skyweave2.drone.fullsim.balloon import BalloonModel
from skyweave2.drone.fullsim.bridge import Simulator
from skyweave2.drone.fullsim.forces import Environment, Wind
from skyweave2.drone.fullsim.frames import (
    enu_to_ned,
    frd_to_flu,
    ned_to_enu,
    rot_to_quat,
    usd_camera_optics,
    usd_camera_rotation,
)
from skyweave2.drone.fullsim.model import VehicleModel
from skyweave2.drone.fullsim.scenes import SceneSpec
from skyweave2.drone.fullsim.sensor import SensorModel
from skyweave2.drone.fullsim.world import FrameRecord, World, red_centre, sim_camera

BALLOON_PATH = "/World/balloon"
GROUND_PATH = "/World/ground"  # made by isaac_plant
BALLOON_COLOUR = (0.85, 0.05, 0.05)

# The smoke run's limits (README, "GPU day", step 2). Provisional: set before any
# picture existed. The balloon is tens of pixels wide, so a right camera is well inside.
SMOKE_MIN_SEEN = 0.95  # share of the frames with the balloon in view in which it is found
SMOKE_MAX_MEDIAN_PX = 3.0  # red balloon to truth box, median over the run
SMOKE_MAX_PX = 10.0  # the same, worst frame


def add_balloon_prim(
    stage: Any, model: BalloonModel, pos_enu: np.ndarray, *, air_density: float
) -> None:
    """A sphere with the balloon's size and its engine mass, gravity off (plain USD)."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics

    sphere = UsdGeom.Sphere.Define(stage, BALLOON_PATH)
    sphere.CreateRadiusAttr(model.diameter_m / 2.0)
    sphere.CreateDisplayColorAttr([Gf.Vec3f(*BALLOON_COLOUR)])
    xf = UsdGeom.Xformable(sphere.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*(float(c) for c in pos_enu)))
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
    prim = sphere.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.CollisionAPI.Apply(prim)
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


class IsaacCamera:
    """The flight camera on the vehicle: the lens of a ``CameraModel``, pictures on demand."""

    WARM_UP_RENDERS = 60

    def __init__(self, camera: Any, *, pos_b: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
        import carb
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
        from pxr import Gf, UsdGeom

        from skyweave2.drone.fullsim.isaac_plant import CAMERA_PATH

        self.model = camera
        lens = "omni:lensdistortion:opencvPinhole:"
        k1, k2, p1, p2, k3 = (float(c) for c in camera.dist)  # OpenCV order ([V-D11])
        # UNVERIFIED: that cx, cy count from the centre of the top-left pixel, as [C2]
        # and OpenCV do. A corner convention would shift the picture by half a pixel.
        attributes = {
            lens + "fx": float(camera.f_px), lens + "fy": float(camera.f_px),
            lens + "cx": float(camera.cx), lens + "cy": float(camera.cy),
            lens + "k1": k1, lens + "k2": k2, lens + "p1": p1, lens + "p2": p2, lens + "k3": k3,
            lens + "k4": 0.0, lens + "k5": 0.0, lens + "k6": 0.0,
            lens + "imageSize": Gf.Vec2i(int(camera.width), int(camera.height)),
        }  # fmt: skip
        translation = frd_to_flu(np.asarray(pos_b, dtype=float))[None]
        orientation = rot_to_quat(usd_camera_rotation(np.asarray(camera.r_body_cam)))[None]
        self._camera = RtxCamera(
            CAMERA_PATH,
            schemas=["OmniLensDistortionOpenCvPinholeAPI"],
            attributes=attributes,
            translations=translation,
            orientations=orientation,
        )
        prim = self._camera.prims[0]
        prim.GetAttribute("omni:lensdistortion:model").Set("opencvPinhole")
        # The camera is a child of the vehicle. The constructor also writes a world
        # pose, so the local pose is written once more (SIM-F36).
        self._camera.set_local_poses(translations=translation, orientations=orientation)
        # UNVERIFIED: whether the lens schema's fx, fy replace the USD focal length.
        # Both say the same, so either way the picture has the model's focal length.
        focal, h_aperture, v_aperture = usd_camera_optics(camera.f_px, camera.width, camera.height)
        usd = UsdGeom.Camera(prim)
        usd.CreateFocalLengthAttr().Set(float(focal))
        usd.CreateHorizontalApertureAttr().Set(float(h_aperture))
        usd.CreateVerticalApertureAttr().Set(float(v_aperture))
        usd.CreateClippingRangeAttr().Set(Gf.Vec2f(0.02, 5000.0))
        # The sensor step (sensor.py) owns exposure. UNVERIFIED: this setting's path
        # (seen only in other projects' code). If every light gives the same mean
        # level in the smoke report, the renderer's auto exposure is still on.
        carb.settings.get_settings().set("/rtx/post/histogram/enabled", False)
        self._sensor = CameraSensor(
            self._camera, resolution=(int(camera.height), int(camera.width)), annotators=["rgb"]
        )
        self.renders = 0

    def capture(self) -> np.ndarray:
        """Render now and return the picture, ``(height, width, 3)`` ``uint8``.

        ``RenderingManager.render()`` updates the app with physics held, and Isaac
        Sim's own frame-delay test shows that a render brings the bodies' poses of the
        last physics step to the renderer. UNVERIFIED: that the picture which comes
        back is of this render and not of an earlier one (the zero-delay experience
        of ``isaac_plant.start_app`` is there for that).
        """
        from isaacsim.core.rendering_manager import RenderingManager

        for _ in range(self.WARM_UP_RENDERS):
            RenderingManager.render()
            self.renders += 1
            data, _info = self._sensor.get_data("rgb")
            if data is not None:
                return np.asarray(data.numpy())
        raise RuntimeError(f"the camera gave no picture in {self.WARM_UP_RENDERS} renders")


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
) -> World:
    """Vehicle, scene, balloon and camera in one stage, ready to step."""
    import omni.usd

    from skyweave2.drone.fullsim.isaac_plant import IsaacPlant
    from skyweave2.drone.fullsim.scene_usd import build_scene

    env = env or Environment()
    camera = sim_camera()
    plant = IsaacPlant(app, model, physics_hz=physics_hz, gravity=env.gravity)
    stage = omni.usd.get_context().get_stage()
    build_scene(stage, spec, ground_path=GROUND_PATH)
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


def smoke(world: World, spec: SceneSpec, out_dir: Path, *, seconds: float, pwm: int) -> dict:
    """Step the world with all motors at ``pwm`` and write what the camera saw.

    The report's ``passed`` and ``problems`` are :func:`judge`'s verdict; the command
    ends with a non-zero status when it did not pass.

    Saves the first, the middle and the last picture and ``report.json``. Read two
    things in the report:

    - ``red_minus_truth_px``: the distance from the red balloon in the picture to the
      truth box. A few pixels at most is right. A large constant value is a wrong
      mount, lens or principal point; a value that grows with the balloon's speed
      across the picture is a late picture.
    - ``raw_mean``: the mean level before the sensor step. Use it to set
      ``scene_usd.INTENSITY_PER_LUX`` (far from 50 to 150 means the lights are too
      weak or too strong for the renderer's exposure).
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
