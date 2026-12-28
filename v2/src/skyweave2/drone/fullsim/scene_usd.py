"""A :class:`scenes.SceneSpec` as USD prims ([X10]).

NOT RUN in a renderer. It uses only plain USD (``pxr``: UsdGeom, UsdLux,
UsdShade, UsdPhysics), no Isaac Sim module, so it can be checked wherever
``pxr`` is installed. How the result looks, and whether the light levels
give a usable picture, is known only after the first render
(``python -m skyweave2.drone.fullsim isaac-smoke``).

The world is ENU (x east, y north, z up), metres, as ``isaac_plant`` sets
the stage. Scene positions are NED from home, so north goes to +y and east
to +x.

Light. USD's light ``intensity`` is not lux, and how the two relate depends
on the renderer's settings. So a light state sets each light's intensity as
its lux times one constant, :data:`INTENSITY_PER_LUX`, and the camera's own
auto exposure (``sensor.SensorModel``) brings the picture to its level. The
constant is a first value. The smoke run prints each picture's mean level
before the sensor step; set the constant from that (finding SIM-F35).

- Outdoors: a dome light (the sky) and, with a sun, a distant light. With a
  sun, 80 % of the level comes from the sun and 20 % from the sky; with no
  sun, all of it from the sky (round numbers, Provisional).
- Indoors: one rectangular lamp at each grid point under the roof, facing
  down, and a weak dome so that no surface is fully black.

Everything that can hide the target or stop the vehicle gets a collider:
ground, trunks, crowns, racks, walls and roof.
"""

from __future__ import annotations

import math
from typing import Any

from skyweave2.drone.fullsim.scenes import SceneSpec

SCENE_ROOT = "/World/scene"
INTENSITY_PER_LUX = 0.02  # first value; not calibrated (module text)
SUN_SHARE = 0.8
SUN_ANGLE_DEG = 0.53  # the sun's disc

COLOURS: dict[str, tuple[float, float, float]] = {
    "grass": (0.13, 0.30, 0.08),
    "soil": (0.25, 0.20, 0.13),
    "trunk": (0.28, 0.19, 0.11),
    "crown": (0.07, 0.22, 0.06),
    "concrete": (0.48, 0.48, 0.46),
    "wall": (0.62, 0.63, 0.62),
    "roof": (0.35, 0.36, 0.38),
    "rack": (0.80, 0.42, 0.10),
    "sky": (0.55, 0.70, 0.95),
    "overcast": (0.75, 0.77, 0.80),
}


def _material(stage: Any, name: str) -> Any:
    from pxr import Gf, Sdf, UsdShade

    path = f"{SCENE_ROOT}/looks/{name}"
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*COLOURS[name]))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def _bind(prim: Any, material: Any, colour: str) -> None:
    from pxr import Gf, UsdGeom, UsdShade

    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
    UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(*COLOURS[colour])])


def _box(
    stage: Any,
    path: str,
    *,
    centre_enu: tuple[float, float, float],
    size_enu: tuple[float, float, float],
    material: Any,
    colour: str,
) -> Any:
    from pxr import Gf, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*centre_enu))
    xf.AddScaleOp().Set(Gf.Vec3f(*size_enu))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    _bind(cube.GetPrim(), material, colour)
    return cube


def _ground(
    stage: Any, spec: SceneSpec, material: Any, colour: str, ground_path: str | None
) -> None:
    if ground_path is not None:  # the plant made the ground: give it this scene's look
        _bind(stage.GetPrimAtPath(ground_path), material, colour)
        return
    half = spec.ground_half_m
    _box(
        stage,
        f"{SCENE_ROOT}/ground",
        centre_enu=(0.0, 0.0, -0.25),
        size_enu=(2.0 * half, 2.0 * half, 0.5),
        material=material,
        colour=colour,
    )


def _forest(stage: Any, spec: SceneSpec) -> None:
    from pxr import Gf, UsdGeom, UsdPhysics

    trunk_look, crown_look = _material(stage, "trunk"), _material(stage, "crown")
    for i, tree in enumerate(spec.trees()):
        base = f"{SCENE_ROOT}/trees/t{i:04d}"
        UsdGeom.Xform.Define(stage, base).AddTranslateOp().Set(
            Gf.Vec3d(tree.east_m, tree.north_m, 0.0)
        )
        trunk_h = tree.height_m - tree.crown_radius_m
        trunk = UsdGeom.Cylinder.Define(stage, base + "/trunk")
        trunk.CreateAxisAttr(UsdGeom.Tokens.z)
        trunk.CreateHeightAttr(trunk_h)
        trunk.CreateRadiusAttr(tree.trunk_radius_m)
        UsdGeom.Xformable(trunk.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, trunk_h / 2.0))
        crown = UsdGeom.Sphere.Define(stage, base + "/crown")
        crown.CreateRadiusAttr(tree.crown_radius_m)
        UsdGeom.Xformable(crown.GetPrim()).AddTranslateOp().Set(
            Gf.Vec3d(0.0, 0.0, tree.height_m - tree.crown_radius_m)
        )
        for prim, look, colour in (
            (trunk.GetPrim(), trunk_look, "trunk"),
            (crown.GetPrim(), crown_look, "crown"),
        ):
            UsdPhysics.CollisionAPI.Apply(prim)
            _bind(prim, look, colour)


def _warehouse(stage: Any, spec: SceneSpec) -> None:
    n, e, h = spec.hall_n_m, spec.hall_e_m, spec.hall_height_m
    wall, roof, rack = _material(stage, "wall"), _material(stage, "roof"), _material(stage, "rack")
    t = 0.3  # wall thickness
    for name, centre, size in (
        ("wall_n", (0.0, n / 2.0 + t / 2.0, h / 2.0), (e + 2.0 * t, t, h)),
        ("wall_s", (0.0, -n / 2.0 - t / 2.0, h / 2.0), (e + 2.0 * t, t, h)),
        ("wall_e", (e / 2.0 + t / 2.0, 0.0, h / 2.0), (t, n, h)),
        ("wall_w", (-e / 2.0 - t / 2.0, 0.0, h / 2.0), (t, n, h)),
    ):
        _box(
            stage,
            f"{SCENE_ROOT}/hall/{name}",
            centre_enu=centre,
            size_enu=size,
            material=wall,
            colour="wall",
        )
    _box(
        stage,
        f"{SCENE_ROOT}/hall/roof",
        centre_enu=(0.0, 0.0, h + t / 2.0),
        size_enu=(e + 2.0 * t, n + 2.0 * t, t),
        material=roof,
        colour="roof",
    )
    for i, r in enumerate(spec.racks()):
        _box(
            stage,
            f"{SCENE_ROOT}/racks/r{i:02d}",
            centre_enu=(r.east_m, r.north_m, r.height_m / 2.0),
            size_enu=(r.size_e_m, r.size_n_m, r.height_m),
            material=rack,
            colour="rack",
        )


def _lights(stage: Any, spec: SceneSpec) -> None:
    from pxr import Gf, UsdGeom, UsdLux

    light = spec.light_state
    level = light.illuminance_lux * INTENSITY_PER_LUX
    dome = UsdLux.DomeLight.Define(stage, f"{SCENE_ROOT}/lights/sky")
    if light.indoor:
        dome.CreateIntensityAttr(0.02 * level)
        dome.CreateColorAttr(Gf.Vec3f(1.0, 1.0, 1.0))
        lamps = spec.lamps()
        side = 1.2
        for i, (north, east) in enumerate(lamps):
            lamp = UsdLux.RectLight.Define(stage, f"{SCENE_ROOT}/lights/lamp{i:03d}")
            lamp.CreateWidthAttr(side)
            lamp.CreateHeightAttr(side)
            # One lamp lights its own grid cell: the level times the cell's area over
            # the lamp's area (a rectangular light faces -z, which is down here).
            cell = spec.lamp_pitch_m**2
            lamp.CreateIntensityAttr(level * cell / (side * side) / math.pi)
            UsdGeom.Xformable(lamp.GetPrim()).AddTranslateOp().Set(
                Gf.Vec3d(east, north, spec.hall_height_m - 0.5)
            )
        return
    sun_dir = spec.sun_direction_ned()
    sky = "sky" if sun_dir is not None else "overcast"
    dome.CreateColorAttr(Gf.Vec3f(*COLOURS[sky]))
    dome.CreateIntensityAttr(level * (1.0 - SUN_SHARE if sun_dir is not None else 1.0))
    if sun_dir is None:
        return
    sun = UsdLux.DistantLight.Define(stage, f"{SCENE_ROOT}/lights/sun")
    sun.CreateAngleAttr(SUN_ANGLE_DEG)
    sun.CreateIntensityAttr(level * SUN_SHARE / math.sin(math.radians(light.sun_elevation_deg)))
    rot_z, rot_x = sun_rotation_deg(float(light.sun_elevation_deg), light.sun_azimuth_deg)
    xf = UsdGeom.Xformable(sun.GetPrim())
    xf.AddRotateZOp().Set(rot_z)  # the first op is the outer one: R = Rz Rx
    xf.AddRotateXOp().Set(rot_x)


def sun_rotation_deg(elevation_deg: float, azimuth_deg: float) -> tuple[float, float]:
    """The ``(rotateZ, rotateX)`` angles of the distant light, applied as ``Rz Rx``.

    A distant light shines along its own -z, so its +z must point at the sun. ``Rx`` by
    ``90 - elevation`` tips +z from straight up toward the south (-y), to the sun's
    elevation. ``Rz`` then turns it from the south to the sun's azimuth. Azimuth counts
    from north toward east, which is a negative turn about +z (up), so the angle is
    ``180 - azimuth``.
    """
    return 180.0 - azimuth_deg, 90.0 - elevation_deg


def build_scene(stage: Any, spec: SceneSpec, *, ground_path: str | None = None) -> dict[str, int]:
    """Write the scene under :data:`SCENE_ROOT`. Returns the number of prims by kind.

    ``ground_path`` names a ground prim that exists already (``isaac_plant`` makes one
    with its collider); the scene then gives it its look and makes no second ground.
    """
    from pxr import UsdGeom

    UsdGeom.Scope.Define(stage, SCENE_ROOT)
    if spec.place == "warehouse":
        _ground(stage, spec, _material(stage, "concrete"), "concrete", ground_path)
        _warehouse(stage, spec)
    else:
        _ground(stage, spec, _material(stage, "grass"), "grass", ground_path)
        if spec.place == "forest":
            _forest(stage, spec)
    _lights(stage, spec)
    return {
        "trees": len(spec.trees()),
        "racks": len(spec.racks()),
        "lamps": len(spec.lamps()),
    }
