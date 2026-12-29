"""A :class:`scenes.SceneSpec` as USD prims ([X10]).

It uses only plain USD (``pxr``: UsdGeom, UsdLux, UsdShade, UsdPhysics), no
Isaac Sim module, so it can be checked wherever ``pxr`` is installed. First
rendered on 2026-12-28 (SIM-F42).

The world is ENU (x east, y north, z up), metres, as ``isaac_plant`` sets
the stage. Scene positions are NED from home, so north goes to +y and east
to +x.

Light. USD's light ``intensity`` is not lux, and the renderer gives 8-bit
pictures. One intensity for each lux cannot hold 50 lux and 100,000 lux: the
dim scenes came out black, and no gain after that brings them back (SIM-F42).
A real camera sets its exposure before the picture is cut to 8 bits. So all
lights of a scene are multiplied by one factor, :func:`exposure`, which is the
same as a change of exposure time. It keeps the ratio between the scene's
lights. ``sensor.SensorModel`` then makes the last correction. The two
exposure levels were set from the first renders on 2026-12-28 (SIM-F42).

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
from pathlib import Path
from typing import Any

import numpy as np

from skyweave2.drone.fullsim.scenes import Light, SceneSpec

SCENE_ROOT = "/World/scene"
INTENSITY_PER_LUX = 0.02
SUN_SHARE = 0.8
# The light that the camera is exposed for. The flight camera looks up: outdoors it sees
# the sky, indoors the roof, which only the light from the floor reaches. Provisional.
EXPOSED_SKY_LUX = 15_000.0
EXPOSED_INDOOR_LUX = 150_000.0
SUN_ANGLE_DEG = 0.53  # the sun's disc

# NVIDIA's free tree models and their heights in metres (SIM-F44). None is red in summer:
# the target is. Referenced, never copied into this repository: the licence bars it.
TREE_ASSETS: dict[str, float] = {
    "Yellow_Pine": 26.99,
    "Norway_Spruce": 17.71,
    "Sugar_Maple": 12.69,
    "Red_Maple": 10.15,
    "Scarlet_Oak": 12.41,
    "Lombardy_Poplar": 13.67,
    "Largetooth_Aspen": 7.89,
    "Red_Ash": 8.43,
}
TREE_SCALE = (0.4, 1.6)  # beyond this a leaf's size is not a leaf's
_TREE_STREAM = 0x54524545
SKY_PHOTOS = {"sun_high": "kloofendal_48d_partly_cloudy_4k.hdr"}
SKY_PHOTO_INTENSITY = 1000.0  # set from the first renders (SIM-F44)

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


def tree_kinds(spec: SceneSpec) -> list[tuple[str, float, float]]:
    """For each tree of ``spec``: which of :data:`TREE_ASSETS` stands there, the scale that
    gives it the tree's height, and its turn about the vertical in degrees. It draws from
    its own random stream, so the trees' places do not depend on it."""
    rng = np.random.default_rng([spec.seed, _TREE_STREAM])
    out = []
    for tree in spec.trees():
        fits = [
            (name, scale)
            for name, height in TREE_ASSETS.items()
            if TREE_SCALE[0] <= (scale := tree.height_m / height) <= TREE_SCALE[1]
        ]
        name, scale = fits[int(rng.integers(len(fits)))]
        out.append((name, scale, float(rng.uniform(0.0, 360.0))))
    return out


def _tree_assets(stage: Any, spec: SceneSpec, assets: Path) -> None:
    """NVIDIA's tree models at the trees' places, as instances. The plain shapes stay as
    colliders and are hidden. The models are not changed: their licence bars it."""
    from pxr import Gf, UsdGeom

    library = f"{SCENE_ROOT}/tree_library"
    stage.CreateClassPrim(library)  # a class prim is not drawn itself
    for name in TREE_ASSETS:
        source = assets / "Assets/Vegetation/Trees" / f"{name}.usd"
        if not source.is_file():
            raise FileNotFoundError(f"no tree model {source}")
        prim = stage.DefinePrim(f"{library}/{name}", "Xform")
        prim.GetReferences().AddReference(str(source))
    for i, (name, scale, turn_deg) in enumerate(tree_kinds(spec)):
        look = stage.DefinePrim(f"{SCENE_ROOT}/trees/t{i:04d}/look", "Xform")
        look.GetReferences().AddInternalReference(f"{library}/{name}")
        look.SetInstanceable(True)
        xf = UsdGeom.Xformable(look)
        xf.ClearXformOpOrder()
        xf.AddRotateZOp(opSuffix="turn").Set(turn_deg)
        xf.AddScaleOp(opSuffix="size").Set(Gf.Vec3f(0.01 * scale))  # the models are in cm


def _forest(stage: Any, spec: SceneSpec, assets: Path | None) -> None:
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
            if assets is not None:
                UsdGeom.Imageable(prim).MakeInvisible()
    if assets is not None:
        _tree_assets(stage, spec, assets)


def _ground_asset(stage: Any, ground: Any, assets: Path) -> None:
    """NVIDIA's leaf-covered ground on the ground prim."""
    from pxr import Gf, Sdf, UsdShade

    source = assets / "Natural/Leaves.mdl"
    if not source.is_file():
        raise FileNotFoundError(f"no ground material {source}")
    material = UsdShade.Material.Define(stage, f"{SCENE_ROOT}/looks/leaves")
    shader = UsdShade.Shader.Define(stage, f"{SCENE_ROOT}/looks/leaves/surface")
    shader.SetSourceAsset(Sdf.AssetPath(str(source)), "mdl")
    shader.SetSourceAssetSubIdentifier("Leaves", "mdl")
    shader.CreateInput("project_uvw", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("world_or_object", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("texture_scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(0.25, 0.25))
    material.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
    UsdShade.MaterialBindingAPI.Apply(ground).Bind(material)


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


def exposure(light: Light) -> float:
    """The factor on every light of the scene that stands for the camera's exposure."""
    if light.indoor:
        return EXPOSED_INDOOR_LUX / light.illuminance_lux
    sky_share = 1.0 if light.sun_elevation_deg is None else 1.0 - SUN_SHARE
    return EXPOSED_SKY_LUX / (sky_share * light.illuminance_lux)


def _lights(stage: Any, spec: SceneSpec, assets: Path | None) -> None:
    from pxr import Gf, Sdf, UsdGeom, UsdLux

    light = spec.light_state
    level = light.illuminance_lux * INTENSITY_PER_LUX * exposure(light)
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
    if assets is not None and spec.light in SKY_PHOTOS:
        # The photograph has its own sun, at its own place, so no second one is added.
        source = assets / "Skies" / SKY_PHOTOS[spec.light]
        if not source.is_file():
            raise FileNotFoundError(f"no sky picture {source}")
        dome.CreateTextureFileAttr(Sdf.AssetPath(str(source)))
        dome.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
        dome.CreateIntensityAttr(SKY_PHOTO_INTENSITY)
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


def build_scene(
    stage: Any,
    spec: SceneSpec,
    *,
    ground_path: str | None = None,
    assets: Path | None = None,
) -> dict[str, int]:
    """Write the scene under :data:`SCENE_ROOT`. Returns the number of prims by kind.

    ``ground_path`` names a ground prim that exists already (``isaac_plant`` makes one
    with its collider); the scene then gives it its look and makes no second ground.
    ``assets`` is the folder of ``v2/docker/isaac/fetch-assets.sh``. With it the forest gets
    NVIDIA's tree models and ground, and a bright sky gets a photograph. Without it every
    place is plain shapes in plain colours.
    """
    from pxr import UsdGeom

    UsdGeom.Scope.Define(stage, SCENE_ROOT)
    if spec.place == "warehouse":
        _ground(stage, spec, _material(stage, "concrete"), "concrete", ground_path)
        _warehouse(stage, spec)
    else:
        _ground(stage, spec, _material(stage, "grass"), "grass", ground_path)
        if spec.place == "forest":
            _forest(stage, spec, assets)
            if assets is not None:
                ground = stage.GetPrimAtPath(ground_path or f"{SCENE_ROOT}/ground")
                _ground_asset(stage, ground, assets)
    _lights(stage, spec, assets)
    return {
        "trees": len(spec.trees()),
        "racks": len(spec.racks()),
        "lamps": len(spec.lamps()),
    }
