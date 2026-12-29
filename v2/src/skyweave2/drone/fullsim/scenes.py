"""The scenes and the light of the full simulator ([X10]; decision SIM-D19).

Samuel's list (2026-12-21): a field, a forest, a very large indoor
warehouse, and light from dim indoor lamps to a bright sky.

A :class:`SceneSpec` is plain data: a place, a light and a seed. It fixes
every object's position, so two machines build the same scene, and
``scene_id()`` names it. ``isaac_world`` turns a spec into a USD stage.
Nothing here needs a renderer.

What the places are today: simple shapes with plain colours. A field is a
ground plane. A forest is that ground with trees (a trunk and a crown each)
around a clearing. A warehouse is a closed hall with rows of racks and a
grid of ceiling lamps. They give the right geometry, the right light level
and things that hide the target. They do not give the texture of real grass,
leaves or cardboard, so a detector's score in them says little yet
(finding SIM-F35).

Light levels are the usual orders of size for such places (textbook values,
Provisional): lux on a level surface.

Frames: positions are NED from home, metres, like the rest of the simulator.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass

import numpy as np

SCHEMA = "skyweave.fullsim.scene/1"
PLACES = ("field", "forest", "warehouse")
_STREAM = 0x5343454E


@dataclass(frozen=True, kw_only=True)
class Light:
    """One state of the light. ``sun_elevation_deg`` is ``None`` indoors and under a
    sky with no direct sun."""

    name: str
    indoor: bool
    illuminance_lux: float
    sun_elevation_deg: float | None = None
    sun_azimuth_deg: float = 180.0  # where the sun stands, degrees true

    def __post_init__(self) -> None:
        if not (math.isfinite(self.illuminance_lux) and self.illuminance_lux > 0.0):
            raise ValueError("illuminance_lux must be a finite number > 0")
        if self.sun_elevation_deg is not None and not 0.0 < self.sun_elevation_deg <= 90.0:
            raise ValueError("sun_elevation_deg must be inside (0, 90]")
        if self.indoor and self.sun_elevation_deg is not None:
            raise ValueError("an indoor light has no sun")


LIGHTS: dict[str, Light] = {
    light.name: light
    for light in (
        Light(name="indoor_dim", indoor=True, illuminance_lux=50.0),
        Light(name="indoor_work", indoor=True, illuminance_lux=200.0),
        Light(name="indoor_bright", indoor=True, illuminance_lux=750.0),
        Light(name="dusk", indoor=False, illuminance_lux=400.0),
        Light(name="overcast_dark", indoor=False, illuminance_lux=2_000.0),
        Light(name="overcast", indoor=False, illuminance_lux=15_000.0),
        Light(name="sun_low", indoor=False, illuminance_lux=25_000.0, sun_elevation_deg=12.0),
        Light(name="sun_high", indoor=False, illuminance_lux=100_000.0, sun_elevation_deg=60.0),
    )
}
"""From dim indoor lamps to a bright sky. ``sun_low`` puts the sun where a
camera that looks up and ahead can have it in view."""


@dataclass(frozen=True, kw_only=True)
class Tree:
    north_m: float
    east_m: float
    height_m: float
    crown_radius_m: float
    trunk_radius_m: float


@dataclass(frozen=True, kw_only=True)
class Box:
    """A box that stands on the floor: centre north and east, and its size."""

    north_m: float
    east_m: float
    size_n_m: float
    size_e_m: float
    height_m: float


@dataclass(frozen=True, kw_only=True)
class SceneSpec:
    place: str
    light: str
    seed: int
    # field and forest
    ground_half_m: float = 400.0
    clearing_radius_m: float = 25.0
    forest_half_m: float = 150.0
    trees_per_hectare: float = 150.0
    # warehouse: a hall of 160 m x 100 m x 18 m
    hall_n_m: float = 160.0
    hall_e_m: float = 100.0
    hall_height_m: float = 18.0
    rack_height_m: float = 9.0
    aisle_m: float = 10.0
    lamp_pitch_m: float = 12.0

    def __post_init__(self) -> None:
        if self.place not in PLACES:
            raise ValueError(f"place must be one of {PLACES}, got {self.place!r}")
        if self.light not in LIGHTS:
            raise ValueError(f"unknown light {self.light!r}; named: {sorted(LIGHTS)}")
        if LIGHTS[self.light].indoor != (self.place == "warehouse"):
            raise ValueError(f"light {self.light!r} does not belong to a {self.place}")
        if isinstance(self.seed, bool) or not isinstance(self.seed, int) or self.seed < 0:
            raise ValueError(f"seed must be an int >= 0, got {self.seed!r}")

    def to_obj(self) -> dict[str, object]:
        return {"schema": SCHEMA, **asdict(self)}

    def scene_id(self) -> str:
        """SHA-256 of the spec (CLAUDE.md determinism)."""
        text = json.dumps(self.to_obj(), sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(text.encode()).hexdigest()

    @property
    def light_state(self) -> Light:
        return LIGHTS[self.light]

    def _rng(self) -> np.random.Generator:
        return np.random.default_rng([self.seed, _STREAM])

    def trees(self) -> tuple[Tree, ...]:
        """The forest's trees: uniform over the square, none inside the clearing around
        home. Empty for the other places."""
        if self.place != "forest":
            return ()
        rng = self._rng()
        side = 2.0 * self.forest_half_m
        count = int(round(self.trees_per_hectare * side * side / 10_000.0))
        out = []
        for _ in range(count):
            half = self.forest_half_m
            north, east = (float(x) for x in rng.uniform(-half, half, 2))
            height = float(rng.uniform(8.0, 22.0))
            crown = float(rng.uniform(1.5, 4.0))
            trunk = float(rng.uniform(0.12, 0.35))
            if math.hypot(north, east) < self.clearing_radius_m + crown:
                continue  # every tree draws its numbers, so the others do not move
            out.append(
                Tree(north_m=north, east_m=east, height_m=height, crown_radius_m=crown,
                     trunk_radius_m=trunk)
            )  # fmt: skip
        return tuple(out)

    def racks(self) -> tuple[Box, ...]:
        """The warehouse's racks: long rows along north with aisles between them, and a
        free bay around home. Empty for the other places."""
        if self.place != "warehouse":
            return ()
        rng = self._rng()
        depth = 2.4
        out = []
        east = -self.hall_e_m / 2.0 + self.aisle_m
        while east < self.hall_e_m / 2.0 - self.aisle_m:
            height = float(self.rack_height_m * rng.uniform(0.7, 1.0))
            length = self.hall_n_m - 2.0 * self.aisle_m
            if abs(east) < self.aisle_m:  # the bay around home stays free
                east += depth + self.aisle_m
                continue
            out.append(
                Box(north_m=0.0, east_m=east, size_n_m=length, size_e_m=depth, height_m=height)
            )
            east += depth + self.aisle_m
        return tuple(out)

    def lamps(self) -> tuple[tuple[float, float], ...]:
        """North and east of each ceiling lamp of the warehouse."""
        if self.place != "warehouse":
            return ()
        n_count = max(1, int(self.hall_n_m // self.lamp_pitch_m))
        e_count = max(1, int(self.hall_e_m // self.lamp_pitch_m))
        norths = (np.arange(n_count) - (n_count - 1) / 2.0) * self.lamp_pitch_m
        easts = (np.arange(e_count) - (e_count - 1) / 2.0) * self.lamp_pitch_m
        return tuple((float(n), float(e)) for n in norths for e in easts)

    def sun_direction_ned(self) -> tuple[float, float, float] | None:
        """Unit vector from the scene toward the sun; ``None`` with no direct sun."""
        light = self.light_state
        if light.sun_elevation_deg is None:
            return None
        el, az = math.radians(light.sun_elevation_deg), math.radians(light.sun_azimuth_deg)
        return (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el))


def all_scenes(seed: int) -> tuple[SceneSpec, ...]:
    """Each place with each light that belongs to it, for one seed."""
    return tuple(
        SceneSpec(place=place, light=light.name, seed=seed)
        for place in PLACES
        for light in LIGHTS.values()
        if light.indoor == (place == "warehouse")
    )
