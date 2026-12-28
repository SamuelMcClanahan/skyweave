"""X series, fast tier: the vehicle of SIM-D18, the balloon, the camera's sensor step
and the scenes (fullsim/README.md [X8]-[X10]; decisions SIM-D17 to SIM-D19).

No SITL and no GPU here. Nothing in this file shows that Isaac Sim runs.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from skyweave2.drone.fullsim.balloon import BalloonModel, ReferenceBalloon
from skyweave2.drone.fullsim.bridge import Simulator
from skyweave2.drone.fullsim.forces import GRAVITY_MSS, ForceModel
from skyweave2.drone.fullsim.model import load_model
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.fullsim.scene_usd import (
    EXPOSED_INDOOR_LUX,
    EXPOSED_SKY_LUX,
    SUN_SHARE,
    TREE_ASSETS,
    TREE_SCALE,
    exposure,
    sun_rotation_deg,
    tree_kinds,
)
from skyweave2.drone.fullsim.scenes import LIGHTS, PLACES, SceneSpec, all_scenes
from skyweave2.drone.fullsim.sensor import SensorModel, frame_every_steps
from skyweave2.drone.fullsim.world import ReferenceBalloonBody, World, sim_camera, truth_box
from skyweave2.drone.harness.targets import FreeBalloon

TMOTOR = load_model("cone_x_tmotor")
RHO = 1.225
TABLE_CSV = Path(__file__).resolve().parents[2] / "configs" / "tmotor_v2207_v2_kv1750_6s.csv"


def _t5143s() -> np.ndarray:
    lines = [x for x in TABLE_CSV.read_text().splitlines() if x.startswith("T5143S,")]
    return np.array([[float(v) for v in x.split(",")[1:]] for x in lines])


# -- the vehicle with T-Motor's table (SIM-D17, SIM-D18, SIM-F34) ------------------


def test_sim_d18_the_tmotor_vehicle_loads_and_claims_nothing_measured() -> None:
    assert TMOTOR.name == "cone_x_tmotor" and TMOTOR.mass_kg == 0.734
    assert set(TMOTOR.labels.values()) <= {"Provisional", "Chosen"}
    # The CAD inertia of V-F6 scaled by 0.734 / 0.527 (hand: 2.24e-3 x 1.3928 = 3.12e-3).
    assert np.allclose(np.diag(TMOTOR.inertia_kg_m2), (3.12e-3, 3.09e-3, 2.77e-3), atol=1e-5)
    # The first vehicle file is not touched: it is the one that flew on the reference plant.
    assert load_model("cone_x").mass_kg == 0.64


def test_sim_f34_the_motor_table_gives_tmotors_rows_back() -> None:
    """SIM-F30, SIM-F34: for each of T-Motor's eleven T5143S rows, the model's steady
    rotor speed at that row's throttle and voltage is within 2 % of the row's RPM, and
    its thrust within 5 % of the row's thrust. (The largest errors, 1.7 % and 4.5 %, are
    at the 50 % row: the force model scales speed in a straight line with voltage, and the
    rows lie at 22.5 to 23.8 V around the table's 23.1 V.) Discrimination: the first
    vehicle file's placeholder table is far off (its full speed is 2088 rad/s, T-Motor's
    is 3255)."""
    table = TMOTOR.motor_table
    rows = _t5143s()
    for throttle_pct, thrust_g, volts, _amps, rpm, _watts, _eff in rows:
        speed = np.interp(throttle_pct / 100.0, table[:, 0], table[:, 1])
        speed *= volts / TMOTOR.ref_voltage_v
        assert speed == pytest.approx(rpm * 2.0 * math.pi / 60.0, rel=0.02)
        thrust = np.interp(speed, table[:, 1], table[:, 2])
        assert thrust == pytest.approx(thrust_g * 9.80665e-3, rel=0.05)
    assert load_model("cone_x").motor_table[-1, 1] == pytest.approx(2087.7)
    assert (TMOTOR.cmd_min, TMOTOR.cmd_max) == (0.0, 1.0)


def test_sim_f34_torque_and_battery_current_agree_with_two_sources() -> None:
    """SIM-F34: the table's torque is 0.012 m x its thrust (published thrust-stand tests
    of this propeller give 0.0111 to 0.0129 m). With the drive efficiency of the file,
    0.77, the electrical power of one motor at T-Motor's 100 % row (31,085 RPM) is then
    within 3 % of T-Motor's 767.6 W, and at the 50 % row within 3 % of its 161.4 W. So
    the model's battery current is the maker's."""
    table = TMOTOR.motor_table
    assert np.allclose(table[1:, 3] / table[1:, 2], 0.012, rtol=2e-3)
    assert TMOTOR.drive_efficiency == 0.77
    for rpm, watts in ((31085.0, 767.59), (18740.0, 161.38)):
        speed = rpm * 2.0 * math.pi / 60.0
        torque = np.interp(speed, table[:, 1], table[:, 3])
        assert torque * speed / TMOTOR.drive_efficiency == pytest.approx(watts, rel=0.03)
    assert (TMOTOR.motor_tau_up_s, TMOTOR.inflow_gain, TMOTOR.rotor_drag_coef) == (
        0.039, 0.64, 6.5e-5,
    )  # fmt: skip


def _steady(pwm: float, model=TMOTOR) -> ForceModel:
    forces = ForceModel(model)
    for _ in range(1200):  # 1 s at rest in still air: the motors and the battery settle
        forces.step(np.full(4, pwm), np.zeros(3), np.eye(3), np.zeros(3), np.zeros(3), 1 / 1200)
    return forces


def test_sim_d18_thrust_to_weight_and_hover_point() -> None:
    """SIM-D18: 0.734 kg. At full command with a full battery the four motors give 7.8
    times the weight. That is below the table's 8.2, because the battery model sags from
    25.2 V to 21.9 V at the 126 A of that load (its 25 mOhm is an assumption, SIM-D3;
    T-Motor's rows are at 22.5 V). The command that carries the weight is 24 % of the
    range (PWM 1240) with a full battery, at 5 A for the four motors."""
    weight = TMOTOR.mass_kg * GRAVITY_MSS
    full = _steady(2000.0)
    thrust = np.interp(full.rotor_speed, TMOTOR.motor_table[:, 1], TMOTOR.motor_table[:, 2])
    assert thrust.sum() / weight == pytest.approx(7.8, abs=0.1)
    assert full.voltage == pytest.approx(21.9, abs=0.1)
    assert full.current == pytest.approx(126.0, abs=3.0)
    lo, hi = 1000.0, 2000.0
    for _ in range(20):
        mid = 0.5 * (lo + hi)
        f = _steady(mid)
        lift = np.interp(f.rotor_speed, TMOTOR.motor_table[:, 1], TMOTOR.motor_table[:, 2]).sum()
        lo, hi = (mid, hi) if lift < weight else (lo, mid)
    assert 0.5 * (lo + hi) == pytest.approx(1240.0, abs=5.0)
    assert _steady(1240.0).current == pytest.approx(5.05, abs=0.2)


# -- the balloon ([X8]) ------------------------------------------------------------


def test_x8_balloon_end_speed_and_body_mass() -> None:
    """[X8], hand numbers: d 0.28 m gives A 0.061575 m^2 and V 0.011494 m^3;
    0.5 rho Cd A = 0.017726; 0.09 N of lift then gives 2.2533 m/s. The engine's mass is
    5 g + 0.5 x 1.225 x V = 12.04 g. At the end speed in a wind the load is zero. The
    same numbers as the harness's FreeBalloon."""
    b = BalloonModel()
    assert b.drag_factor(RHO) == pytest.approx(0.017726, abs=1e-6)
    assert b.rise_mps(RHO) == pytest.approx(2.2533, abs=1e-4)
    assert b.body_mass_kg(RHO) == pytest.approx(0.012040, abs=1e-6)
    wind = np.array([3.0, -1.0, 0.0])
    end = wind + np.array([0.0, 0.0, -b.rise_mps(RHO)])
    assert np.allclose(b.force_ned(end, wind, RHO), 0.0, atol=1e-12)
    harness = FreeBalloon(release_ned=(0.0, 0.0, -5.0), wind_ned=tuple(wind))
    assert np.allclose(harness.end_velocity_ned, end, atol=1e-9)
    assert BalloonModel(net_lift_n=-0.02).rise_mps(RHO) == pytest.approx(-1.0622, abs=1e-4)
    with pytest.raises(ValueError, match="diameter_m"):
        BalloonModel(diameter_m=0.0)


def test_x8_reference_balloon_follows_the_exact_start_in_still_air() -> None:
    """[X8]: from rest in still air, quadratic drag with a constant lift has the exact
    answer v(t) = v_end tanh(t / T), T = m / (k v_end) = 0.012040 / (0.017726 x 2.2533)
    = 0.3014 s. The integrator at 1200 steps per second is within 0.5 % of it at 0.3 s
    and at 1 s, and its height is the integral, T v_end ln cosh(t / T)."""
    model = BalloonModel()
    v_end, t_c = model.rise_mps(RHO), 0.3014
    b = ReferenceBalloon(model, pos_ned=(0.0, 0.0, -2.0))
    still = np.zeros(3)
    for step in range(1, 1201):
        b.step(still, 1 / 1200)
        if step in (360, 1200):
            t = step / 1200
            assert -b.vel_ned[2] == pytest.approx(v_end * math.tanh(t / t_c), rel=5e-3)
            height = t_c * v_end * math.log(math.cosh(t / t_c))
            assert -b.pos_ned[2] - 2.0 == pytest.approx(height, rel=5e-3)
    assert np.allclose(b.vel_ned[:2], 0.0)


def test_x8_reference_balloon_takes_the_wind_and_stops_at_the_ground() -> None:
    model = BalloonModel()
    wind = np.array([3.0, -1.0, 0.0])
    b = ReferenceBalloon(model, pos_ned=(0.0, 0.0, -2.0))
    for _ in range(6000):  # 5 s
        b.step(wind, 1 / 1200)
    assert np.allclose(b.vel_ned, wind + [0.0, 0.0, -model.rise_mps(RHO)], atol=1e-3)
    heavy = ReferenceBalloon(BalloonModel(net_lift_n=-0.02), pos_ned=(0.0, 0.0, -1.0))
    for _ in range(6000):
        heavy.step(np.zeros(3), 1 / 1200)
    assert heavy.pos_ned[2] == 0.0 and np.all(heavy.vel_ned == 0.0)
    heavy.reset()
    assert heavy.pos_ned[2] == -1.0


# -- the sensor step ([X9]) --------------------------------------------------------


def test_x9_one_frame_each_15_physics_steps() -> None:
    assert frame_every_steps(1200) == 15
    assert frame_every_steps(1200, fps=60.0) == 20
    with pytest.raises(ValueError, match="not a whole multiple"):
        frame_every_steps(1000)


def test_x9_noise_is_three_counts_and_repeats_for_a_frame() -> None:
    """[X9], SIM-F25 (5): about 3 counts of 255 on grey. The same seed and frame give the
    same picture; another frame gives another. Values end at 0 and 255."""
    sensor = SensorModel(auto_exposure=False)
    grey = np.full((120, 160, 3), 120.0)
    out, gain = sensor.apply(grey, seed=7, frame=3)
    assert out.dtype == np.uint8 and out.shape == grey.shape and gain == 1.0
    assert float(out.std()) == pytest.approx(3.0, abs=0.1)
    assert float(out.mean()) == pytest.approx(120.0, abs=0.1)
    assert np.array_equal(out, sensor.apply(grey, seed=7, frame=3)[0])
    assert not np.array_equal(out, sensor.apply(grey, seed=7, frame=4)[0])
    assert not np.array_equal(out, sensor.apply(grey, seed=8, frame=3)[0])
    black, _ = sensor.apply(np.zeros((120, 160, 3)), seed=7, frame=0)
    assert black.min() == 0 and 0.3 < float((black == 0).mean()) < 0.7  # cut at 0
    assert float(black.std()) < 1.8
    white, _ = sensor.apply(np.full((40, 40, 3), 255.0), seed=7, frame=0)
    assert white.max() == 255
    with pytest.raises(ValueError, match="height, width, 3"):
        sensor.apply(np.zeros((4, 4)), seed=0, frame=0)


def test_x9_auto_exposure_holds_the_mean_inside_its_gain_range() -> None:
    """[X9], SIM-F25 (4): the mean level goes to 98 of 255. A scene 100 times too dark
    for the largest gain stays dark; that is what a real camera does in the dim hall."""
    sensor = SensorModel()
    rng = np.random.default_rng(1)
    for mean in (20.0, 98.0, 200.0):
        scene = np.clip(rng.normal(mean, 0.15 * mean, (90, 120, 3)), 0, 255)
        out, gain = sensor.apply(scene, seed=1, frame=0)
        assert gain == pytest.approx(98.0 / scene.mean(), rel=1e-6)
        assert float(out.mean()) == pytest.approx(98.0, abs=1.5)
    dark = np.full((30, 40, 3), 0.05)
    out, gain = sensor.apply(dark, seed=1, frame=0)
    assert gain == 16.0 and float(out.mean()) < 3.0
    assert SensorModel(auto_exposure=False).gain_for(dark) == 1.0
    with pytest.raises(ValueError, match="gain_range"):
        SensorModel(gain_range=(2.0, 1.0))


# -- the scenes ([X10], SIM-D19) ---------------------------------------------------


def test_sim_d19_the_scene_list_is_samuels() -> None:
    """SIM-D19: a field, a forest, a very large warehouse; light from dim indoor lamps to
    a bright sky. Three indoor lights for the warehouse and five outdoor ones for each of
    the two outdoor places: 13 scenes for a seed, each with its own ID."""
    assert PLACES == ("field", "forest", "warehouse")
    lux = sorted(light.illuminance_lux for light in LIGHTS.values())
    assert (lux[0], lux[-1]) == (50.0, 100_000.0)
    scenes = all_scenes(seed=3)
    assert len(scenes) == 13 and len({s.scene_id() for s in scenes}) == 13
    assert [s.place for s in scenes].count("warehouse") == 3
    assert all(s.light_state.indoor == (s.place == "warehouse") for s in scenes)
    assert scenes[0].scene_id() == all_scenes(seed=3)[0].scene_id()
    assert scenes[0].scene_id() != all_scenes(seed=4)[0].scene_id()
    with pytest.raises(ValueError, match="does not belong"):
        SceneSpec(place="warehouse", light="sun_high", seed=0)
    with pytest.raises(ValueError, match="place must be"):
        SceneSpec(place="desert", light="sun_high", seed=0)
    with pytest.raises(ValueError, match="unknown light"):
        SceneSpec(place="field", light="moon", seed=0)


def test_x10_forest_trees_repeat_for_a_seed_and_leave_the_clearing_free() -> None:
    """[X10]: 150 trees per hectare over 9 hectares is 1350 draws; those whose crown
    would reach into the 25 m clearing around home are left out (about 2.5 % of them).
    A tree's place does not depend on which others were left out."""
    forest = SceneSpec(place="forest", light="overcast", seed=5)
    trees = forest.trees()
    assert 1290 <= len(trees) <= 1340
    assert trees == SceneSpec(place="forest", light="sun_low", seed=5).trees()
    assert trees != SceneSpec(place="forest", light="overcast", seed=6).trees()
    for t in trees:
        assert math.hypot(t.north_m, t.east_m) >= 25.0 + t.crown_radius_m
        assert abs(t.north_m) <= 150.0 and abs(t.east_m) <= 150.0 and 8.0 <= t.height_m <= 22.0
    wide = SceneSpec(place="forest", light="overcast", seed=5, clearing_radius_m=60.0).trees()
    assert len(wide) < len(trees) and set(wide) <= set(trees)
    assert SceneSpec(place="field", light="overcast", seed=5).trees() == ()


def test_x10_warehouse_is_very_large_with_racks_lamps_and_a_free_bay() -> None:
    """[X10]: a hall of 160 m x 100 m x 18 m. Racks stand in rows along north, inside the
    walls and below the roof, with the bay around home free (10 m aisles: five rows).
    Lamps: a 12 m grid, 13 x 8."""
    hall = SceneSpec(place="warehouse", light="indoor_dim", seed=2)
    racks = hall.racks()
    assert len(racks) == 5
    for r in racks:
        assert abs(r.east_m) >= hall.aisle_m and abs(r.east_m) + r.size_e_m / 2 < hall.hall_e_m / 2
        assert r.size_n_m < hall.hall_n_m and 0.0 < r.height_m <= hall.rack_height_m
    assert racks == SceneSpec(place="warehouse", light="indoor_bright", seed=2).racks()
    lamps = hall.lamps()
    assert len(lamps) == 13 * 8
    assert max(abs(n) for n, _ in lamps) < 80.0 and max(abs(e) for _, e in lamps) < 50.0
    assert hall.sun_direction_ned() is None
    assert SceneSpec(place="field", light="overcast", seed=2).racks() == ()


def test_x10_the_sun_stands_where_the_light_says() -> None:
    low = SceneSpec(place="field", light="sun_low", seed=0).sun_direction_ned()
    assert low is not None and np.linalg.norm(low) == pytest.approx(1.0)
    assert math.degrees(math.asin(-low[2])) == pytest.approx(12.0)  # up is -D
    assert low[0] < 0.0 and abs(low[1]) < 1e-9  # azimuth 180: the sun stands in the south
    assert SceneSpec(place="field", light="overcast", seed=0).sun_direction_ned() is None


@pytest.mark.parametrize(("elevation", "azimuth"), [(12.0, 180.0), (60.0, 180.0), (30.0, 90.0),
                                                    (45.0, 0.0), (20.0, 250.0)])  # fmt: skip
def test_x10_the_distant_light_points_its_back_at_the_sun(elevation: float, azimuth: float) -> None:
    """[X10]: a USD distant light shines along its own -z. With the two angles applied
    as Rz Rx, its +z is the direction to the sun in the ENU world: east cos(el) sin(az),
    north cos(el) cos(az), up sin(el). The matrices are written out here; no USD."""
    rot_z, rot_x = (math.radians(a) for a in sun_rotation_deg(elevation, azimuth))
    r_x = np.array([[1, 0, 0], [0, math.cos(rot_x), -math.sin(rot_x)],
                    [0, math.sin(rot_x), math.cos(rot_x)]])  # fmt: skip
    r_z = np.array([[math.cos(rot_z), -math.sin(rot_z), 0],
                    [math.sin(rot_z), math.cos(rot_z), 0], [0, 0, 1]])  # fmt: skip
    plus_z = r_z @ r_x @ np.array([0.0, 0.0, 1.0])
    el, az = math.radians(elevation), math.radians(azimuth)
    to_sun_enu = (math.cos(el) * math.sin(az), math.cos(el) * math.cos(az), math.sin(el))
    assert np.allclose(plus_z, to_sun_enu, atol=1e-12)


# -- the stepped world ([X11]) -----------------------------------------------------


def _world(**kw) -> World:
    sim = Simulator(TMOTOR, ReferencePlant(TMOTOR))
    return World(sim, **kw)


def test_sim_d19_the_simulators_camera_has_the_measured_lens() -> None:
    cam = sim_camera()
    assert (cam.lens, cam.mount, cam.f_px, cam.cx, cam.cy) == (
        "cal_20261221", "cone_up", 1379.2, 1021.0, 627.6,
    )  # fmt: skip
    assert cam.dist == (-0.0218, -0.0360, 0.0, -0.0002, 0.0889) and cam.distorted


def test_x11_truth_box_of_a_balloon_straight_above() -> None:
    """[X11]: the camera of the cone looks up. A 0.28 m balloon 10 m straight above a
    level vehicle lies on the optical axis: its centre is the principal point (1021.0,
    627.6), where the lens does not move it, and its box is 1379.2 x 0.28 / 10 = 38.62 px
    (the distortion changes that by less than 0.01 px there). 2 m to the east at that
    height it is 1379.2 x 2 / 10 = 275.8 px from the centre before distortion, and still
    in view. Below the vehicle it is behind the camera."""
    cam = sim_camera()
    level = np.eye(3)
    box = truth_box(cam, np.zeros(3), level, np.array([0.0, 0.0, -10.0]), 0.28)
    assert box is not None and box.in_view
    assert box.centre_px == pytest.approx((1021.0, 627.6), abs=1e-9)
    assert box.size_px == pytest.approx((38.62, 38.62), abs=0.01)
    assert (box.depth_m, box.range_m) == (10.0, 10.0)
    east = truth_box(cam, np.zeros(3), level, np.array([0.0, 2.0, -10.0]), 0.28)
    assert east is not None and east.in_view
    offset = math.hypot(east.centre_px[0] - 1021.0, east.centre_px[1] - 627.6)
    assert offset == pytest.approx(275.8, abs=1.0) and offset < 275.84  # barrel: pulled in
    assert east.range_m == pytest.approx(math.hypot(10.0, 2.0))
    assert truth_box(cam, np.zeros(3), level, np.array([0.0, 0.0, 3.0]), 0.28) is None
    # The camera's own place counts: 0.5 m nearer, the box is larger.
    near = truth_box(cam, np.array([0.0, 0.0, -0.5]), level, np.array([0.0, 0.0, -10.0]), 0.28)
    assert near is not None and near.size_px[0] == pytest.approx(1379.2 * 0.28 / 9.5, abs=0.01)


def test_x11_one_frame_each_15_steps_and_the_balloon_rises_in_them() -> None:
    """[X11]: 1200 steps give 80 frames. The vehicle stands on the ground (motors at
    PWM 1000); the balloon, let go 4 m above it in still air, rises at its 2.25 m/s, so
    after 1 s it is 4 + 0.3014 x 2.2533 x ln cosh(1 / 0.3014) = 5.78 m up and its box has
    shrunk from 96 px to 66.8 px. No renderer: a frame has the truth and no picture."""
    balloon = ReferenceBalloonBody(BalloonModel(), pos_ned=(0.0, 0.0, -4.0))
    world = _world(balloon=balloon)
    frames = []
    for _ in range(1200):
        _sample, frame = world.step([1000] * 4)
        if frame is not None:
            frames.append(frame)
    assert len(frames) == 80 and [f.index for f in frames] == list(range(80))
    assert [f.step for f in frames[:3]] == [15, 30, 45] and frames[0].t_s == 15 / 1200
    assert all(f.image is None and f.truth is not None for f in frames)
    sizes = [f.truth.size_px[0] for f in frames]
    assert all(a > b for a, b in zip(sizes, sizes[1:], strict=False))
    height = 4.0 + 0.3014 * 2.2533 * math.log(math.cosh(1.0 / 0.3014))
    assert frames[-1].truth.depth_m == pytest.approx(height, abs=0.02)
    assert sizes[-1] == pytest.approx(1379.2 * 0.28 / height, abs=0.3)
    world.reset()
    assert world.frames == 0 and balloon.position_ned()[2] == -4.0


def test_x11_a_renderer_gives_each_frame_a_picture_through_the_sensor_step() -> None:
    """[X11]: with a renderer attached, a frame carries the sensor's picture, its gain
    and the render's mean level. A grey render of level 49 gets gain 2 (to 98). The
    renderer is asked once for a frame and not on the steps between."""
    calls = []

    def render() -> np.ndarray:
        calls.append(1)
        rgba = np.full((12, 16, 4), 49, dtype=np.uint8)
        rgba[..., 3] = 255  # a renderer's alpha channel; it must not count
        return rgba

    world = _world(render=render, seed=4)
    frames = [f for _ in range(45) if (f := world.step([1000] * 4)[1]) is not None]
    assert len(frames) == 3 and len(calls) == 3
    first = frames[0]
    assert first.truth is None  # no balloon in this world
    assert first.image is not None and first.image.shape == (12, 16, 3)
    assert first.gain == pytest.approx(2.0) and first.raw_mean == 49.0
    assert float(first.image.mean()) == pytest.approx(98.0, abs=1.5)
    assert not np.array_equal(first.image, frames[1].image)  # each frame its own noise


def test_x11_red_centre_finds_the_balloon_at_the_truth_box() -> None:
    """[X11]: the smoke run's check. A red disc drawn at the truth box's place and size is
    found at the truth box's centre within a tenth of a pixel; sensor noise and gain do not
    move it by more than half a pixel; a picture with no red gives None."""
    from skyweave2.drone.fullsim.world import red_centre

    camera = sim_camera()
    box = truth_box(camera, np.zeros(3), np.eye(3), np.array([1.0, 0.0, -6.0]), 0.28)
    assert box is not None and box.in_view
    v, u = np.mgrid[0 : camera.height, 0 : camera.width]
    disc = (u - box.centre_px[0]) ** 2 + (v - box.centre_px[1]) ** 2 <= (box.size_px[0] / 2) ** 2
    image = np.full((camera.height, camera.width, 3), 90, dtype=np.uint8)
    image[disc] = (200, 20, 20)
    seen = red_centre(image)
    assert seen is not None
    assert math.hypot(seen[0] - box.centre_px[0], seen[1] - box.centre_px[1]) < 0.1
    assert seen[2] == int(disc.sum())
    noisy, _gain = SensorModel().apply(image, seed=3, frame=0)
    seen_noisy = red_centre(noisy)
    assert seen_noisy is not None
    assert math.hypot(seen_noisy[0] - box.centre_px[0], seen_noisy[1] - box.centre_px[1]) < 0.5
    assert red_centre(np.full((camera.height, camera.width, 3), 90, dtype=np.uint8)) is None


def test_x11_isaac_world_loads_without_isaac_sim_and_the_command_is_there() -> None:
    """The Isaac side imports Isaac Sim only inside its functions, and nothing but numpy and
    PyYAML outside them, so it loads under Isaac Sim's own Python (README, "GPU day"). The
    command line knows ``isaac-smoke`` and refuses it without ``--out``. Nothing here runs
    Isaac Sim (its own runs are in SIM-F41 to SIM-F45)."""
    import skyweave2.drone.fullsim.isaac_world as isaac_world
    from skyweave2.drone.fullsim.__main__ import main

    assert isaac_world.BALLOON_PATH == "/World/balloon"
    with pytest.raises(SystemExit, match="--out"):
        main(["isaac-smoke", "--seed", "1", "--vehicle", "cone_x_tmotor"])


class DiscRenderer:
    """The renderer's place in a test: a grey picture with the balloon as a red disc.

    ``offset_px`` moves the disc away from where the lens model puts it (a wrong mount or
    lens does that); ``draw`` False leaves the balloon out (a camera that looks the wrong
    way)."""

    def __init__(self, offset_px: float = 0.0, draw: bool = True) -> None:
        self.offset_px, self.draw = offset_px, draw
        self.world: World | None = None

    def __call__(self) -> np.ndarray:
        world = self.world
        assert world is not None and world.balloon is not None
        camera, state = world.camera, world.sim.state
        image = np.full((camera.height, camera.width, 3), 90, dtype=np.uint8)
        from skyweave2.drone.fullsim.frames import quat_to_rot

        box = truth_box(camera, state.pos_ned, quat_to_rot(state.quat),
                        world.balloon.position_ned(), world.balloon.model.diameter_m)
        if self.draw and box is not None:
            v, u = np.ogrid[0 : camera.height, 0 : camera.width]
            centre_u = box.centre_px[0] + self.offset_px
            disc = (u - centre_u) ** 2 + (v - box.centre_px[1]) ** 2 <= (box.size_px[0] / 2) ** 2
            image[disc] = (200, 20, 20)
        return image


def _smoke_world(renderer: DiscRenderer, pos_ned: tuple[float, float, float]) -> World:
    balloon = ReferenceBalloonBody(BalloonModel(), pos_ned=pos_ned)
    world = _world(balloon=balloon, render=renderer, seed=1)
    renderer.world = world
    return world


@pytest.mark.parametrize("offset_px, draw, pos_ned, status, said", [
    (0.0, True, (1.0, 0.0, -6.0), 0, ""),
    (40.0, True, (1.0, 0.0, -6.0), 1, "median 40.0 px, limit 3"),
    (0.0, False, (1.0, 0.0, -6.0), 1, "the balloon was found in 0 of the 8 frames"),
    (0.0, True, (30.0, 0.0, -1.0), 1, "the balloon is in view in no frame: nothing was checked"),
])  # fmt: skip
def test_x11_the_smoke_command_fails_when_its_check_fails(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str],
        offset_px: float, draw: bool, pos_ned: tuple[float, float, float], status: int,
        said: str) -> None:
    """[X11]: ``isaac-smoke`` ends with status 0 only when the balloon is found at the
    truth box. A disc 40 px off, no disc, and a balloon that is never in view (30 m to the
    side of a camera that looks up) each end it with status 1 and a FAIL line.
    Isaac Sim's part is replaced at its boundary: the world runs on the reference plant
    and a test renderer draws the pictures; the command, the run, the report and the
    verdict are the real ones."""
    import json

    import skyweave2.drone.fullsim.isaac_plant as isaac_plant
    import skyweave2.drone.fullsim.isaac_world as isaac_world
    from skyweave2.drone.fullsim.__main__ import main

    monkeypatch.setattr(isaac_plant, "start_app", lambda **_kw: None)
    monkeypatch.setattr(
        isaac_world, "build_world",
        lambda *_a, **_kw: _smoke_world(DiscRenderer(offset_px, draw), pos_ned),
    )  # fmt: skip
    code = main(["isaac-smoke", "--seed", "1", "--vehicle", "cone_x_tmotor",
                 "--out", str(tmp_path), "--seconds", "0.1"])  # fmt: skip
    out = capsys.readouterr()
    report = json.loads((tmp_path / "report.json").read_text())
    assert code == status and report["passed"] is (status == 0)
    assert report["frames_expected"] == 8 and len(report["frames"]) == 8
    if status == 0:
        assert report["problems"] == [] and "FAIL" not in out.err
        assert report["frames_with_balloon_seen"] == 8
        assert report["red_minus_truth_px_max"] < 0.5
        assert len(report["pictures"]) == 3 and (tmp_path / report["pictures"][0]).exists()
    else:
        assert any(said in p for p in report["problems"]) and "FAIL: " in out.err
        assert said in out.err


def test_x11_the_smoke_verdict_counts_frames_and_pictures() -> None:
    """[X11]: ``judge`` on rows as the run writes them: too few frames, a frame with no
    picture, and one bad frame among good ones (worst-frame limit of 10 px)."""
    from skyweave2.drone.fullsim.isaac_world import judge

    def row(error: float | None, picture: bool = True) -> dict:
        return {"has_picture": picture, "balloon": {"in_view": True},
                "red_minus_truth_px": error}

    good = [row(1.0) for _ in range(40)]
    assert judge(good, 40) == []
    assert judge(good, 160) == ["40 frames, 160 expected"]
    assert judge(good[:39] + [row(None, picture=False)], 40) == ["1 frames have no picture"]
    assert judge(good[:39] + [row(25.0)], 40) == [
        "red balloon to truth box: worst frame 25.0 px, limit 10"]
    # Two misses in 40 is the 5 % that is let through; three is not.
    assert judge(good[:38] + [row(None), row(None)], 40) == []
    assert judge(good[:37] + [row(None)] * 3, 40) == [
        "the balloon was found in 37 of the 40 frames where the truth box has it in view"]
    assert judge([], 0) == ["the balloon is in view in no frame: nothing was checked"]


def wheel_holds_the_data_files(builder: str, work: Path) -> str:
    """Build a wheel of this project with the Python ``builder`` (it needs setuptools),
    unpack it, and load the vehicle from the unpacked copy with this Python. Returns
    where ``skyweave2`` was imported from."""
    import os
    import shutil
    import subprocess
    import sys
    import zipfile

    root = Path(__file__).resolve().parents[2]
    project = work / "project"
    (project / "src").mkdir(parents=True)
    for name in ("pyproject.toml", "README.md"):
        shutil.copy(root / name, project / name)
    shutil.copytree(root / "src" / "skyweave2", project / "src" / "skyweave2",
                    ignore=shutil.ignore_patterns("__pycache__"))
    dist = work / "dist"
    dist.mkdir()
    build = "import sys; from setuptools import build_meta; build_meta.build_wheel(sys.argv[1])"
    subprocess.run([builder, "-c", build, str(dist)], cwd=project, check=True,
                   capture_output=True, timeout=300)
    (wheel,) = dist.glob("*.whl")
    site = work / "site"
    with zipfile.ZipFile(wheel) as archive:
        names = set(archive.namelist())
        archive.extractall(site)
    for name in ("fullsim/vehicles/cone_x.yaml", "fullsim/vehicles/cone_x_tmotor.yaml",
                 "fullsim/vehicles/sim_params_copter_4_7_0.txt", "harness/frames/cone_x.json"):
        assert f"skyweave2/drone/{name}" in names, name
    use = (
        "import skyweave2\n"
        "from skyweave2.drone.fullsim.model import SIM_PARAMS_FILE, load_model\n"
        "from skyweave2.drone.harness.environment import FRAMES_DIR\n"
        "model = load_model('cone_x_tmotor')\n"
        "assert (model.name, model.mass_kg) == ('cone_x_tmotor', 0.734)\n"
        "assert load_model('cone_x').name == 'cone_x'\n"
        "assert SIM_PARAMS_FILE.is_file() and (FRAMES_DIR / 'cone_x.json').is_file()\n"
        "print(skyweave2.__file__)\n"
    )
    env = {**os.environ, "PYTHONPATH": str(site)}
    done = subprocess.run([sys.executable, "-c", use], cwd=work, env=env, check=True,
                          capture_output=True, text=True, timeout=120)
    return done.stdout.strip()


@pytest.mark.slow
def test_x_an_installed_wheel_holds_the_vehicle_files(tmp_path: Path) -> None:
    """Finding SIM-F37: the vehicle files, the SITL parameter list and the harness's frame
    file are package data. A wheel is built from a copy of the project, unpacked, and
    ``load_model("cone_x_tmotor")`` runs from the unpacked copy, not from the source tree.
    Needs setuptools in this Python (the build back end of ``pyproject.toml``); skipped
    without it."""
    import sys

    pytest.importorskip("setuptools")
    came_from = wheel_holds_the_data_files(sys.executable, tmp_path)
    assert came_from.startswith(str(tmp_path / "site"))


class _ProcessEnded(BaseException):
    """What ``os._exit`` is in a test: nothing after it runs."""


class FastShutdownApp:
    """Isaac Sim 6.3's app at its close: the process ends there, with ``exit_code``."""

    def close(self, *, exit_code: int = 0) -> None:
        raise _ProcessEnded(exit_code)


@pytest.mark.parametrize("case, status, said", [
    ("smoke passes", 0, '"passed": true'),
    ("smoke fails", 1, "FAIL: "),
    ("smoke crashes", 1, "RuntimeError: no renderer"),
    ("plant check passes", 0, "PASS"),
    ("plant check fails", 1, "FAIL"),
])  # fmt: skip
def test_x_sim_f38_the_verdict_survives_isaac_sims_close(
        tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str],
        case: str, status: int, said: str) -> None:
    """Finding SIM-F38: ``SimulationApp.close()`` ends the process, with status 0 unless it
    is told otherwise. The status that it is given is the verdict, and the verdict (or the
    traceback of a crash) is printed before it."""
    from dataclasses import replace

    import skyweave2.drone.fullsim.__main__ as command
    import skyweave2.drone.fullsim.isaac_plant as isaac_plant
    import skyweave2.drone.fullsim.isaac_world as isaac_world

    app = FastShutdownApp()
    monkeypatch.setattr(isaac_plant, "start_app", lambda **_kw: app)

    def build(*_a: object, **_kw: object) -> World:
        if case == "smoke crashes":
            raise RuntimeError("no renderer")
        return _smoke_world(DiscRenderer(draw=case == "smoke passes"), (1.0, 0.0, -6.0))

    monkeypatch.setattr(isaac_world, "build_world", build)
    # A plant that weighs half again as much stands in for a wrong PhysX plant.
    heavy = replace(TMOTOR, mass_kg=TMOTOR.mass_kg * 1.5)
    plant = ReferencePlant(heavy if case == "plant check fails" else TMOTOR)
    monkeypatch.setattr(command, "_plant", lambda _args, _model: (plant, app))
    argv = ["--seed", "1", "--vehicle", "cone_x_tmotor"]
    if case.startswith("smoke"):
        argv = ["isaac-smoke", *argv, "--out", str(tmp_path), "--seconds", "0.1"]
    else:
        argv = ["plant-check", *argv]
    with pytest.raises(_ProcessEnded) as ended:
        command.main(argv)
    assert ended.value.args == (status,)
    out = capsys.readouterr()
    assert said in out.out + out.err


def test_x10_exposure_brings_every_light_to_what_an_8_bit_picture_can_hold() -> None:
    """[X10], finding SIM-F42: the scenes span 50 to 100,000 lux and the renderer gives 8
    bits, so the light that the up-looking camera sees is brought to one level for each
    kind of place, and a darker scene gets a longer exposure."""
    lights = {spec.light_state.name: spec.light_state for spec in all_scenes(seed=1)}
    assert max(x.illuminance_lux for x in lights.values()) / min(
        x.illuminance_lux for x in lights.values()
    ) > 255.0
    for light in lights.values():
        exposed = light.illuminance_lux * exposure(light)
        if light.indoor:
            assert exposed == pytest.approx(EXPOSED_INDOOR_LUX)
        else:
            sky = exposed if light.sun_elevation_deg is None else exposed * (1.0 - SUN_SHARE)
            assert sky == pytest.approx(EXPOSED_SKY_LUX)
    assert exposure(lights["indoor_dim"]) > exposure(lights["indoor_bright"])
    assert exposure(lights["dusk"]) > exposure(lights["overcast"])


def test_x11_the_balloons_skin_is_a_closed_ball_that_faces_outward() -> None:
    """[X11], finding SIM-F42: the picture's balloon must be as wide as the truth box says
    (a USD sphere renders as a coarse polygon), and its faces must point outward."""
    from skyweave2.drone.fullsim.isaac_world import _smooth_ball

    points, normals, counts, indices = _smooth_ball(0.14)
    assert np.allclose(np.linalg.norm(points, axis=1), 0.14)
    faces = np.asarray(indices).reshape(-1, 4)
    assert len(counts) == len(faces) and set(counts) == {4}
    assert set(faces.ravel()) == set(range(len(points)))
    # The narrowest view of the ball: how far a flat patch's middle lies inside the radius.
    middles = points[faces].mean(axis=1)
    assert np.linalg.norm(middles, axis=1).min() > 0.995 * 0.14
    a, b, c, d = (points[faces[:, i]] for i in range(4))
    outward = np.einsum("ij,ij->i", np.cross(c - a, d - b), middles)
    assert (outward > 0.0).all()
    assert np.allclose(np.linalg.norm(normals, axis=1), 1.0)


def test_x10_each_forest_tree_gets_a_model_of_its_own_height() -> None:
    """[X10], finding SIM-F44: a model stands at each tree's place with the tree's height,
    no leaf is scaled out of proportion, the choice repeats for a seed, and every model
    is used."""
    spec = SceneSpec(place="forest", light="overcast", seed=1)
    kinds = tree_kinds(spec)
    assert len(kinds) == len(spec.trees())
    for tree, (name, scale, _turn) in zip(spec.trees(), kinds, strict=True):
        assert scale * TREE_ASSETS[name] == pytest.approx(tree.height_m)
        assert TREE_SCALE[0] <= scale <= TREE_SCALE[1]
    assert kinds == tree_kinds(SceneSpec(place="forest", light="dusk", seed=1))
    assert kinds != tree_kinds(SceneSpec(place="forest", light="overcast", seed=2))
    assert {name for name, _scale, _turn in kinds} == set(TREE_ASSETS)
