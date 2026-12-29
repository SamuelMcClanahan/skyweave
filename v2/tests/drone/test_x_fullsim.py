"""X series, fast tier: the full simulator's pure parts (fullsim/README.md [X1]-[X5], [X7]).

No socket to SITL and no GPU here. The closed loop on the pinned SITL is
``test_x_fullsim_sitl.py``.
"""

from __future__ import annotations

import math
import socket
import struct
from pathlib import Path

import numpy as np
import pytest
import yaml

from skyweave2.drone.camera import MOUNTS
from skyweave2.drone.fullsim import frames
from skyweave2.drone.fullsim.bridge import SimBridge, Simulator, simulate_open_loop
from skyweave2.drone.fullsim.forces import ForceModel, Wind
from skyweave2.drone.fullsim.json_backend import (
    ProtocolError,
    backend_port,
    decode_servo,
    encode_state,
)
from skyweave2.drone.fullsim.model import (
    VEHICLES_DIR,
    ModelError,
    known_fc_params,
    known_sim_params,
    load_model,
    model_from_obj,
)
from skyweave2.drone.fullsim.plant_check import compare_runs, run_scripts
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.harness.environment import CONE_X
from skyweave2.drone.sitl import SitlPaths

# The first servo packet the pinned ArduCopter 4.7.0 sent with --model JSON
# (captured from the binary on 2026-12-18): magic 18458, 1200 Hz, frame 0.
REAL_BOOT_PACKET = bytes.fromhex("1a48b00400000000" + "00" * 32)

MODEL = load_model("cone_x")
IDENTITY = np.eye(3)
ZERO = np.zeros(3)


def _doc(name: str = "cone_x") -> dict:
    return yaml.safe_load((VEHICLES_DIR / f"{name}.yaml").read_text())


def _setting(value: object) -> dict:
    return {"value": value, "label": "Provisional", "source": "a test"}


# -- [X1] vehicle file -----------------------------------------------------------


def test_x1_cone_x_loads_and_every_number_is_provisional_or_chosen() -> None:
    """[X1]: the packaged vehicle loads, and nothing in it claims to be Measured."""
    assert MODEL.n_motors == 4
    assert set(MODEL.labels.values()) <= {"Provisional", "Chosen"}


@pytest.mark.parametrize(
    "edit, message",
    [
        (lambda d: d["params"].pop("mass_kg"), "missing"),
        (lambda d: d["params"].update(wing_area={"value": 1, "label": "Chosen", "source": "x"}),
         "unknown"),
        (lambda d: d["params"]["mass_kg"].update(label="Verified"), "label"),
        (lambda d: d["params"]["mass_kg"].update(source=" "), "source"),
        (lambda d: d["params"]["mass_kg"].update(label="Measured"), "evidence"),
        (lambda d: d["params"]["com_m"].update(value=[0.0, 0.0]), "shape"),
        (lambda d: d["params"]["inertia_kg_m2"].update(value=[[1, 0, 0], [0, 1, 0], [0, 0, -1]]),
         "positive definite"),
        (lambda d: d.update(sitl_params={"SIM_GPS_LAG_MS": {"value": 1, "label": "Chosen",
                                                           "source": "x"}}), "not a SIM_"),
        (lambda d: d.update(sitl_params={"MOT_SPIN_MIN": {"value": 1, "label": "Chosen",
                                                         "source": "x"}}), "not a SIM_"),
        (lambda d: d.update(fc_params=[]), "fc_params must be a mapping"),
        (lambda d: d.update(fc_params={"SIM_GPS1_LAG_MS": _setting(1)}), "belongs in sitl_params"),
        (lambda d: d.update(fc_params={"ATC_RAT_ROLL_P": _setting(1)}), "does not list"),
        (lambda d: d.update(fc_params={"ATC_RAT_RLL_P": 0.1}), "expected a mapping"),
        (lambda d: d.update(fc_params={"ATC_RAT_RLL_P": _setting("high")}), "expected a number"),
    ],
)  # fmt: skip
def test_x1_loader_refuses_a_bad_file(edit, message: str) -> None:
    """[X1]: missing, unknown, mislabelled, unsourced and wrong-shaped entries are refused;
    so is a ``SIM_*`` name the pinned 4.7.0 binary does not have (``SIM_GPS_LAG_MS`` is the
    pre-4.6 name) and any FC parameter. ``fc_params`` (SIM-F45) refuses ``SIM_*`` names,
    names that the binary does not list, and entries without a value, label and source."""
    doc = _doc()
    edit(doc)
    with pytest.raises(ModelError, match=message):
        model_from_obj(doc)


def test_x1_measured_needs_evidence_and_sim_entries_reach_the_model() -> None:
    """[X1]: a Measured value with evidence loads; a known ``SIM_*`` entry is kept."""
    doc = _doc()
    doc["params"]["mass_kg"].update(label="Measured", evidence="bench/2027-01-05_scale.md")
    doc["sitl_params"] = {
        "SIM_GPS1_LAG_MS": {"value": 120, "label": "Provisional", "source": "datasheet"}
    }
    model = model_from_obj(doc)
    assert model.labels["mass_kg"] == "Measured"
    assert model.sitl_params == {"SIM_GPS1_LAG_MS": 120.0}
    assert "SIM_GPS1_LAG_MS" in known_sim_params()


def test_x1_model_id_follows_the_values_only() -> None:
    """[X1]: the id changes with a value and with a SIM entry, not with a label or source."""
    base = model_from_obj(_doc()).model_id()
    relabelled = _doc()
    relabelled["params"]["prop_pitch_m"].update(label="Chosen", source="other words")
    assert model_from_obj(relabelled).model_id() == base
    heavier = _doc()
    heavier["params"]["mass_kg"]["value"] = 0.65
    assert model_from_obj(heavier).model_id() != base
    assert len(base) == 64


def test_x1_fc_params_load_and_leave_the_ids_of_vehicles_without_them() -> None:
    """[X1], finding SIM-F45: a flight-controller entry is kept and changes the id. Without
    entries, the packaged vehicles have the ids they had before ``fc_params`` existed (read
    from the code of that time), so earlier reports still name the same vehicle."""
    before = {
        "cone_x": "0e4275c7552352f5cf1309fe05f453c6199ad74cfee7935f4e8abf495224cbc1",
        "cone_x_tmotor": "3d17403d3f0b5a6182092d496ed2b9682c1fc7b72910bb6dcc823536d6b3e788",
    }
    for name, model_id in before.items():
        doc = _doc(name)
        doc["fc_params"] = {}
        assert model_from_obj(doc).model_id() == model_id
        del doc["fc_params"]  # the key is optional
        assert model_from_obj(doc).model_id() == model_id
    ids = {model_id}
    for gain in (0.05, 0.06):
        doc["fc_params"] = {"ATC_RAT_RLL_P": _setting(gain)}
        model = model_from_obj(doc)
        assert model.fc_params == {"ATC_RAT_RLL_P": gain}
        assert model.labels["ATC_RAT_RLL_P"] == "Provisional"
        ids.add(model.model_id())
    assert len(ids) == 3


def test_x1_cone_x_tmotor_flies_the_real_baselines_control_entries() -> None:
    """[X1], finding SIM-F46: the simulated FC of ``cone_x_tmotor`` flies the control entries
    of the real FC's baseline file, with that file's values, so the two cannot drift apart
    without a failing test. The gyro filter is the entry that matters: with SITL's own
    20 Hz this vehicle oscillated (SIM-F45). The yaw gains are the only entries that the
    baseline does not hold. ``cone_x`` has no entries and stays the reference."""
    baseline: dict[str, float] = {}
    path = Path(__file__).parents[2] / "deploy" / "fc" / "skyweave_cone_x.param"
    for line in path.read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            name, value = line.split(",")[:2]
            baseline[name.strip()] = float(value)
    fc = load_model("cone_x_tmotor").fc_params
    shared = set(fc) & set(baseline)
    assert {name: fc[name] for name in shared} == {name: baseline[name] for name in shared}
    assert set(fc) - shared == {"ATC_RAT_YAW_P", "ATC_RAT_YAW_I"}
    assert fc["INS_GYRO_FILTER"] == baseline["INS_GYRO_FILTER"] > 20.0
    assert len(shared) == 22
    assert load_model("cone_x").fc_params == {}


def test_x1_the_two_name_lists_do_not_overlap() -> None:
    """[X1]: a name belongs to one list, and the FC list has what the operator sets."""
    assert not any(name.startswith("SIM_") for name in known_fc_params())
    assert set(CONE_X.params) <= known_fc_params()


def _defaults_file(model, **kwargs) -> dict[str, float]:
    """The defaults file that SITL would start with (no SITL runs)."""
    from skyweave2.drone.fullsim.check import sitl_for

    paths = SitlPaths(binary=Path("arducopter"), parm=Path("copter.parm"))
    sitl = sitl_for(paths, model, instance=0, speedup=1.0, **kwargs)
    try:
        sitl.prepare()
        text = (sitl.workdir / "skyweave_companion.parm").read_text()
    finally:
        sitl.stop()
    return {k: float(v) for k, v in (line.split() for line in text.splitlines())}


def test_x6_the_vehicles_fc_params_go_over_the_operators_entries() -> None:
    """[X6], [F1], finding SIM-F45: SITL's defaults file has the operator's entries with the
    vehicle's laid over them; an explicit argument replaces both; ``SIM_*`` entries stay."""
    doc = _doc()
    doc["fc_params"] = {}
    plain = _defaults_file(model_from_obj(doc))
    doc["fc_params"] = {"ATC_RAT_RLL_P": _setting(0.05), "MOT_THST_HOVER": _setting(0.3)}
    doc["sitl_params"] = {"SIM_GPS1_LAG_MS": _setting(120)}
    model = model_from_obj(doc)
    merged = _defaults_file(model)
    assert plain["MOT_THST_HOVER"] == CONE_X.params["MOT_THST_HOVER"] != 0.3
    assert merged == {
        **plain, "ATC_RAT_RLL_P": 0.05, "MOT_THST_HOVER": 0.3, "SIM_GPS1_LAG_MS": 120.0,
    }  # fmt: skip
    explicit = _defaults_file(model, fc_params={"FRAME_TYPE": 1.0})
    assert explicit["FRAME_TYPE"] == 1.0 and explicit["SIM_GPS1_LAG_MS"] == 120.0
    assert not {"ATC_RAT_RLL_P", "MOT_THST_HOVER"} & set(explicit)


# -- [X2] force model --------------------------------------------------------------


def _settled(pwm: list[int], vel=ZERO, wind=ZERO):
    """The load after 0.4 s of constant inputs (several motor time constants)."""
    fm = ForceModel(MODEL)
    out = None
    for _ in range(160):
        out = fm.step(np.array(pwm, float), vel, IDENTITY, ZERO, wind, 1 / 400)
    return out


def test_x2_equal_commands_give_pure_lift() -> None:
    """[X2]: four equal commands in still air give thrust along body -z and no torque."""
    w = _settled([1500] * 4)
    assert w.force_b[2] < -1.0
    assert np.allclose(w.force_b[:2], 0.0, atol=1e-12)
    assert np.allclose(w.torque_b, 0.0, atol=1e-12)
    assert np.allclose(w.thrust_n, w.thrust_n[0])


def test_x2_torque_signs_match_the_arducopter_quad_x_mixer() -> None:
    """[X2]: more command on the CCW pair yaws right; on the rear pair pitches down; on the
    left pair rolls right (motor order: front right, rear left, front left, rear right)."""
    assert _settled([1600, 1600, 1400, 1400]).torque_b[2] > 1e-3
    assert _settled([1400, 1600, 1400, 1600]).torque_b[1] < -1e-3
    assert _settled([1400, 1600, 1600, 1400]).torque_b[0] > 1e-3


def test_x2_motor_lag_uses_both_time_constants() -> None:
    """[X2]: a command step reaches 63 % of the speed change after one time constant, and
    the constant for slowing down is the other one (mutation check on both)."""
    doc = _doc()
    doc["params"]["batt_resistance_ohm"]["value"] = 0.0  # no sag: the speed target stays put
    doc["params"]["batt_capacity_ah"]["value"] = 1.0e6
    model = model_from_obj(doc)
    fm = ForceModel(model)
    dt = 1e-3
    high, low = np.full(4, 1800.0), np.full(4, 1300.0)

    def run(pwm, seconds):
        for _ in range(int(round(seconds / dt))):
            w = fm.step(pwm, ZERO, IDENTITY, ZERO, ZERO, dt)
        return w.rotor_speed[0]

    w_low = run(low, 0.6)
    w_up = run(high, model.motor_tau_up_s)
    w_high = run(high, 0.6)
    w_down = run(low, model.motor_tau_down_s)
    one_tau = 1 - math.exp(-1)
    assert (w_up - w_low) / (w_high - w_low) == pytest.approx(one_tau, abs=1e-6)
    assert (w_high - w_down) / (w_high - w_low) == pytest.approx(one_tau, abs=1e-6)
    assert model.motor_tau_up_s != model.motor_tau_down_s


def test_x2_wind_enters_only_as_air_relative_velocity() -> None:
    """[X2]: flying at v in still air and standing in a wind of -v give the same load."""
    v = np.array([6.0, -2.0, 1.0])
    a = _settled([1500] * 4, vel=v)
    b = _settled([1500] * 4, wind=-v)
    assert np.allclose(a.force_b, b.force_b) and np.allclose(a.torque_b, b.torque_b)


def test_x2_drag_opposes_motion_and_axial_inflow_lowers_thrust() -> None:
    """[X2]: sideways flight is opposed; a climb along the thrust axis lowers thrust and a
    descent raises it, never past the limit."""
    still = _settled([1500] * 4)
    assert _settled([1500] * 4, vel=np.array([8.0, 0.0, 0.0])).force_b[0] < -0.1
    climb = _settled([1500] * 4, vel=np.array([0.0, 0.0, -6.0]))
    sink = _settled([1500] * 4, vel=np.array([0.0, 0.0, 200.0]))
    assert np.all(climb.thrust_n < still.thrust_n)
    assert np.allclose(sink.thrust_n, 1.3 * still.thrust_n, rtol=0.02)


def test_x2_battery_sags_under_load_and_drains() -> None:
    """[X2]: more command draws more current and lowers the terminal voltage; charge is used."""
    light, heavy = _settled([1300] * 4), _settled([1900] * 4)
    assert heavy.current > light.current > 0.0
    assert heavy.voltage < light.voltage < MODEL.batt_v_full
    fm = ForceModel(MODEL)
    for _ in range(400):
        fm.step(np.full(4, 1900.0), ZERO, IDENTITY, ZERO, ZERO, 1 / 400)
    assert fm.used_ah == pytest.approx(heavy.current / 3600.0, rel=0.1)


def test_x2_gusts_repeat_for_a_seed() -> None:
    """[X2], determinism: the same seed gives the same gusts; another seed does not."""

    def series(seed):
        w = Wind(mean_ned=(1.0, 0.0, 0.0), gust_sigma=1.0, seed=seed)
        return np.array([w.step(1 / 1200) for _ in range(200)])

    assert np.array_equal(series(7), series(7))
    assert not np.array_equal(series(7), series(8))


# -- [X3] reference plant ------------------------------------------------------------


def test_x3_rests_on_the_ground_and_reads_one_g() -> None:
    """[X3]: with no lift the vehicle stays on the ground and its accelerometer reads -g."""
    plant = ReferencePlant(MODEL)
    s = plant.step(ZERO, ZERO, 1 / 1200)
    assert s.on_ground and np.allclose(s.pos_ned, 0.0) and np.allclose(s.vel_ned, 0.0)
    assert np.allclose(s.accel_b, [0.0, 0.0, -9.80665])


def test_x3_constant_lift_gives_the_textbook_climb() -> None:
    """[X3]: a constant upward force gives z = a t^2 / 2 and the accelerometer reads F / m."""
    plant = ReferencePlant(MODEL)
    lift = np.array([0.0, 0.0, -2.0 * MODEL.mass_kg * 9.80665])  # net 1 g up
    for _ in range(1200):
        s = plant.step(lift, ZERO, 1 / 1200)
    assert s.pos_ned[2] == pytest.approx(-0.5 * 9.80665, rel=2e-3)
    assert s.vel_ned[2] == pytest.approx(-9.80665, rel=1e-9)
    assert np.allclose(s.accel_b, lift / MODEL.mass_kg)


def test_x3_free_rotation_keeps_angular_momentum_with_a_full_inertia_tensor() -> None:
    """[X3]: torque-free tumbling keeps the angular momentum vector fixed in the world."""
    doc = _doc()
    doc["params"]["inertia_kg_m2"]["value"] = [
        [0.0030, 0.0002, -0.0001], [0.0002, 0.0020, 0.0003], [-0.0001, 0.0003, 0.0040],
    ]  # fmt: skip
    model = model_from_obj(doc)
    plant = ReferencePlant(model)
    plant.pos[2] = -100.0
    plant.gyro = np.array([3.0, -2.0, 1.0])
    weight = np.array([0.0, 0.0, -model.mass_kg * 9.80665])

    def momentum():
        return frames.quat_to_rot(plant.quat) @ (plant.inertia @ plant.gyro)

    h0 = momentum()
    for _ in range(1500):  # 0.5 s at 3 kHz, about one turn
        plant.step(frames.quat_to_rot(plant.quat).T @ weight, ZERO, 1 / 3000)
    assert np.allclose(momentum(), h0, rtol=0, atol=2e-3 * np.linalg.norm(h0))


# -- [X4] JSON backend ---------------------------------------------------------------


def test_x4_decodes_the_real_boot_packet_and_refuses_others() -> None:
    """[X4]: the packet the pinned binary sent decodes; a wrong magic or length is refused."""
    p = decode_servo(REAL_BOOT_PACKET)
    assert (p.frame_rate, p.frame_count, p.pwm) == (1200, 0, (0,) * 16)
    wide = struct.pack("<HHI32H", 29569, 800, 9, *range(1000, 1032))
    assert decode_servo(wide).pwm == tuple(range(1000, 1032))
    for bad in (b"", REAL_BOOT_PACKET[:-1], b"\x00\x00" + REAL_BOOT_PACKET[2:], wide[:40]):
        with pytest.raises(ProtocolError):
            decode_servo(bad)
    assert backend_port(3) == 9032


def _exchange(bridge: SimBridge, sock: socket.socket, count: int, pwm: int) -> bytes:
    sock.sendto(struct.pack("<HHI16H", 18458, 1200, count, *([pwm] * 16)), ("127.0.0.1",
                bridge._sock.port))  # fmt: skip
    bridge.poll(1.0)
    return sock.recvfrom(4096)[0]


def test_x4_bridge_lock_step_repeat_and_restart() -> None:
    """[X4]: one step per new frame; a repeated frame gets the same reply and no step; a
    lower frame count resets the physics. The reply has ArduPilot's framing."""
    bridge = SimBridge(Simulator(MODEL, ReferencePlant(MODEL)), instance=37)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(2.0)
    try:
        first = _exchange(bridge, sock, 0, 1900)
        assert first.startswith(b"\n{") and first.endswith(b"}\n")
        assert b'"timestamp":0.00083333' in first and b'"quaternion"' in first
        for k in range(1, 200):
            last = _exchange(bridge, sock, k, 1900)
        assert bridge.sim.steps == 200 and bridge.sim.state.pos_ned[2] < -0.01
        assert _exchange(bridge, sock, 199, 1900) == last
        assert bridge.sim.steps == 200 and bridge.counters.duplicates == 1
        _exchange(bridge, sock, 0, 1000)
        assert bridge.counters.restarts == 1 and bridge.sim.steps == 1
        assert np.allclose(bridge.sim.state.pos_ned, 0.0)
    finally:
        sock.close()
        bridge.close()


def test_x4_reply_carries_the_optional_fields_arducopter_4_7_0_reads() -> None:
    """[X4]: battery and wind use the key names of SIM_JSON.h at Copter-4.7.0."""
    text = encode_state(
        timestamp_s=1.5, gyro_b=ZERO, accel_b=ZERO, pos_ned=ZERO, vel_ned=ZERO,
        quat=(1, 0, 0, 0), voltage=24.0, current=5.0, wind_ned=(1, 2, 3),
    ).decode()  # fmt: skip
    assert '"battery":{"voltage":24.0,"current":5.0}' in text
    assert '"velocity_wind":[1.0,2.0,3.0]' in text and '"accel_body"' in text


def test_x4_imu_offset_adds_the_lever_arm_terms() -> None:
    """[X4]: an IMU ahead of the centre of mass reads the centripetal term in a yaw spin."""
    doc = _doc()
    doc["params"]["imu_pos_m"]["value"] = [0.05, 0.0, 0.0]
    model = model_from_obj(doc)
    sim = Simulator(model, ReferencePlant(model))
    sim.plant.pos[2] = -50.0
    sim.plant.gyro = np.array([0.0, 0.0, 10.0])
    sim.state = sim.plant.step(np.array([0.0, 0.0, -9.0]), ZERO, sim.dt)
    s = sim.step([1500] * 4)
    extra = s.accel_imu_b - s.state.accel_b
    assert extra[0] == pytest.approx(-0.05 * s.state.gyro_b[2] ** 2, rel=1e-3)


# -- [X5] frames ---------------------------------------------------------------------


def test_x5_world_and_body_axes() -> None:
    """[X5]: north is ENU +y, down is ENU -z; body right is FLU -y."""
    assert np.array_equal(frames.ned_to_enu([1, 0, 0]), [0, 1, 0])
    assert np.array_equal(frames.ned_to_enu([0, 0, 1]), [0, 0, -1])
    assert np.array_equal(frames.frd_to_flu([0, 1, 0]), [0, -1, 0])
    v = np.array([0.3, -1.2, 4.0])
    assert np.array_equal(frames.enu_to_ned(frames.ned_to_enu(v)), v)


def test_x5_attitude_conversion_keeps_the_physical_direction() -> None:
    """[X5]: for any attitude, the nose direction is the same vector in both worlds, and
    the conversion is its own inverse."""
    rng = np.random.default_rng(5)
    for _ in range(20):
        q = frames.quat_from_euler(*rng.uniform(-1.4, 1.4, 3))
        q_isaac = frames.quat_ned_frd_to_enu_flu(q)
        nose_ned = frames.quat_to_rot(q) @ [1.0, 0.0, 0.0]
        nose_enu = frames.quat_to_rot(q_isaac) @ [1.0, 0.0, 0.0]
        assert np.allclose(frames.ned_to_enu(nose_ned), nose_enu)
        right_enu = frames.quat_to_rot(q_isaac) @ frames.frd_to_flu([0.0, 1.0, 0.0])
        assert np.allclose(frames.ned_to_enu(frames.quat_to_rot(q) @ [0.0, 1.0, 0.0]), right_enu)
        assert np.allclose(frames.quat_enu_flu_to_ned_frd(q_isaac), q)


def test_x5_euler_round_trip() -> None:
    """[X5]: roll, pitch, yaw go into a quaternion and come back."""
    angles = (0.3, -0.7, 2.5)
    assert np.allclose(frames.euler_from_quat(frames.quat_from_euler(*angles)), angles)


def test_x5_cone_up_camera_looks_up_in_isaac() -> None:
    """[X5]: with the ``cone_up`` mount a USD camera (it looks along its -z) looks along the
    FLU body's +z, and its image-right axis is the body's forward axis."""
    r = frames.usd_camera_rotation(np.array(MOUNTS["cone_up"]))
    assert np.allclose(r @ [0.0, 0.0, -1.0], [0.0, 0.0, 1.0])
    assert np.allclose(r @ [1.0, 0.0, 0.0], [1.0, 0.0, 0.0])
    assert np.linalg.det(r) == pytest.approx(1.0)
    focal, h_ap, v_ap = frames.usd_camera_optics(806.0, 1920, 1200)
    assert focal / h_ap * 1920 == pytest.approx(806.0)
    assert v_ap / h_ap == pytest.approx(1200 / 1920)


# -- [X7] plant A/B check --------------------------------------------------------------


def _plant(mass: float = 1.0, inertia: float = 1.0) -> Simulator:
    plant = ReferencePlant(MODEL)
    plant.mass *= mass
    plant.inertia = plant.inertia * inertia
    plant.inertia_inv = np.linalg.inv(plant.inertia)
    return Simulator(MODEL, plant, physics_hz=400)


def test_x7_ab_check_passes_half_a_percent_and_catches_five() -> None:
    """[X7]: a plant 0.5 % too heavy passes every row; 5 % too heavy fails; 5 % more inertia
    fails on the body rates only (the limits discriminate)."""
    reference = run_scripts(_plant())
    assert all(r.ok for r in compare_runs(reference, run_scripts(_plant(mass=1.005))))
    assert not all(r.ok for r in compare_runs(reference, run_scripts(_plant(mass=1.05))))
    rows = compare_runs(reference, run_scripts(_plant(inertia=1.05)))
    assert {r.quantity for r in rows if not r.ok} == {"gyro_rps"}


def test_x7_open_loop_run_repeats_exactly() -> None:
    """[X2], [X3], determinism: the same script twice gives the same samples, bit for bit."""
    sim = Simulator(MODEL, ReferencePlant(MODEL), wind=Wind(gust_sigma=0.5, seed=3))
    a = simulate_open_loop(sim, lambda t: [1700, 1690, 1710, 1700], 0.25)
    b = simulate_open_loop(sim, lambda t: [1700, 1690, 1710, 1700], 0.25)
    assert all(np.array_equal(x.state.pos_ned, y.state.pos_ned) for x, y in zip(a, b, strict=True))
    assert a[-1].state.pos_ned[2] < -0.1 and abs(a[-1].state.pos_ned[1]) > 1e-6


def test_x_isaac_plant_is_importable_without_isaac_sim() -> None:
    """The adapter imports Isaac Sim only inside its functions, so this package loads on a
    machine without it (the module itself is not run here; README "GPU day")."""
    import skyweave2.drone.fullsim.isaac_plant as isaac_plant

    assert isaac_plant.BODY_BOX_M[2] > 0.0


def test_x6_a_flight_that_ends_but_flew_badly_is_not_a_pass() -> None:
    """[X6], finding SIM-F45: a report's ``completed`` only says that the script reached its
    end. A hover far above the commanded height is a problem, so is one that oscillates at the
    right height, and so is an unfinished run. A report without the body rate is not a pass.
    The numbers are those of flights of 2026-12-28 on the reference plant."""
    from skyweave2.drone.fullsim.check import (
        HOVER_PWM_P2P_MAX_US,
        HOVER_RATE_P2P_MAX_DPS,
        problems,
    )

    good = {
        "completed": True,
        "stage": "done",
        "hover": {"alt_min_m": 9.93, "alt_max_m": 9.99, "drift_m": 0.04, "ekf_err_max_m": 0.05,
                  "rate_p2p_max_dps": 0.7, "pwm_p2p_max_us": 2.0},
        "cruise": {"vn_mean_mps": 5.09, "alt_min_m": 9.98, "alt_max_m": 10.0},
    }  # fmt: skip
    assert problems(good) == []
    high = {**good, "hover": {**good["hover"], "alt_min_m": 13.58, "alt_max_m": 29.66}}
    assert len(problems(high)) == 2 and all("hover alt" in p for p in problems(high))
    for rate, bad in ((HOVER_RATE_P2P_MAX_DPS, 0), (30.1, 1), (54.1, 1)):
        shaken = {**good, "hover": {**good["hover"], "rate_p2p_max_dps": rate}}
        assert [p.split()[1] for p in problems(shaken)] == ["rate_p2p_max_dps"] * bad
    # SIM-F46: at 29 Hz the body rate stays small (12.5 deg/s) and the motors swing 232 us
    for swing, bad in ((30.0, 0), (HOVER_PWM_P2P_MAX_US, 0), (173.0, 1), (232.0, 1)):
        fast = {**good, "hover": {**good["hover"], "rate_p2p_max_dps": 12.5,
                                  "pwm_p2p_max_us": swing}}  # fmt: skip
        assert [p.split()[1] for p in problems(fast)] == ["pwm_p2p_max_us"] * bad
    old = {**good, "hover": {k: v for k, v in good["hover"].items() if "p2p" not in k}}
    assert [p.split()[1] for p in problems(old)] == ["rate_p2p_max_dps", "pwm_p2p_max_us"]
    lost = {"completed": False, "stage": "takeoff", "error": "timeout: climb"}
    assert problems(lost) == ["not completed: timeout: climb"]
