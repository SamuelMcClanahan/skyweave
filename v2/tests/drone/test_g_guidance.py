"""G series: guidance v1 on synthetic geometry (DRONE_CONTRACTS_D0.md §5, [C2]-[C4]).

Every expected value below is derived by hand in the test's docstring from
the contract formulas and the Provisional §9 numbers (f = 1000 px,
cx = 959.5, cy = 599.5, Kp = 0.8, deadband 0.25 m, a_max = 2 m/s^2,
K_yaw = 1.5, yaw_rate_max = 90 deg/s, K_alt = 0.5, v_alt_max = 1 m/s,
w_min_px = 4, r_assume / r_min / r_max = 15 / 1 / 60 m, t_overrun 0.5 s,
t_brake 1 s, v_climb 1.5 m/s, t_climb 2 s, hold 1 m for 10 s). Nothing is
re-derived with the code under test. Real packets, real snapshots, and the
production attitude source go through the real ``Guidance``: a
``VehicleState`` fed pymavlink-encoded FC ``ATTITUDE`` frames through
``ingest``, the way fc_link and replay feed it (finding DT-2). ``ATTITUDE``
carries its angles as float32, so attitude-derived values match the hand
numbers to 1e-6. Nothing we own is mocked. One [G7] test (E1-D14) runs the
real ``CompanionCore`` (tracker, mission, guidance) on detection frames, so
the hold is checked with the states and coasting packets that the tracker
and the mission really produce.
"""

from __future__ import annotations

import dataclasses
import io
import logging
import math
from typing import Any

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from skyweave2.drone.camera import CameraModel
from skyweave2.drone.core import CompanionCore, CoreConfig, CoreOutput, replay
from skyweave2.drone.guidance import (
    LAWS,
    Guidance,
    GuidanceConfig,
    LosObservation,
    PurePursuit,
    RangeSource,
    TauCheck,
    TauConfig,
    derotate,
    make_law,
    make_observation,
    miss_vector,
    size_range,
    standoff_distance,
    standoff_offset,
    time_to_contact,
)
from skyweave2.drone.harness.camera_sim import CameraSimConfig, Frame, Pose, SyntheticCamera
from skyweave2.drone.harness.targets import StaticBalloon
from skyweave2.drone.mission import MissionView
from skyweave2.drone.packets import (
    Box,
    CommandName,
    CommandPacket,
    DetectionPacket,
    MissionState,
    PrimeParams,
    TrackPacket,
    TrackState,
    TrialType,
    canonical_json,
)
from skyweave2.drone.recording import Recorder, Stream, read_records
from skyweave2.drone.tracker import Tracker, TrackerConfig
from skyweave2.drone.types import (
    Attitude,
    FcRequestKind,
    GuidanceEventKind,
    LandedState,
    VehicleSnapshot,
    VelocityCommand,
)
from skyweave2.drone.vehicle_state import LinkConfig, VehicleState, parse_frames
from tests.drone.fc_attitude import FcAttitude

S = MissionState
DEG = math.pi / 180.0
R2 = math.sqrt(0.5)
CX, CY, F = 959.5, 599.5, 1000.0
CAM = CameraModel()
CFG = GuidanceConfig()
STANDOFF = PrimeParams(trial_type=TrialType.STANDOFF)  # d_s 5, v_max 2.5, search_alt 10, W 1
TOUCH = PrimeParams(trial_type=TrialType.TOUCH)  # alpha 0.4, beta 0.1, k 5
ID = 7
TOL = 1e-9
LINK = LinkConfig()  # attitude_bound_ms 100 ([F3], §9)
FC = mavlink2.MAVLink(None, srcSystem=LINK.fc_sysid, srcComponent=LINK.fc_compid)
FC_BOOT_MS = 10_000  # FC time_boot_ms = board ms + this: its own clock, carried, not mapped (E1-F8)


def _att(t: int, *, yaw: float = 0.0, pitch: float = 0.0, roll: float = 0.0) -> Attitude:
    return Attitude(t_ms=t, time_boot_ms=t + FC_BOOT_MS, roll=roll, pitch=pitch, yaw=yaw)


def _ingest(vs: VehicleState, t: int, msg: Any) -> None:
    """Encode ``msg`` as the FC and feed the parsed frame to ``vs`` at board ms ``t``."""
    for parsed in parse_frames(bytes(msg.pack(FC))):
        vs.ingest(parsed, t)


class _Fc:
    """The FC's ATTITUDE stream into the production [G1] source ([F2], [F3]).

    Each sample becomes a real ATTITUDE frame received at its ``t_ms``.
    ``fc(t)`` ingests every frame received at or before ``t`` (fc_link has
    delivered them before the core processes an input stamped ``t``) and
    returns the one ``VehicleState`` that guidance then queries.
    """

    def __init__(self, *samples: Attitude) -> None:
        self.vs = VehicleState(LINK)
        self._samples = samples
        self._next = 0
        self._t: int | None = None

    def __call__(self, t_ms: int) -> VehicleState:
        assert self._t is None or t_ms >= self._t, "the FC stream never runs backwards"
        self._t = t_ms
        while self._next < len(self._samples) and self._samples[self._next].t_ms <= t_ms:
            s = self._samples[self._next]
            msg = FC.attitude_encode(s.time_boot_ms, s.roll, s.pitch, s.yaw, 0.0, 0.0, 0.0)
            _ingest(self.vs, s.t_ms, msg)
            self._next += 1
        return self.vs


def _steady(t0: int, t1: int, *, yaw: float = 0.0, pitch: float = 0.0) -> _Fc:
    """50 Hz frames of one attitude over [t0, t1]."""
    return _Fc(*(_att(t, yaw=yaw, pitch=pitch) for t in range(t0, t1 + 1, 20)))


def _pkt(
    *,
    tid: int = ID,
    t_cap: int = 1000,
    u: float = CX,
    v: float = CY,
    w: float = 100.0,
    state: TrackState = TrackState.CONFIRMED,
    hits: int = 10,
    misses: int = 0,
) -> TrackPacket:
    return TrackPacket(
        t_cap=t_cap,
        track_id=tid,
        state=state,
        u=u,
        v_px=v,
        du=0.0,
        dv=0.0,
        w=w,
        h=w,
        hits=hits,
        misses=misses,
        age_frames=hits + misses + 1,
    )


def _snap(
    t: int,
    *,
    rel_alt: float | None = 10.0,
    mode: str | None = "GUIDED",
    link: bool = True,
    degraded: bool = False,
) -> VehicleSnapshot:
    return VehicleSnapshot(
        t_ms=t,
        fc_link_up=link,
        mode=mode,
        armed=True,
        landed_state=LandedState.IN_AIR,
        rel_alt_m=rel_alt,
        home_dist_m=0.0,
        battery_pct=90.0,
        attitude_age_ms=0,
        attitude_degraded=degraded,
        rc_seen=True,
    )


def _view(
    state: MissionState | None,
    trial: PrimeParams | None = STANDOFF,
    *,
    engaged: int | None = None,
    candidate: int | None = None,
) -> MissionView:
    return MissionView(state=state, trial=trial, engaged_track_id=engaged, candidate_id=candidate)


def _guidance(cfg: GuidanceConfig = CFG) -> Guidance:
    return Guidance(CAM, cfg, make_law("pure_pursuit", cfg))


def _cmd(cmd: VelocityCommand | None) -> tuple[float, float, float, float]:
    assert cmd is not None
    return (cmd.vn, cmd.ve, cmd.vd, cmd.yaw_rate)


def _approx(got: tuple[float, ...] | list[float], want: tuple[float, ...]) -> None:
    assert len(got) == len(want)
    for g, w in zip(got, want, strict=True):
        assert g == pytest.approx(w, abs=1e-6), (got, want)


ZERO = (0.0, 0.0, 0.0, 0.0)


# ---------------------------------------------------------------------------
# [G1] de-rotation and the attitude sample
# ---------------------------------------------------------------------------


def test_g1_derotation_known_pixels_and_attitudes() -> None:
    """[G1], [C2], [C3]: los = R_ned_body R_body_cam normalize(ray).

    Hand derivation (R_body_cam: cam Z -> body x, cam X -> body y, cam Y -> body z):
    - principal point, level, yaw 0: ray (0,0,1) -> body (1,0,0) -> NED (1,0,0), north.
    - u = cx + f: ray (1,0,1)/sqrt2 -> body (r2, r2, 0) -> NED (r2, r2, 0): azimuth +45 deg.
    - v = cy + f: ray (0,1,1)/sqrt2 -> body (r2, 0, r2): 45 deg below the horizon.
    - pitch +30 deg, principal point: Ry(30)(1,0,0) = (cos30, 0, -sin30) = (0.866025, 0, -0.5).
    - yaw +90 deg, principal point: Rz(90)(1,0,0) = (0, 1, 0), east.
    - yaw +90 deg, u = cx + f: Rz(90)(r2, r2, 0) = (-r2, r2, 0): azimuth 135 deg.
    - roll +90 deg (right wing down), u = cx + f: Rx(90)(r2, r2, 0) = (r2, 0, r2):
      the image's right edge now looks down.
    """
    cases = [
        (CX, CY, _att(0), (1.0, 0.0, 0.0)),
        (CX + F, CY, _att(0), (R2, R2, 0.0)),
        (CX, CY + F, _att(0), (R2, 0.0, R2)),
        (CX, CY, _att(0, pitch=30 * DEG), (math.sqrt(3) / 2, 0.0, -0.5)),
        (CX, CY, _att(0, yaw=90 * DEG), (0.0, 1.0, 0.0)),
        (CX + F, CY, _att(0, yaw=90 * DEG), (-R2, R2, 0.0)),
        (CX + F, CY, _att(0, roll=90 * DEG), (R2, 0.0, R2)),
    ]
    for u, v, att, want in cases:
        _approx(list(derotate(_pkt(u=u, v=v), CAM, att)), want)


def test_g1_vd10_guidance_takes_the_trackers_line_of_sight() -> None:
    """[G1], V-D10: a track packet that carries the tracker's line of sight
    gives it to guidance as it is; ``u``, ``v_px`` are not de-rotated a second
    time. A packet without the fields is de-rotated as before.

    Hand: the packet's pixels sit at the principal point (dead ahead; at yaw 0
    they de-rotate to north, az 0). Its line of sight points 30 deg right of
    north, level: (cos 30, sin 30, 0) = (0.866025, 0.5, 0).
    - derotate returns that vector, whatever attitude is passed (yaw 90 here).
    - ACQUIRING, yaw_now 0: az = 30 deg -> yaw rate 1.5 * 30 = 45 deg/s =
      0.785398 rad/s.
    - The same packet without the fields: az 0 -> yaw rate 0.
    """
    los = (math.sqrt(3) / 2, 0.5, 0.0)
    bare = _pkt()
    carried = dataclasses.replace(
        bare, los_n=los[0], los_e=los[1], los_d=los[2], dlos_n=0.0, dlos_e=0.0, dlos_d=0.0
    )
    _approx(list(derotate(carried, CAM, _att(0, yaw=90 * DEG))), los)
    _approx(list(derotate(bare, CAM, _att(0))), (1.0, 0.0, 0.0))
    acq = _view(S.ACQUIRING, candidate=ID)
    for pkt, want in ((carried, 45.0 * DEG), (bare, 0.0)):
        g = _guidance()
        fc = _steady(900, 1100)
        g.on_track(pkt, 1010, acq, fc(1010))
        _approx(_cmd(g.step(1100, acq, fc(1100), _snap(1100))[0]), (0.0, 0.0, 0.0, want))


def test_g1_attitude_sample_interpolates_holds_and_bounds() -> None:
    """[G1], [F2], finding DT-2: the attitude sample for t_cap, from the
    production source (a VehicleState fed real ATTITUDE frames; float32 angles
    on the wire, so 1e-6). One test for the three [G1] sampling facts.

    Interpolation: roll, pitch, and unwrapped yaw are linear between the two
    samples bracketing t_cap. Samples t=1000 (pitch 0, yaw 0) and t=1020
    (pitch 0.2, yaw 0.4): t=1010 -> pitch 0.1, yaw 0.2; t=1005 -> pitch 0.05,
    yaw 0.1. Wrap: t=2000 yaw +170 deg, t=2020 yaw -170 deg is a 20 deg turn
    through 180, so t=2010 -> yaw 180 deg (the principal point looks south,
    (-1,0,0)) and t=2005 -> 175 deg. A linear blend of the raw angles would
    give 0 deg (north) at t=2010.

    Hold: outside the stored span the nearest sample is held, never
    extrapolated. Samples t=1000 yaw 0.0 and t=1020 yaw 0.2 (10 rad/s):
    t=950 holds the t=1000 sample, yaw 0.0 (extrapolation would give -0.5);
    t=1070 holds the t=1020 sample, yaw 0.2 (extrapolation would give 0.7).

    Bound: degraded (None) when the sample used lies more than
    attitude_bound_ms (100) from t_cap, or no sample exists. One sample at
    t=1000: t=1100 and t=900 are exactly 100 ms away (not "more than"): held;
    t=1101 and t=899: degraded. Samples at 1000 and 1400: t=1200 is 200 ms from
    the nearer one: degraded; t=1050 is 50 ms from it: interpolated (frac 0.125
    of the 0.4 rad yaw step = 0.05 rad).
    """
    src = _Fc(_att(1000), _att(1020, pitch=0.2, yaw=0.4))(1020)
    mid, quarter = src.attitude_at(1010), src.attitude_at(1005)
    assert mid is not None and quarter is not None
    _approx((mid.pitch, mid.yaw), (0.1, 0.2))
    _approx((quarter.pitch, quarter.yaw), (0.05, 0.1))

    wrap = _Fc(_att(2000, yaw=170 * DEG), _att(2020, yaw=-170 * DEG))(2020)
    mid, quarter = wrap.attitude_at(2010), wrap.attitude_at(2005)
    assert mid is not None and quarter is not None
    assert abs(mid.yaw) == pytest.approx(math.pi, abs=1e-6)
    assert quarter.yaw == pytest.approx(175 * DEG, abs=1e-6)
    _approx(list(derotate(_pkt(t_cap=2010), CAM, mid)), (-1.0, 0.0, 0.0))

    span = _Fc(_att(1000, yaw=0.0), _att(1020, yaw=0.2))(1020)
    before, after = span.attitude_at(950), span.attitude_at(1070)
    assert before is not None and after is not None
    assert (before.t_ms, before.yaw) == (1000, 0.0)
    assert after.t_ms == 1020 and after.yaw == pytest.approx(0.2, abs=1e-6)

    one = _Fc(_att(1000))(1000)
    assert one.attitude_at(1100) is not None and one.attitude_at(900) is not None
    assert one.attitude_at(1101) is None and one.attitude_at(899) is None
    assert VehicleState(LINK).attitude_at(1000) is None
    gap = _Fc(_att(1000), _att(1400, yaw=0.4))(1400)
    assert gap.attitude_at(1200) is None
    near = gap.attitude_at(1050)
    assert near is not None and near.yaw == pytest.approx(0.05, abs=1e-6)


# ---------------------------------------------------------------------------
# [G2] size range, [G6] miss vector
# ---------------------------------------------------------------------------


def test_g2_size_range_and_assumed_fallback() -> None:
    """[G2]: Z = f W / w, r = Z |ray|; below w_min_px the assume-and-bound
    fallback r = clamp(r_assume, r_min, r_max).

    Hand: W = 1 m, w = 50 px -> Z = 1000/50 = 20 m; at u = cx + f the ray is
    (1, 0, 1), |ray| = sqrt2 -> r = 28.284271 m. At the principal point
    w = 4.0 (= w_min_px) -> Z = r = 250 m, source size; w = 3.999 -> r = 15 m,
    source assumed. r_assume 100 -> r_max 60; r_assume 0.5 -> r_min 1.
    """
    z, r, src = size_range(_pkt(u=CX + F, w=50.0), CAM, 1.0, CFG)
    _approx((z, r), (20.0, 20.0 * math.sqrt(2.0)))
    assert src is RangeSource.SIZE
    assert size_range(_pkt(w=4.0), CAM, 1.0, CFG) == (250.0, 250.0, RangeSource.SIZE)
    z, r, src = size_range(_pkt(w=3.999), CAM, 1.0, CFG)
    assert (z, r, src) == (15.0, 15.0, RangeSource.ASSUMED)
    assert size_range(_pkt(w=2.0), CAM, 1.0, GuidanceConfig(r_assume=100.0))[1] == 60.0
    assert size_range(_pkt(w=2.0), CAM, 1.0, GuidanceConfig(r_assume=0.5))[1] == 1.0


def test_g6_miss_vector_from_pixel_offset_and_range() -> None:
    """[G6], [R4]: eps = (u - cx, v_px - cy); miss = Z eps / f (camera right, down).

    Hand: u = cx + 10, v = cy - 5 -> eps = (10, -5) px; W = 1 m, w = 100 px ->
    Z = 10 m; miss = 10 * (10, -5) / 1000 = (0.1, -0.05) m.
    Fallback (w = 2 < w_min): r = 15 m, |ray| = sqrt(1 + 0.01^2 + 0.005^2) =
    sqrt(1.000125) -> Z = 15 / 1.0000624980 = 14.999063 m ->
    miss = (0.14999063, -0.07499531) m.
    """
    mv = miss_vector(_pkt(u=CX + 10, v=CY - 5, w=100.0), CAM, 1.0, CFG)
    _approx(mv.eps_px, (10.0, -5.0))
    assert mv.z_m == pytest.approx(10.0)
    _approx(mv.miss_m, (0.1, -0.05))
    assumed = miss_vector(_pkt(u=CX + 10, v=CY - 5, w=2.0), CAM, 1.0, CFG)
    assert assumed.range_source is RangeSource.ASSUMED
    _approx(assumed.miss_m, (0.14999063, -0.07499531))


# ---------------------------------------------------------------------------
# [G3] standoff point, s_touch, pursuit, yaw law
# ---------------------------------------------------------------------------


def test_g3_standoff_point_is_level_with_the_target() -> None:
    """[G3]: q = p - s p_h/|p_h|, p_h = (p_N, p_E, 0).

    Hand: target 10 m north and 5 m up -> p = (10, 0, -5); d_s = 5 ->
    q = (10, 0, -5) - 5 (1, 0, 0) = (5, 0, -5). Through a packet: the camera
    sees that target at cam (0, -5, 10) -> u = cx, v = cy - 1000*5/10 = 99.5,
    Z = 10 so w = f W / Z = 100 px; r = 10 sqrt(1.25) and p = r los = (10, 0, -5).
    Directly overhead (p = (0, 0, -5), |p_h| < 0.01) the heading stands in:
    yaw_now 90 deg -> q = (0, 0, -5) - 5 (0, 1, 0) = (0, -5, -5).
    """
    _approx(list(standoff_offset((10.0, 0.0, -5.0), 5.0, 0.0)), (5.0, 0.0, -5.0))
    obs = make_observation(_pkt(v=CY - 500.0, w=100.0), CAM, _att(1000), 0.0, 1.0, CFG, 1000)
    _approx(list(obs.p_ned()), (10.0, 0.0, -5.0))
    _approx(list(standoff_offset(obs.p_ned(), 5.0, 0.0)), (5.0, 0.0, -5.0))
    _approx(list(standoff_offset((0.0, 0.0, -5.0), 5.0, 90 * DEG)), (0.0, -5.0, -5.0))


def test_g3_touch_standoff_s_touch_and_its_floor() -> None:
    """[G3]: s = d_s in standoff trials; in touch trials
    s_touch = max(f W / (1920 alpha) - deadband - margin, W/2 + nose_clearance).

    Hand: f = 1000, W = 1, alpha = 0.4 -> 1000/768 = 1.3020833 - 0.25 - 0.05 =
    1.0020833 m (floor 0.8 m). alpha = 1.0 -> 1000/1920 - 0.3 = 0.2208333 < 0.8 ->
    the floor 0.5 + 0.3 = 0.8 m. Standoff trial -> d_s = 5 m.
    """
    assert standoff_distance(TOUCH, CAM, CFG) == pytest.approx(1.0020833333)
    floor_trial = PrimeParams(trial_type=TrialType.TOUCH, alpha=1.0)
    assert standoff_distance(floor_trial, CAM, CFG) == pytest.approx(0.8)
    assert standoff_distance(STANDOFF, CAM, CFG) == 5.0


def _north_obs(dist_m: float) -> LosObservation:
    """A level target dist_m north, nose north (az 0)."""
    return LosObservation(
        t_ms=0,
        t_cap=0,
        track_id=ID,
        los_ned=(1.0, 0.0, 0.0),
        r_m=dist_m,
        range_source=RangeSource.SIZE,
        z_m=dist_m,
        az_body=0.0,
        el_body=0.0,
        yaw_now=0.0,
    )


def test_g3_pure_pursuit_gain_deadband_clamp_and_rate_limit() -> None:
    """[G3]: v = Kp q, zero when |q| <= deadband; clamp |v| <= v_max; then
    |v_k - v_(k-1)| <= a_max dt.

    Hand (s = 5, level target north, generous dt = 10 s unless noted):
    - 5.5 m: q = 0.5 -> v = 0.8 * 0.5 = 0.4 m/s north.
    - 5.25 m: |q| = 0.25 = deadband -> 0. 5.26 m: q = 0.26 -> 0.208 m/s.
    - 10 m: q = 5 -> Kp q = 4 > v_max 2.5 -> 2.5 m/s.
    - 10 m from rest with dt = 0.1, 0.1, 0.25 s: steps of a_max dt = 0.2, 0.2, 0.5 ->
      0.2, 0.4, 0.9 m/s.
    - no observation -> zero, and the next step starts from rest again.
    """

    def run(dist: float, dt: float = 10.0) -> tuple[float, float, float, float]:
        return _cmd(PurePursuit(CFG).command(_north_obs(dist), 5.0, 2.5, dt))

    _approx(run(5.5), (0.4, 0.0, 0.0, 0.0))
    _approx(run(5.25), ZERO)
    _approx(run(5.26), (0.208, 0.0, 0.0, 0.0))
    _approx(run(10.0), (2.5, 0.0, 0.0, 0.0))
    law = PurePursuit(CFG)
    got = [_cmd(law.command(_north_obs(10.0), 5.0, 2.5, dt))[0] for dt in (0.1, 0.1, 0.25)]
    _approx(got, (0.2, 0.4, 0.9))
    _approx(_cmd(law.command(None, 5.0, 2.5, 0.1)), ZERO)
    _approx(_cmd(law.command(_north_obs(10.0), 5.0, 2.5, 0.1)), (0.2, 0.0, 0.0, 0.0))


def test_g3_limiter_dt_from_step_stamps_and_resets_on_t07_t09_and_clear() -> None:
    """[G3], [G10]: the limiter takes dt from consecutive step stamps and
    v_(k-1) resets to zero on T07, T09, and when degradation clears.

    Hand: target 10 m north (principal point, w = 100, W = 1), d_s 5 ->
    Kp q = 4 -> clamped 2.5 m/s north; a_max = 2.
    - ACQUIRING step at 1100, rel_alt 12 vs search_alt 10: v_D = 0.5*2 = 1.0.
    - T07, ENGAGED steps at 1200, 1300, 1500 (dt 0.1, 0.1, 0.2): 0.2, 0.4, 0.8 north,
      v_D 0 (from rest, not from the ACQUIRING (0, 0, 1)).
    - T08 then T09 between steps; step at 1600 (dt 0.1): 0.2 (not 1.0).
    - degraded step at 1700: zero; clear step at 1800 (dt 0.1): 0.2 (not 0.4).
    """
    g = _guidance()
    fc = _steady(0, 3000)
    acq = _view(S.ACQUIRING, candidate=ID)
    eng = _view(S.ENGAGED, engaged=ID)
    g.on_track(_pkt(t_cap=1000), 1010, acq, fc(1010))
    _approx(_cmd(g.step(1100, acq, fc(1100), _snap(1100, rel_alt=12.0))[0]), (0.0, 0.0, 1.0, 0.0))
    got = [_cmd(g.step(t, eng, fc(t), _snap(t))[0]) for t in (1200, 1300, 1500)]
    _approx([c[0] for c in got], (0.2, 0.4, 0.8))
    _approx([c[2] for c in got], (0.0, 0.0, 0.0))
    coast = _pkt(t_cap=1520, state=TrackState.COASTING, hits=0, misses=1)
    g.on_track(coast, 1530, _view(S.COASTING, engaged=ID), fc(1530))
    g.on_track(_pkt(t_cap=1560, hits=1), 1570, eng, fc(1570))
    _approx(_cmd(g.step(1600, eng, fc(1600), _snap(1600))[0]), (0.2, 0.0, 0.0, 0.0))
    _approx(_cmd(g.step(1700, eng, fc(1700), _snap(1700, degraded=True))[0]), ZERO)
    _approx(_cmd(g.step(1800, eng, fc(1800), _snap(1800))[0]), (0.2, 0.0, 0.0, 0.0))


def test_g3_yaw_law_sign_clamp_and_azimuth_against_yaw_now() -> None:
    """[G3], [C4]: az = wrap_pi(atan2(los_E, los_N) - yaw_now), yaw_now the
    newest sample; yaw_rate = clamp(1.5 az, +-90 deg/s); az > 0 (target right)
    turns the nose right (positive). Checked in ACQUIRING (rel_alt = search_alt).

    Hand (los taken at t_cap = 1000, yaw_now from the sample at 1100):
    - u = cx + f, yaw 0 -> 0: az 45 deg -> 67.5 deg/s = +1.178097 rad/s.
    - u = cx - f -> az -45 deg -> -1.178097.
    - u = cx + f, yaw 0 at t_cap, 30 deg now: az 15 deg -> 22.5 deg/s = 0.392699.
    - u = cx + f, yaw 0 at t_cap, -45 deg now: az 90 deg -> 135 deg/s, clamped to
      90 deg/s = 1.570796.
    - principal point, yaw 170 deg at t_cap, -170 deg now: az = wrap(340) =
      -20 deg -> -30 deg/s = -0.523599 (without the wrap: +90 deg/s).
    """
    cases = [
        (CX + F, 0.0, 0.0, 67.5 * DEG),
        (CX - F, 0.0, 0.0, -67.5 * DEG),
        (CX + F, 0.0, 30.0, 22.5 * DEG),
        (CX + F, 0.0, -45.0, 90.0 * DEG),
        (CX, 170.0, -170.0, -30.0 * DEG),
    ]
    acq = _view(S.ACQUIRING, candidate=ID)
    for u, yaw_cap, yaw_now, want in cases:
        g = _guidance()
        fc = _Fc(_att(1000, yaw=yaw_cap * DEG), _att(1100, yaw=yaw_now * DEG))
        g.on_track(_pkt(t_cap=1000, u=u), 1010, acq, fc(1010))
        _approx(_cmd(g.step(1100, acq, fc(1100), _snap(1100))[0]), (0.0, 0.0, 0.0, want))


# ---------------------------------------------------------------------------
# [G4] commit gate
# ---------------------------------------------------------------------------


def _gate(
    pkt: TrackPacket,
    *,
    trial: PrimeParams = TOUCH,
    fc: _Fc | None = None,
    t_ms: int = 1010,
    state: MissionState = S.ENGAGED,
) -> list:
    g = _guidance()
    view = _view(state, trial, engaged=ID, candidate=ID)
    return g.on_track(pkt, t_ms, view, (fc if fc is not None else _steady(0, 3000))(t_ms))


def test_g4_commit_gate_truth_table() -> None:
    """[G4], [G1a], [G8]: commit when w/1920 >= alpha AND hypot(offset) <=
    beta*1920 AND confirmed AND hits >= k AND attitude not degraded; each
    condition alone blocks; only in ENGAGED, touch trials.

    Hand (alpha 0.4 -> 768 px, beta 0.1 -> 192 px, k 5): the base packet is
    centered, w = 800 (0.4167), confirmed, hits 5, attitude fresh -> commits.
    Alone: w = 700 (0.3646) blocks; u = cx + 200 (200 > 192) blocks; tentative
    or coasting blocks; hits 4 blocks; t_cap 1000 ms before the first sample
    (packet degraded) blocks; input stamp 200 ms after the newest sample ([F3]
    at the stamp) blocks; ACQUIRING (candidate) does not commit.
    """
    base = {"w": 800.0, "hits": 5}
    assert len(_gate(_pkt(**base))) == 1
    assert _gate(_pkt(w=700.0, hits=5)) == []
    assert _gate(_pkt(u=CX + 200.0, **base)) == []
    assert _gate(_pkt(state=TrackState.TENTATIVE, **base)) == []
    assert _gate(_pkt(state=TrackState.COASTING, **base)) == []
    assert _gate(_pkt(w=800.0, hits=4)) == []
    assert _gate(_pkt(**base), fc=_steady(2000, 3000), t_ms=2010) == []
    assert _gate(_pkt(**base), fc=_steady(0, 1000), t_ms=1200) == []
    assert _gate(_pkt(**base), state=S.ACQUIRING) == []


def test_g4_alpha_and_beta_boundaries() -> None:
    """[G4] discrimination on the load-bearing thresholds (>= alpha, <= beta).

    Hand: alpha 0.4 * 1920 = 768 px: w = 768 commits, w = 767.5 does not.
    beta 0.1 * 1920 = 192 px (w = 800): u = cx + 192 commits, cx + 192.5 does not.
    """
    assert len(_gate(_pkt(w=768.0, hits=5))) == 1
    assert _gate(_pkt(w=767.5, hits=5)) == []
    assert len(_gate(_pkt(u=CX + 192.0, w=800.0, hits=5))) == 1
    assert _gate(_pkt(u=CX + 192.5, w=800.0, hits=5)) == []


def test_g4_g6_v_d11_commit_gate_and_miss_use_the_undistorted_box() -> None:
    """[G4], [G6], [G2], V-D11: the fill clause, the logged depth and the miss use the
    undistorted box.

    Hand, k1 = -0.3, f = 1000: a centered pinhole box 800 px wide has a raw width of
    2 * 1000 * 0.4 (1 - 0.3 * 0.16) = 761.6 px. Read raw, 761.6 / 1920 = 0.3967 < alpha
    0.4: no commit (the E1 camera). Undistorted, 800 / 1920 = 0.4167: commits, with
    Z = f W / w = 1000 * 1 / 800 = 1.25 m and a zero miss (centered).
    """
    from skyweave2.drone.camera import CameraModel as Cam

    pkt = _pkt(w=761.6, hits=5)
    assert _gate(pkt) == []  # E1 camera: raw fill below alpha
    g = Guidance(Cam(dist=(-0.3, 0.0, 0.0, 0.0, 0.0)), CFG, make_law("pure_pursuit", CFG))
    view = _view(S.ENGAGED, TOUCH, engaged=ID, candidate=ID)
    (ev,) = g.on_track(pkt, 1010, view, _steady(0, 3000)(1010))
    assert ev.kind is GuidanceEventKind.COMMIT
    assert ev.z_m == pytest.approx(1.25, abs=1e-9)
    _approx(ev.miss_m, (0.0, 0.0))


def test_g4_commits_exactly_once_and_never_in_standoff() -> None:
    """[G4]: at most one commit per pass; standoff trials never commit.

    Hand: the base qualifying packet (w = 800, centered, hits 5) arrives five
    times: one commit event, at the first packet's input stamp 1010.
    """
    view = _view(S.ENGAGED, TOUCH, engaged=ID)
    g, fc = _guidance(), _steady(0, 3000)
    events = []
    for i in range(5):
        t = 1010 + 20 * i
        events += g.on_track(_pkt(t_cap=1000 + 20 * i, w=800.0, hits=5 + i), t, view, fc(t))
    assert [(e.kind, e.t_ms) for e in events] == [(GuidanceEventKind.COMMIT, 1010)]
    g, fc = _guidance(), _steady(0, 3000)
    sview = _view(S.ENGAGED, STANDOFF, engaged=ID)
    for i in range(5):
        t = 1010 + 20 * i
        pkt = _pkt(t_cap=1000 + 20 * i, w=800.0, hits=5 + i)
        assert g.on_track(pkt, t, sview, fc(t)) == []


def test_g6_commit_event_carries_the_miss_vector() -> None:
    """[G6], [G4]: the commit event carries id, t_cap, miss_m, z_m.

    Hand: alpha 0.05 (96 px <= w = 100), eps = (10, -5) px (11.2 <= 192),
    Z = 1000 * 1 / 100 = 10 m -> miss = (0.1, -0.05) m; stamp = input 1010,
    t_cap 1000.
    """
    trial = PrimeParams(trial_type=TrialType.TOUCH, alpha=0.05)
    (ev,) = _gate(_pkt(u=CX + 10.0, v=CY - 5.0, w=100.0, hits=5), trial=trial)
    assert (ev.kind, ev.t_ms, ev.track_id, ev.t_cap) == (GuidanceEventKind.COMMIT, 1010, ID, 1000)
    assert ev.z_m == pytest.approx(10.0)
    assert ev.miss_m is not None
    _approx(ev.miss_m, (0.1, -0.05))


# ---------------------------------------------------------------------------
# [G5] terminal segment
# ---------------------------------------------------------------------------


def test_g5_terminal_timing_from_commit_stamp() -> None:
    """[G5]: fly v_c c/|c| for |c|/v_c + t_overrun, brake t_brake, climb
    v_climb for t_climb, then pass_done once; yaw rate 0; timed from the
    commit stamp; track packets ignored; attitude degradation ignored.

    Hand: touch trial alpha 0.2 (384 px <= w = 400), centered, yaw 90 deg ->
    Z = r = 1000/400 = 2.5 m, c = (0, 2.5, 0) east, v_c = v_max = 2.5 ->
    fly (0, 2.5, 0) for 2.5/2.5 + 0.5 = 1.5 s, brake to 2.5 s, climb
    (0, 0, -1.5) to 4.5 s. Commit stamp 10000 (t_cap 9950): fly at 11499,
    brake at 11500..12499, climb at 12500..14499, pass_done at 14500 and not
    again at 14600. Timing from t_cap would brake already at 11450.
    """
    trial = PrimeParams(trial_type=TrialType.TOUCH, alpha=0.2)
    g = _guidance()
    fc = _steady(9000, 10_100, yaw=90 * DEG)
    (ev,) = g.on_track(
        _pkt(t_cap=9950, w=400.0, hits=5), 10_000, _view(S.ENGAGED, trial, engaged=ID), fc(10_000)
    )
    assert ev.kind is GuidanceEventKind.COMMIT
    rec = g.last_commit
    assert rec is not None and (rec.t_ms, rec.v_close, rec.t_fly_s) == (10_000, 2.5, 1.5)
    _approx(rec.contact_ned, (0.0, 2.5, 0.0))

    touch = _view(S.TOUCH, trial, engaged=ID)
    blind = VehicleState(LINK)  # no ATTITUDE frames: degraded everywhere, ignored in TOUCH
    other = _pkt(t_cap=10_150, u=CX + F, w=900.0, hits=9)
    assert g.on_track(other, 10_160, touch, fc(10_160)) == []
    fly, brake, climb = (0.0, 2.5, 0.0, 0.0), ZERO, (0.0, 0.0, -1.5, 0.0)
    plan = [
        (10_100, fly),
        (11_449, fly),
        (11_499, fly),
        (11_500, brake),
        (12_499, brake),
        (12_500, climb),
        (14_499, climb),
    ]
    for t, want in plan:
        cmd, events = g.step(t, touch, blind, _snap(t, degraded=True))
        _approx(_cmd(cmd), want)
        assert events == []
    cmd, events = g.step(14_500, touch, blind, _snap(14_500))
    _approx(_cmd(cmd), ZERO)
    assert [(e.kind, e.t_ms) for e in events] == [(GuidanceEventKind.PASS_DONE, 14_500)]
    assert g.step(14_600, touch, blind, _snap(14_600))[1] == []


def test_g5_terminal_resets_outside_touch() -> None:
    """[G5], [G10]: the segment resets when the mission leaves TOUCH (an abort
    mid-pass): the exit state gets zero setpoints and no pass_done ever comes.

    Hand: same commit as the timing test (fly 1.5 s, done at 4.5 s); abort at
    10500; steps in ABORT to 16000 output zero and emit nothing.
    """
    trial = PrimeParams(trial_type=TrialType.TOUCH, alpha=0.2)
    g = _guidance()
    fc = _steady(9000, 10_100)
    eng = _view(S.ENGAGED, trial, engaged=ID)
    g.on_track(_pkt(t_cap=9950, w=400.0, hits=5), 10_000, eng, fc(10_000))
    g.step(10_100, _view(S.TOUCH, trial, engaged=ID), fc(10_100), _snap(10_100))
    abort = _view(S.ABORT, trial, engaged=ID)
    for t in range(10_500, 16_001, 500):
        cmd, events = g.step(t, abort, fc(t), _snap(t))
        _approx(_cmd(cmd), ZERO)
        assert events == []


# ---------------------------------------------------------------------------
# [G7] standoff hold
# ---------------------------------------------------------------------------


def _hold_events(
    d_s: float,
    *,
    coast: tuple[int, ...] = (),
    coast_state: MissionState = S.COASTING,
    far: tuple[int, ...] = (),
    no_attitude: tuple[int, int] | None = None,
    dead_at: int | None = None,
    until: int = 16_000,
) -> list[tuple[GuidanceEventKind, int]]:
    """Engaged-track packets every 100 ms (input stamp t, t_cap t - 20) of a
    level target 5 m north (principal point, w = 200, W = 1), seen in ENGAGED.

    - ``coast``: the packets at these stamps are coasting, seen with the
      mission in ``coast_state``.
    - ``far``: the packets at these stamps show the target 10 m north (w = 100).
    - ``no_attitude``: the FC sends no ATTITUDE frame strictly between these
      two stamps ([F3]).
    - ``dead_at``: the packet at this stamp is the track's final one ([P2a],
      misses = coast_cap + 1 = 21), seen after T10 (``LOST``, no engaged id).
    """
    trial = PrimeParams(trial_type=TrialType.STANDOFF, d_s=d_s)
    g = _guidance()
    gap = no_attitude or (0, 0)
    fc = _Fc(*(_att(t) for t in range(-100, until + 1, 20) if not gap[0] < t < gap[1]))
    eng, coasting = _view(S.ENGAGED, trial, engaged=ID), _view(coast_state, trial, engaged=ID)
    out = []
    for t in range(0, until + 1, 100):
        if t == dead_at:
            pkt = _pkt(t_cap=t - 20, w=200.0, state=TrackState.COASTING, hits=0, misses=21)
            view = _view(S.LOST, trial)
        elif t in coast:
            pkt = _pkt(t_cap=t - 20, w=200.0, state=TrackState.COASTING, hits=0, misses=1)
            view = coasting
        else:
            pkt, view = _pkt(t_cap=t - 20, w=100.0 if t in far else 200.0), eng
        out += [(e.kind, e.t_ms) for e in g.on_track(pkt, t, view, fc(t))]
    return out


def test_g7_hold_complete_after_hold_time_and_tolerance_boundary() -> None:
    """[G7]: hold_complete once the clock, started at an engaged-track packet
    in ENGAGED with |q| <= hold_tol_m, has run hold_time_s; no dropout here.

    Hand: target 5 m north, d_s 4.5 -> |q| = 0.5 <= 1: first in-tolerance
    packet at 0 -> hold_complete at 10000 (not 9900), exactly once.
    Tolerance boundary: d_s 4.0 -> |q| = 1.0 holds (event at 10000);
    d_s 3.99 -> |q| = 1.01 never holds.
    """
    hold = GuidanceEventKind.HOLD_COMPLETE
    assert _hold_events(4.5) == [(hold, 10_000)]
    assert _hold_events(4.0, until=11_000) == [(hold, 10_000)]
    assert _hold_events(3.99, until=11_000) == []


def test_g7_e1d14_hold_clock_runs_through_coasting() -> None:
    """[G7], E1-D14 (closes E1-F16): the hold clock keeps running while the
    engaged track coasts, and hold_complete comes only on a real (non-coasting)
    engaged-track packet in ENGAGED.

    Hand (target 5 m north, d_s 4.5, |q| = 0.5; the clock starts at 0, so it
    has run hold_time_s = 10 s at 10000):
    - coasting packets at 5000..5300 (mission COASTING), confirmed again at
      5400: hold_complete at 10000, the same stamp as with no dropout (the
      clause before E1-D14 restarted the clock: 15400).
    - coasting packets at 9900..10200: the time has run at 10000, but no
      coasting packet completes the hold; the next real packet, 10300, does.
    - a coasting packet seen with the mission still in ENGAGED (T07 fired on
      it, so T08 could not, [M4]) neither stops nor completes the hold: one at
      5000 -> 10000; one at 10000 -> 10100.
    """
    hold = GuidanceEventKind.HOLD_COMPLETE
    assert _hold_events(4.5, coast=(5_000, 5_100, 5_200, 5_300)) == [(hold, 10_000)]
    assert _hold_events(4.5, coast=(9_900, 10_000, 10_100, 10_200)) == [(hold, 10_300)]
    assert _hold_events(4.5, coast=(5_000,), coast_state=S.ENGAGED) == [(hold, 10_000)]
    assert _hold_events(4.5, coast=(10_000,), coast_state=S.ENGAGED) == [(hold, 10_100)]


def test_g7_e1d14_hold_clock_restarts_on_tolerance_attitude_and_loss() -> None:
    """[G7], E1-D14, [G1a]: the clock stops, and a later hold starts from zero,
    when an engaged-track packet in ENGAGED has |q| > hold_tol_m, when attitude
    is degraded, or when the state is neither ENGAGED nor COASTING.

    Hand (target 5 m north, d_s 4.5; clock from 0; each break is at 5000 and
    the next good packet, 5100, restarts the clock -> hold_complete at 15100):
    - tolerance: the packet at 5000 has w = 100 -> Z = 10 m, |q| = 5.5 > 1.
    - attitude, in ENGAGED: no ATTITUDE frame between 4800 and 5100. At 4900
      the newest sample is 100 ms old (not "more than" attitude_bound_ms); at
      5000 it is 200 ms old: degraded. At 5100 a fresh sample is in.
    - attitude, while coasting: the same gap with a coasting packet at 5000
      (mission COASTING). Without the gap that packet leaves the clock running
      (test above); with it the clock stops.
    - LOST: the packet at 5000 is the track's final one; the mission is in
      LOST when guidance sees it (T10).
    """
    hold = GuidanceEventKind.HOLD_COMPLETE
    assert _hold_events(4.5, far=(5_000,)) == [(hold, 15_100)]
    assert _hold_events(4.5, no_attitude=(4_800, 5_100)) == [(hold, 15_100)]
    assert _hold_events(4.5, no_attitude=(4_800, 5_100), coast=(5_000,)) == [(hold, 15_100)]
    assert _hold_events(4.5, dead_at=5_000) == [(hold, 15_100)]


_HOLD_BOX = Box(x=CX - 100.0, y=CY - 100.0, w=200.0, h=200.0, conf=0.9)
"""A level target 5 m north of a level, north-facing vehicle (W = 1 m)."""


def _closed_loop_hold(dropout: range) -> list[tuple[int, str]]:
    """One standoff trial (d_s 4.5 m) through the real core: tracker, mission
    and guidance wired as in production ([R3], E2-D5). Returns the mission's
    events as ``(stamp, name)``, read from the mission state packets.

    Inputs on a 10 ms grid from board ms 1000: FC frames every 20 ms (ATTITUDE;
    every 200 ms also HEARTBEAT, EXTENDED_SYS_STATE and GLOBAL_POSITION_INT),
    a UI poll every 1000 ms, a tick every 50 ms. The pilot's switch is in
    STABILIZE until 2000, then GUIDED (T03). The vehicle "takes off" at once:
    armed, in the air at 10 m, as soon as the mission has left PRIMED. It never
    moves and the target never moves, so every detection is ``_HOLD_BOX``.
    Detection frames: t_cap every 20 ms from 3000, received 10 ms later;
    frames with t_cap in ``dropout`` have no box. The human approves 1100 ms
    after each ``candidate:`` event ([M8]: settle 1000 ms).
    """
    core = CompanionCore(CoreConfig().with_tracker(1_000))
    trial = PrimeParams(trial_type=TrialType.STANDOFF, d_s=4.5)
    events: list[tuple[int, str]] = []
    approve_at: list[int] = []

    def take(out: Any) -> None:
        for pkt in out.mission_states:
            for ev in pkt.events:
                events.append((ev.t, ev.name))
                if ev.name.startswith("candidate:"):
                    approve_at.append(ev.t + 1_100)

    def command(t: int, name: CommandName, params: Any = None) -> None:
        cmd = CommandPacket(cmd_id=f"ui-{t}", token="test-token", command=name, params=params)
        take(core.on_command(cmd, True, t))

    for t in range(1_000, 20_500, 10):
        if t % 20 == 0:
            flying = core.mission.state not in (None, S.PRIMED)
            msgs = [FC.attitude_encode(t + FC_BOOT_MS, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)]
            if t % 200 == 0:
                base = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
                if flying:
                    base |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
                landed = LandedState.IN_AIR if flying else LandedState.ON_GROUND
                rel_alt_mm = 10_000 if flying else 0
                msgs += [
                    FC.heartbeat_encode(
                        mavlink2.MAV_TYPE_QUADROTOR,
                        mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA,
                        base,
                        4 if t >= 2_000 else 0,  # GUIDED, STABILIZE
                        mavlink2.MAV_STATE_ACTIVE,
                    ),
                    FC.extended_sys_state_encode(0, int(landed)),
                    FC.global_position_int_encode(
                        t + FC_BOOT_MS, 0, 0, rel_alt_mm, rel_alt_mm, 0, 0, 0, 0
                    ),
                ]
            core.on_mavlink_rx(b"".join(bytes(m.pack(FC)) for m in msgs), t)
        if t % 1_000 == 0:
            take(core.on_ground_heartbeat(t))
        if t == 1_300:
            command(t, CommandName.PRIME, trial.to_obj())
        if t in approve_at:
            command(t, CommandName.APPROVE_ENGAGE)
        if t % 20 == 10 and t >= 3_010:
            t_cap = t - 10
            boxes = () if t_cap in dropout else (_HOLD_BOX,)
            det = DetectionPacket(t_cap=t_cap, frame_seq=t_cap // 20, boxes=boxes)
            take(core.on_detection(det, t))
        if t % 50 == 0:
            take(core.on_tick(t))
    return events


def test_g7_e1d14_closed_loop_hold_survives_a_short_dropout_and_restarts_after_lost() -> None:
    """[G7], E1-D14, with T08/T09/T10 and [P2a] through the real tracker,
    mission and guidance: a detection dropout shorter than coast_cap does not
    restart the hold clock; one longer than coast_cap (LOST) does.

    Hand: the track confirms on its third frame (t_cap 3040, received 3050):
    candidate at 3050, approve and T07 at 4150. The detection received at 4150
    (after the approve) gives the first engaged-track packet in ENGAGED, in
    tolerance (|q| = 0.5 m): the clock starts at 4150 and has run 10 s at
    14150, where a frame arrives.
    - no dropout: hold_complete, then T12, at 14150.
    - 10 frames without a box (t_cap 8000..8180, coast_cap 20): T08 at 8010,
      T09 at 8210 (t_cap 8200), and hold_complete still at 14150 (the clause
      before E1-D14: 18210).
    - 30 frames without a box (t_cap 8000..8580): the 21st miss (t_cap 8400)
      is the final packet, T10 at 8410. Frames resume at t_cap 8600; the new
      track confirms at 8650, approve and T07 at 9750, the clock starts from
      zero at the packet received at 9750: hold_complete at 19750.
    """
    keep = (
        "transition:ENGAGED->COASTING",
        "transition:COASTING->ENGAGED",
        "transition:COASTING->LOST",
        "hold_complete",
        "transition:ENGAGED->COMPLETE",
    )

    def run(dropout: range) -> list[tuple[int, str]]:
        return [(t, name) for t, name in _closed_loop_hold(dropout) if name in keep]

    done = [(14_150, "hold_complete"), (14_150, "transition:ENGAGED->COMPLETE")]
    assert run(range(0)) == done
    assert run(range(8_000, 8_200, 20)) == [
        (8_010, "transition:ENGAGED->COASTING"),
        (8_210, "transition:COASTING->ENGAGED"),
        *done,
    ]
    assert run(range(8_000, 8_600, 20)) == [
        (8_010, "transition:ENGAGED->COASTING"),
        (8_410, "transition:COASTING->LOST"),
        (19_750, "hold_complete"),
        (19_750, "transition:ENGAGED->COMPLETE"),
    ]


# ---------------------------------------------------------------------------
# [G8] degraded, [G9] lock, [G10] per-state output, [G11] cadence
# ---------------------------------------------------------------------------


def test_g8_degraded_attitude_commands_zero() -> None:
    """[G8], [G1a]: in SEARCH, ACQUIRING, ENGAGED, COASTING a degraded step
    commands zero velocity and yaw rate 0: [F3] at the step (snapshot flag, or
    no sample within 100 ms of the stamp) or the used packet degraded.

    Hand: rel_alt 14 vs search_alt 10 would give v_D = clamp(2.0) = 1.0 and the
    target at u = cx + f a yaw rate of 1.178 rad/s; each degraded variant
    gives (0, 0, 0, 0). The undegraded SEARCH step is (0, 0, 1.0, pi/4).
    """
    states = {
        S.SEARCH: _view(S.SEARCH),
        S.ACQUIRING: _view(S.ACQUIRING, candidate=ID),
        S.ENGAGED: _view(S.ENGAGED, engaged=ID),
        S.COASTING: _view(S.COASTING, engaged=ID),
    }
    # frames over [0, 2000] with the snapshot flag set, or frames over [0, 1000]
    # (step at 1500: the newest sample is 500 ms old)
    for state, view in states.items():
        for last_frame, degraded in ((2000, True), (1000, False)):
            g, fc = _guidance(), _steady(0, last_frame)
            pkt_state = TrackState.COASTING if state is S.COASTING else TrackState.CONFIRMED
            g.on_track(_pkt(t_cap=1000, u=CX + F, state=pkt_state), 1010, view, fc(1010))
            cmd, _ = g.step(1500, view, fc(1500), _snap(1500, rel_alt=14.0, degraded=degraded))
            _approx(_cmd(cmd), ZERO)
    for state in (S.ACQUIRING, S.ENGAGED, S.COASTING):
        g, view = _guidance(), states[state]
        late = _steady(2000, 3000)  # packet t_cap 1000: 1000 ms before the first sample
        g.on_track(_pkt(t_cap=1000, u=CX + F), 2010, view, late(2010))
        _approx(_cmd(g.step(2100, view, late(2100), _snap(2100, rel_alt=14.0))[0]), ZERO)
    fresh = _steady(0, 2000)(1500)
    cmd, _ = _guidance().step(1500, states[S.SEARCH], fresh, _snap(1500, rel_alt=14.0))
    _approx(_cmd(cmd), (0.0, 0.0, 1.0, math.pi / 4))


def test_g9_other_track_ids_are_ignored() -> None:
    """[G9], [M7]: only the engaged id (ENGAGED, COASTING) or the candidate
    (ACQUIRING) is consumed; a better-looking other track changes nothing.

    Hand: engaged 7 is 10 m north (centered, w = 100): with s_touch 1.002 m,
    Kp q = 7.2 -> 2.5 m/s, rate limited from rest over the 100 ms since the
    previous step to (0.2, 0, 0), yaw 0. Track 8, centered with w = 900 and
    hits 50, meets every image-space commit condition: no event, command
    unchanged. In ACQUIRING with candidate 7 centered, track 8 at 45 deg right
    leaves the yaw rate at 0.
    """
    eng = _view(S.ENGAGED, TOUCH, engaged=ID)
    g, fc = _guidance(), _steady(0, 2000)
    g.step(1000, _view(S.ACQUIRING, TOUCH, candidate=ID), fc(1000), _snap(1000))
    assert g.on_track(_pkt(t_cap=1000), 1010, eng, fc(1010)) == []
    assert g.on_track(_pkt(tid=8, t_cap=1000, w=900.0, hits=50), 1010, eng, fc(1010)) == []
    _approx(_cmd(g.step(1100, eng, fc(1100), _snap(1100))[0]), (0.2, 0.0, 0.0, 0.0))
    acq = _view(S.ACQUIRING, candidate=ID)
    g, fc = _guidance(), _steady(0, 2000)
    g.on_track(_pkt(t_cap=1000), 1010, acq, fc(1010))
    g.on_track(_pkt(tid=8, t_cap=1000, u=CX + F), 1010, acq, fc(1010))
    _approx(_cmd(g.step(1100, acq, fc(1100), _snap(1100))[0]), ZERO)


def test_g10_per_state_outputs() -> None:
    """[G10]: every command carries an explicit yaw rate; per-state output.

    Hand (search_alt 10, K_alt 0.5, v_alt_max 1):
    - SEARCH: rel_alt 11 -> v_D = +0.5 (above -> descend, positive down);
      14 -> clamp(2.0) = 1.0; 7 -> clamp(-1.5) = -1.0; unknown -> 0; yaw
      rate = search_yaw_rate = 45 deg/s = pi/4.
    - ACQUIRING, candidate at u = cx + f (az 45 deg), rel_alt 11:
      (0, 0, 0.5, 1.178097).
    - COASTING on the coasting prediction at az 45 deg: (0, 0, 0, 1.178097).
    - LOST: zero.
    - ABORT, COMPLETE, MISS, RETURN, LAND: zero while link up and GUIDED; no
      setpoint in RTL or with the link down.
    - unprimed, PRIMED, LAUNCH: no setpoint.
    """
    at_1100 = _steady(0, 2000)(1100)  # the FC stream as of a step at 1100
    search = _view(S.SEARCH)
    for rel_alt, vd in ((11.0, 0.5), (14.0, 1.0), (7.0, -1.0), (None, 0.0)):
        cmd, _ = _guidance().step(1100, search, at_1100, _snap(1100, rel_alt=rel_alt))
        _approx(_cmd(cmd), (0.0, 0.0, vd, math.pi / 4))

    yaw45 = 1.5 * 45 * DEG
    acq = _view(S.ACQUIRING, candidate=ID)
    g, fc = _guidance(), _steady(0, 2000)
    g.on_track(_pkt(t_cap=1000, u=CX + F), 1010, acq, fc(1010))
    cmd, _ = g.step(1100, acq, fc(1100), _snap(1100, rel_alt=11.0))
    _approx(_cmd(cmd), (0.0, 0.0, 0.5, yaw45))
    coast = _view(S.COASTING, engaged=ID)
    g, fc = _guidance(), _steady(0, 2000)
    pkt = _pkt(t_cap=1000, u=CX + F, state=TrackState.COASTING, hits=0, misses=2)
    g.on_track(pkt, 1010, coast, fc(1010))
    cmd, _ = g.step(1100, coast, fc(1100), _snap(1100, rel_alt=11.0))
    _approx(_cmd(cmd), (0.0, 0.0, 0.0, yaw45))

    _approx(_cmd(_guidance().step(1100, _view(S.LOST), at_1100, _snap(1100))[0]), ZERO)
    for state in (S.ABORT, S.COMPLETE, S.MISS, S.RETURN, S.LAND):
        view = _view(state)
        _approx(_cmd(_guidance().step(1100, view, at_1100, _snap(1100))[0]), ZERO)
        assert _guidance().step(1100, view, at_1100, _snap(1100, mode="RTL")) == (None, [])
        assert _guidance().step(1100, view, at_1100, _snap(1100, link=False)) == (None, [])
    assert _guidance().step(1100, _view(None, None), at_1100, _snap(1100)) == (None, [])
    for state in (S.PRIMED, S.LAUNCH):
        assert _guidance().step(1100, _view(state), at_1100, _snap(1100)) == (None, [])


def test_g11_setpoint_cadence() -> None:
    """[G11]: a setpoint step is a tick at least 1000 / setpoint_hz ms after the
    previous step. Hand: 10 Hz -> 100 ms: after a step at 1000, ticks at 1050
    and 1099 are not steps; 1100 is."""
    g, fc = _guidance(), _steady(0, 2000)
    assert g.step_due(1000)
    g.step(1000, _view(S.LOST), fc(1000), _snap(1000))
    assert not g.step_due(1050) and not g.step_due(1099)
    assert g.step_due(1100)


# ---------------------------------------------------------------------------
# [G12] trial speed cap (E1-D13)
# ---------------------------------------------------------------------------


def test_g12_e1d13_trial_v_max_caps_altitude_hold_and_terminal_climb() -> None:
    """[G12], [G10], [G5], E1-D13 (closes E1-F15): the altitude hold clamps at
    +-min(v_alt_max, v_max) and the terminal climb flies min(v_climb, v_max).

    Hand (search_alt 10, K_alt 0.5, v_alt_max 1.0, v_climb 1.5):
    - v_max 0.5: both capped at 0.5. v_max 1.2: altitude hold 1.0, climb 1.2.
      v_max 2.5 (the §9 default, the E1 gate's prime): 1.0 and 1.5, the values
      before E1-D13.
    - SEARCH: rel_alt 14 -> K_alt * 4 = 2.0 -> +cap; rel_alt 7 -> -1.5 -> -cap;
      rel_alt 10.6 -> 0.3, under every cap; yaw rate 45 deg/s.
    - ACQUIRING, candidate at the principal point, rel_alt 14: (0, 0, +cap, 0).
    - Terminal: touch trial alpha 0.2, centered w = 400 -> r = 2.5 m north,
      commit stamp 10000. Fly (v_max, 0, 0) for 2.5 / v_max + 0.5 s, brake 1 s,
      climb 2 s. v_max 0.5: climb over 6.5..8.5 s, sampled at 17000; v_max
      1.2: 3.583..5.583 s, sampled at 14000; v_max 2.5: 2.5..4.5 s, at 13000.
    """
    for v_max, alt_cap, climb, t_climb in (
        (0.5, 0.5, 0.5, 17_000),
        (1.2, 1.0, 1.2, 14_000),
        (2.5, 1.0, 1.5, 13_000),
    ):
        standoff = PrimeParams(trial_type=TrialType.STANDOFF, v_max=v_max)
        at_1100 = _steady(0, 2000)(1100)
        search = _view(S.SEARCH, standoff)
        for rel_alt, vd in ((14.0, alt_cap), (7.0, -alt_cap), (10.6, 0.3)):
            cmd, _ = _guidance().step(1100, search, at_1100, _snap(1100, rel_alt=rel_alt))
            _approx(_cmd(cmd), (0.0, 0.0, vd, math.pi / 4))
        acq = _view(S.ACQUIRING, standoff, candidate=ID)
        g, fc = _guidance(), _steady(0, 2000)
        g.on_track(_pkt(t_cap=1000), 1010, acq, fc(1010))
        cmd, _ = g.step(1100, acq, fc(1100), _snap(1100, rel_alt=14.0))
        _approx(_cmd(cmd), (0.0, 0.0, alt_cap, 0.0))

        touch = PrimeParams(trial_type=TrialType.TOUCH, alpha=0.2, v_max=v_max)
        g, fc = _guidance(), _steady(9000, 10_100)
        eng, tch = _view(S.ENGAGED, touch, engaged=ID), _view(S.TOUCH, touch, engaged=ID)
        (ev,) = g.on_track(_pkt(t_cap=9950, w=400.0, hits=5), 10_000, eng, fc(10_000))
        assert ev.kind is GuidanceEventKind.COMMIT
        _approx(_cmd(g.step(10_100, tch, fc(10_100), _snap(10_100))[0]), (v_max, 0.0, 0.0, 0.0))
        cmd, events = g.step(t_climb, tch, fc(t_climb), _snap(t_climb))
        _approx(_cmd(cmd), (0.0, 0.0, -climb, 0.0))
        assert events == []


def _speeds_by_state(trial: PrimeParams) -> dict[MissionState, list[float]]:
    """One touch trial through every mission state that sends setpoints; the
    3D speed of each command guidance outputs, by state.

    The target is 10 m north and 5 m up (v = cy - 500, w = 100), so the
    pursuit command has a vertical part: Kp q = 0.8 (10 - 1.002, 0, -5), about
    8.2 m/s before the clamp. The altitude is far off (30 m, then 0 m, against
    search_alt 10). ENGAGED steps are 1 s apart (a_max 2 m/s^2), so the
    limiter lets the command reach any v_max up to 5 m/s within four steps.
    The commit packet is centered with w = 800 (r = 1.25 m); TOUCH steps every
    100 ms cover fly, brake, climb and pass_done for every v_max >= 0.3.
    """
    g = _guidance()
    fc = _Fc(*(_att(t) for t in range(0, 20_001, 50)))
    out: dict[MissionState, list[float]] = {}

    def step(t: int, state: MissionState, *, rel_alt: float | None = 10.0, **ids: int) -> list:
        cmd, events = g.step(t, _view(state, trial, **ids), fc(t), _snap(t, rel_alt=rel_alt))
        assert cmd is not None
        out.setdefault(state, []).append(math.sqrt(cmd.vn**2 + cmd.ve**2 + cmd.vd**2))
        return events

    for t, rel_alt in ((1000, 30.0), (1100, 0.0), (1200, None)):
        step(t, S.SEARCH, rel_alt=rel_alt)
    far = {"v": CY - 500.0, "w": 100.0}
    acq, eng = _view(S.ACQUIRING, trial, candidate=ID), _view(S.ENGAGED, trial, engaged=ID)
    g.on_track(_pkt(t_cap=1200, **far), 1250, acq, fc(1250))
    for t, rel_alt in ((1300, 30.0), (1400, 0.0)):
        step(t, S.ACQUIRING, rel_alt=rel_alt, candidate=ID)
    assert g.on_track(_pkt(t_cap=1400, **far), 1450, eng, fc(1450)) == []
    for t in (2000, 3000, 4000, 5000):
        step(t, S.ENGAGED, engaged=ID)
    coast = _pkt(t_cap=5000, state=TrackState.COASTING, hits=0, misses=1, **far)
    g.on_track(coast, 5050, _view(S.COASTING, trial, engaged=ID), fc(5050))
    step(5100, S.COASTING, engaged=ID)
    (commit,) = g.on_track(_pkt(t_cap=5150, w=800.0, hits=5), 5200, eng, fc(5200))
    assert commit.kind is GuidanceEventKind.COMMIT
    done = []
    for t in range(5300, 13_600, 100):
        done += step(t, S.TOUCH, engaged=ID)
    assert [e.kind for e in done] == [GuidanceEventKind.PASS_DONE]
    for i, state in enumerate((S.MISS, S.COMPLETE, S.ABORT, S.RETURN, S.LAND, S.LOST)):
        step(13_600 + 100 * i, state)
    return out


def test_g12_e1d13_no_command_is_faster_than_the_trial_v_max() -> None:
    """[G12], E1-D13, the [S8] setpoint floor: in every state, no velocity
    command guidance outputs has a 3D norm above the trial's v_max.

    Hand (peaks per state; v_alt_max 1.0, v_climb 1.5):
    - SEARCH, ACQUIRING: the altitude hold saturates, min(1.0, v_max).
    - ENGAGED: the pursuit clamp, v_max, pointing up and north.
    - TOUCH: the fly phase, v_max.
    - COASTING, LOST and the exit states: zero.
    The norm of a clamped vector is v_max to float rounding (1e-12 relative
    here; the [S8] floor allows 1e-6 for the float32 wire).
    """
    for v_max in (0.3, 0.5, 1.0, 1.2, 2.5, 5.0):
        speeds = _speeds_by_state(PrimeParams(trial_type=TrialType.TOUCH, v_max=v_max))
        peak = {state: max(vals) for state, vals in speeds.items()}
        assert max(peak.values()) <= v_max * (1.0 + 1e-12), (v_max, peak)
        assert peak[S.SEARCH] == pytest.approx(min(1.0, v_max), abs=1e-9)
        assert peak[S.ACQUIRING] == pytest.approx(min(1.0, v_max), abs=1e-9)
        assert peak[S.ENGAGED] == pytest.approx(v_max, abs=1e-9)
        assert peak[S.TOUCH] == pytest.approx(v_max, abs=1e-9)
        zero = (S.COASTING, S.LOST, S.MISS, S.COMPLETE, S.ABORT, S.RETURN, S.LAND)
        assert [peak[state] for state in zero] == [0.0] * len(zero)


# ---------------------------------------------------------------------------
# Law registry, camera model, recording meta
# ---------------------------------------------------------------------------


def test_g3_law_registry_and_meta_round_trip() -> None:
    """[G3] pluggable law behind a registry; [R2] the camera model and the
    guidance constants serialize into meta.config and back unchanged."""
    assert "pure_pursuit" in LAWS
    assert make_law("pure_pursuit", CFG).name == "pure_pursuit"
    with pytest.raises(ValueError):
        make_law("proportional_navigation", CFG)
    canonical_json({"camera": CAM.to_obj(), "guidance": CFG.to_obj()})  # finite, JSON-able
    assert CameraModel.from_obj(CAM.to_obj()) == CAM
    assert GuidanceConfig.from_obj(CFG.to_obj()) == CFG
    with pytest.raises(ValueError):
        GuidanceConfig.from_obj({**CFG.to_obj(), "Kq": 1.0})


def test_g1_camera_model_conventions() -> None:
    """[C2], [C3]: pinhole on the 1920 x 1200 grid; R_body_cam upright.

    Hand: cam point (1, 0.5, 10) -> u = 959.5 + 1000/10 = 1059.5,
    v = 599.5 + 500/10 = 649.5. A point 10 m east with yaw 90 deg lies on the
    optical axis -> (959.5, 599.5). A point behind the camera and the 640x360
    sprint grid are refused.
    """
    assert CAM.r_body_cam == ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    _approx(CAM.project_cam((1.0, 0.5, 10.0)), (1059.5, 649.5))
    _approx(CAM.project_ned((0.0, 10.0, 0.0), _att(0, yaw=90 * DEG)), (959.5, 599.5))
    with pytest.raises(ValueError):
        CAM.project_cam((0.0, 0.0, -1.0))
    with pytest.raises(ValueError):
        CameraModel(width=640, height=360)


# ---------------------------------------------------------------------------
# [G2a] time to contact and the size-range cross-check (V-D9, E2a-5)
# ---------------------------------------------------------------------------

TAU = TauConfig()  # §9: tau_max_s 4.0, tau_edge_margin_px 8, tau_vc_min 0.5, tau_ratio_max 2.0
V_CLOSE = 2.5  # m/s, the §9 touch-trial v_max: the known closing speed of the approaches below
CLEAN = CameraSimConfig()
NOISY = CameraSimConfig(center_sigma_px=1.0, size_sigma_frac=0.03, dropout_p=0.02)
"""The harness's Provisional detector noise (``PROVISIONAL_NOISE``) without
its mount error: 1 px center jitter, 3 % size jitter, 2 % misses."""


def _tau_pkt(
    *,
    u: float = CX,
    v: float = CY,
    w: float = 200.0,
    h: float = 200.0,
    dw: float | None = 100.0,
    state: TrackState = TrackState.CONFIRMED,
    los: tuple[float, float, float] | None = (1.0, 0.0, 0.0),
    tid: int = ID,
) -> TrackPacket:
    """A confirmed track packet as the companion's tracker sends it: a box at
    the image center, dead ahead of a level vehicle that faces north."""
    kw: dict[str, Any] = {}
    if los is not None:
        kw = dict(zip(("los_n", "los_e", "los_d"), los, strict=True))
        kw.update(dlos_n=0.0, dlos_e=0.0, dlos_d=0.0)
    hit = state is not TrackState.COASTING
    return TrackPacket(
        t_cap=1000,
        track_id=tid,
        state=state,
        u=u,
        v_px=v,
        du=0.0,
        dv=0.0,
        w=w,
        h=h,
        hits=10 if hit else 0,
        misses=0 if hit else 1,
        age_frames=11,
        dw=dw,
        **kw,
    )


def test_g2a_tau_is_w_over_dw_and_absent_when_undefined() -> None:
    """[G2a], [P2c], V-D9: tau = w / dw seconds from one packet; when it is
    not defined the value is absent (None), never a number.

    Hand: w = 200 px, dw = 100 px/s gives 2.0 s. The same at w = 30 px,
    dw = 15 px/s: tau needs no f and no W. The height is not in it: a box
    200 px wide and 120 px high gives 2.0 s too. Undefined: a packet without
    dw (made before V-D9); a box that does not grow (dw = 0) or shrinks
    (dw = -100); a coasting packet (its w and dw are predictions); a
    tentative one."""
    assert time_to_contact(_tau_pkt(), CAM) == 2.0
    assert time_to_contact(_tau_pkt(w=30.0, h=30.0, dw=15.0), CAM) == 2.0
    assert time_to_contact(_tau_pkt(h=120.0), CAM) == 2.0
    assert time_to_contact(_tau_pkt(dw=None), CAM) is None
    assert time_to_contact(_tau_pkt(dw=0.0), CAM) is None
    assert time_to_contact(_tau_pkt(dw=-100.0), CAM) is None
    assert time_to_contact(_tau_pkt(state=TrackState.COASTING), CAM) is None
    assert time_to_contact(_tau_pkt(state=TrackState.TENTATIVE), CAM) is None


def test_g2a_tau_growth_limit_discriminates() -> None:
    """[G2a], §9 tau_max_s (doctrine rule 4): the box grows fast enough while
    w / dw <= tau_max_s = 4.0 s. Hand: w = 200 px. dw = 50 px/s is exactly
    4.0 s, defined. dw = 49.99 px/s is 4.0008 s, undefined. With the limit
    moved to 5 s the second packet has a tau, so the constant is what
    decides. A rate too small to divide by is undefined too."""
    assert TAU.tau_max_s == 4.0
    assert time_to_contact(_tau_pkt(dw=50.0), CAM) == 4.0
    assert time_to_contact(_tau_pkt(dw=49.99), CAM) is None
    wider = TauConfig(tau_max_s=5.0)
    assert time_to_contact(_tau_pkt(dw=49.99), CAM, wider) == pytest.approx(4.0008, abs=1e-4)
    assert time_to_contact(_tau_pkt(dw=1e-300), CAM) is None


@pytest.mark.parametrize(
    ("u", "v", "w", "h", "defined"),
    [
        (107.5, CY, 200.0, 200.0, True),  # left edge at -0.5 + 8
        (107.49, CY, 200.0, 200.0, False),
        (1811.5, CY, 200.0, 200.0, True),  # right edge at 1919.5 - 8
        (1811.51, CY, 200.0, 200.0, False),
        (CX, 107.5, 200.0, 200.0, True),  # top edge at -0.5 + 8
        (CX, 107.49, 200.0, 200.0, False),
        (CX, 1091.5, 200.0, 200.0, True),  # bottom edge at 1199.5 - 8
        (CX, 1091.51, 200.0, 200.0, False),
        (CX, 57.5, 200.0, 100.0, True),  # a wide box: its top edge is v - h/2 = v - 50
        (CX, 57.49, 200.0, 100.0, False),
        (CX, 1141.5, 200.0, 100.0, True),  # and its bottom edge v + 50
        (CX, 1141.51, 200.0, 100.0, False),
        (57.5, CY, 100.0, 300.0, True),  # a tall box: its left edge is u - w/2 = u - 50
        (57.49, CY, 100.0, 300.0, False),
        (1861.5, CY, 100.0, 300.0, True),  # and its right edge u + 50
        (1861.51, CY, 100.0, 300.0, False),
    ],
)
def test_g2a_tau_clip_margin_discriminates_on_all_four_sides(
    u: float, v: float, w: float, h: float, defined: bool
) -> None:
    """[G2a], [C2], §9 tau_edge_margin_px (doctrine rule 4): tau is defined
    only while the packet's raw box u +- w/2, v_px +- h/2 lies at least 8 px
    inside the frame [-0.5, 1919.5] x [-0.5, 1199.5]. Hand: a 200 x 200 px
    box. Its left edge is u - 100, so u = 107.5 puts it exactly 8 px inside
    (defined) and u = 107.49 does not; likewise the right edge at u = 1811.5,
    the top at v = 107.5 and the bottom at v = 1091.5. With the margin set
    to 0 every one of these boxes has a tau, so the constant is what
    decides.

    The vertical test uses the height and the horizontal one the width
    (review, E2a5-F16). A box 200 px wide and 100 px high has its top edge
    at v - 50: v = 57.5 is exactly 8 px inside, and a test that took the
    width for the vertical extent would call it clipped by 50 px. A box
    100 px wide and 300 px high has its left edge at u - 50: u = 57.5 is
    exactly inside, and a test that took the height would call it clipped.
    Each box grows at half its width per second, so tau is 2.0 s."""
    assert TAU.tau_edge_margin_px == 8.0
    pkt = _tau_pkt(u=u, v=v, w=w, h=h, dw=w / 2.0)
    assert (time_to_contact(pkt, CAM) is not None) is defined
    assert time_to_contact(pkt, CAM, TauConfig(tau_edge_margin_px=0.0)) == 2.0


def _approach(
    balloon: StaticBalloon,
    *,
    start_n: float,
    v_n: float = V_CLOSE,
    seconds: float,
    sim_cfg: CameraSimConfig = CLEAN,
    t0: int = 1_000,
    cam: CameraModel = CAM,
) -> list[tuple[Frame, list[TrackPacket]]]:
    """A level vehicle at 10 m height flies north from ``start_n`` at a
    constant ``v_n`` m/s (the known closing speed). Frames from the real
    synthetic camera at 60 fps go through the real tracker (the E1 camera
    unless ``cam`` says otherwise, attitude from real ATTITUDE frames).
    Returns each frame with its track packets."""
    sim = SyntheticCamera(sim_cfg, seed=20261128, nominal=cam, t0_ms=t0)
    trk = Tracker(TrackerConfig(id_base=0), cam, FcAttitude())
    out = []
    k = 0
    while sim.capture_time(k) < t0 + round(seconds * 1000):
        north = start_n + v_n * (sim.capture_time(k) - t0) / 1000.0
        frame = sim.capture(k, Pose(pos_ned=(north, 0.0, -10.0)), [balloon])
        out.append((frame, trk.update(frame.packet)))
        k += 1
    return out


@pytest.mark.parametrize("width_m", [1.0, 0.3], ids=["W1.0", "W0.3"])
def test_g2a_gate_synthetic_approach_gives_tau_within_the_declared_tolerance(
    width_m: float,
) -> None:
    """[G2a], [K1], [P2c], V-D9: the E2a-5 gate. A synthetic approach at a
    known closing speed gives tau within a tolerance declared before the
    fixture first ran (contract §11.6, finding E2a5-F5, commit ef18d60).

    Fixture: the E1 camera (c3_forward, f = 1000 px). A level vehicle flies
    north at a constant 2.5 m/s (the §9 v_max) straight at a static balloon
    at its own height, from 12 m away. Noise-free boxes from the synthetic
    camera at 60 fps, through the real tracker. Truth is the camera's own:
    tau_true = the frame's true camera depth / 2.5 m/s.

    Declared tolerance: on every packet with tau_true between 1.0 s and
    3.5 s, tau is defined and 0 <= tau - tau_true <= 0.5 s. It holds for a
    1.0 m and for a 0.3 m balloon: tau needs no W. The sign is part of the
    declaration: the constant-rate width filter lags a width that grows
    faster and faster, so tau reads late, never early (hand estimate 0.25
    to 0.35 s, made before any run).

    Discrimination: a rate in px per frame, a tau in ms, or a factor of 2
    in either is outside 0.5 s over this window; so is a tau made from the
    height rate of a box whose height does not change."""
    balloon = StaticBalloon(anchor_ned=(12.0, 0.0, -10.0), width_m=width_m, height_m=width_m)
    frames = _approach(balloon, start_n=0.0, seconds=3.9)
    n = 0
    for frame, pkts in frames:
        depth = frame.truth.get("balloon").depth_m
        assert depth is not None and len(pkts) == 1
        tau_true = depth / V_CLOSE
        if not 1.0 <= tau_true <= 3.5:
            continue
        tau = time_to_contact(pkts[0], CAM)
        assert tau is not None, tau_true
        assert 0.0 <= tau - tau_true <= 0.5, (tau_true, tau)
        n += 1
    assert n >= 145  # 2.5 s of frames at 60 fps


def test_g2a_tau_is_absent_once_the_box_is_clipped_at_the_frame_edge() -> None:
    """[G2a], [C2], V-D9: tau is not defined once the box clips the frame
    edge. The gate approach, with the balloon 3 m east of the flight line:
    its box moves right as the vehicle closes and reaches the right edge of
    the frame about 3.6 m short of it. The synthetic camera clips the box
    there (its right edge is then at 1919.5, the camera's own output). On
    every such frame the packet has no tau. Before the clip, tau was defined
    on more than a second of frames, so the clip is what removes it."""
    balloon = StaticBalloon(anchor_ned=(12.0, 3.0, -10.0))
    frames = _approach(balloon, start_n=0.0, seconds=4.0)
    clipped = [
        pkts[0]
        for frame, pkts in frames
        if frame.packet.boxes and frame.packet.boxes[0].x + frame.packet.boxes[0].w >= 1919.5 - 1e-6
    ]
    first_clip = clipped[0].t_cap
    before = [pkts[0] for _, pkts in frames if pkts and pkts[0].t_cap < first_clip]
    assert len(clipped) >= 20
    assert all(time_to_contact(p, CAM) is None for p in clipped)
    assert sum(time_to_contact(p, CAM) is not None for p in before) >= 60


@pytest.mark.parametrize("v_n", [0.0, -V_CLOSE], ids=["hover", "receding"])
def test_g2a_tau_is_absent_while_the_box_does_not_grow(v_n: float) -> None:
    """[G2a], V-D9: tau is valid only while closing. The gate fixture with
    the vehicle hovering 6 m from the balloon, and flying away from it at
    2.5 m/s: no packet has a tau. The packets carry dw, and it is 0 when
    hovering and negative when receding, so the growth rule is what decides."""
    balloon = StaticBalloon(anchor_ned=(6.0, 0.0, -10.0))
    pkts = [p for _, out in _approach(balloon, start_n=0.0, v_n=v_n, seconds=2.0) for p in out]
    assert len(pkts) == 120 and all(p.dw is not None for p in pkts)
    assert all(time_to_contact(p, CAM) is None for p in pkts)
    settled = pkts[30:]
    if v_n == 0.0:
        assert all(p.dw == 0.0 for p in settled)
    else:
        assert all(p.dw < 0.0 for p in settled)


LEVEL_NORTH = _att(1000)
"""The [G1] attitude sample of the hand packets: level, facing north, so the
optical axis of the E1 camera points north."""


def _check(
    pkt: TrackPacket,
    *,
    width_m: float = 1.0,
    state: MissionState = S.ENGAGED,
    engaged: int | None = ID,
    v_ned: tuple[float, float, float] | None = (V_CLOSE, 0.0, 0.0),
    att: Attitude | None = LEVEL_NORTH,
    cfg: TauConfig = TAU,
    guidance: GuidanceConfig = CFG,
    cam: CameraModel = CAM,
) -> tuple[TauCheck, Any]:
    check = TauCheck(cam, guidance, cfg)
    trial = PrimeParams(trial_type=TrialType.STANDOFF, target_width_m=width_m)
    return check, check.on_track(pkt, _view(state, trial, engaged=engaged), v_ned, att)


def test_g2a_cross_check_ratio_and_mismatch_band() -> None:
    """[G2a], [G2], §9 tau_ratio_max (doctrine rule 4), V-D9: the size range
    against time to contact, with the vehicle's own speed along the optical
    axis.

    Hand (f = 1000 px, box centered, level vehicle facing north at 2.5 m/s
    north): w = 200 px, dw = 100 px/s gives tau = 2.0 s and v_c = 2.5 m/s,
    so the depth from tau is 5.0 m. Primed W = 1 m: [G2] Z = 1000 * 1 / 200
    = 5.0 m, rho = 1.0, checked, no mismatch. rho is the factor by which
    the primed W is wrong: W = 2 m gives rho = 2.0, exactly on the band and
    not a mismatch; W = 2.01 m is one. W = 0.5 m gives 0.5, not a mismatch;
    W = 0.49 m is one. With tau_ratio_max 3 the 2.01 m packet is no
    mismatch, so the constant is what decides. The counters and the
    geometric mean follow: rho 1 and 4 give a mean of 2."""
    assert TAU.tau_ratio_max == 2.0
    check, sample = _check(_tau_pkt())
    assert sample is not None and check.last is sample
    assert (sample.tau_s, sample.v_close) == (2.0, 2.5)
    assert sample.z_m == pytest.approx(5.0, abs=TOL) and sample.rho == pytest.approx(1.0, abs=TOL)
    assert (check.checked, check.mismatch, sample.mismatch) == (1, 0, False)
    for width_m, rho, bad in ((2.0, 2.0, False), (2.01, 2.01, True), (0.5, 0.5, False)):
        check, sample = _check(_tau_pkt(), width_m=width_m)
        assert sample.rho == pytest.approx(rho, abs=TOL)
        assert (check.checked, check.mismatch, sample.mismatch) == (1, int(bad), bad)
    check, sample = _check(_tau_pkt(), width_m=0.49)
    assert (check.mismatch, sample.mismatch) == (1, True)
    check, sample = _check(_tau_pkt(), width_m=2.01, cfg=TauConfig(tau_ratio_max=3.0))
    assert (check.checked, check.mismatch) == (1, 0)

    check = TauCheck(CAM, CFG)
    assert check.ratio_gmean is None
    for width_m in (1.0, 4.0):
        trial = PrimeParams(trial_type=TrialType.STANDOFF, target_width_m=width_m)
        view = _view(S.ENGAGED, trial, engaged=ID)
        check.on_track(_tau_pkt(), view, (V_CLOSE, 0.0, 0.0), LEVEL_NORTH)
    assert check.counters() == {
        "tau_checked": 2,
        "tau_mismatch": 1,
        "tau_ratio_gmean": pytest.approx(2.0, abs=TOL),
    }


def test_g2a_cross_check_runs_only_when_both_exist() -> None:
    """[G2a], [G2], [G9], [G1], §9 tau_vc_min (doctrine rule 4), V-D9: a
    packet is checked only when it is an engaged-track packet in ENGAGED,
    its tau is defined, its range comes from the size, it is not
    attitude-degraded, the FC velocity is known, and the vehicle moves along
    the optical axis at tau_vc_min (0.5 m/s) or more. Each case below breaks
    one condition of the checked packet of the test above; none is counted.

    The closing speed is the vehicle's velocity along the optical axis at
    t_cap (E2a5-F14). With the vehicle level and facing north the axis
    points north: 0.5 m/s north is checked, 0.49 m/s is not, and 2.5 m/s
    east (across the axis) is not. With tau_vc_min at 0.4 the 0.49 m/s
    packet is checked. Hand, all three axes: yaw 90 deg and pitch
    atan(0.8 / 0.6) = 53.13 deg up put the axis at (0, 0.6, -0.8) (east and
    up); a velocity (0, 1.5, -2.0) m/s then gives v_c = 0.9 + 1.6 = 2.5 m/s.
    The packet's own line of sight is not needed: a packet without one is
    checked."""
    assert TAU.tau_vc_min == 0.5
    skipped = [
        _check(_tau_pkt(), state=S.COASTING),
        _check(_tau_pkt(), state=S.ACQUIRING),
        _check(_tau_pkt(), state=S.TOUCH),
        _check(_tau_pkt(), engaged=ID + 1),
        _check(_tau_pkt(), engaged=None),
        _check(_tau_pkt(dw=None)),  # no tau: a packet made before V-D9
        _check(_tau_pkt(dw=-100.0)),  # no tau: the box shrinks
        _check(_tau_pkt(w=3.0, h=3.0, dw=1.5)),  # tau 2.0 s, but w < w_min_px: range assumed
        _check(_tau_pkt(), att=None),  # attitude-degraded at t_cap ([G1])
        _check(_tau_pkt(), v_ned=None),
        _check(_tau_pkt(), v_ned=(0.49, 0.0, 0.0)),
        _check(_tau_pkt(), v_ned=(0.0, 2.5, 0.0)),
        _check(_tau_pkt(), v_ned=(-2.5, 0.0, 0.0)),
    ]
    for check, sample in skipped:
        assert sample is None and check.counters()["tau_checked"] == 0 and check.last is None
    check, sample = _check(_tau_pkt(), v_ned=(0.5, 0.0, 0.0))
    assert sample is not None and sample.v_close == 0.5 and check.checked == 1
    check, sample = _check(_tau_pkt(), v_ned=(0.49, 0.0, 0.0), cfg=TauConfig(tau_vc_min=0.4))
    assert sample is not None and check.checked == 1
    east_up = _att(1000, yaw=math.pi / 2.0, pitch=math.atan2(0.8, 0.6))
    check, sample = _check(_tau_pkt(), v_ned=(0.0, 1.5, -2.0), att=east_up)
    assert sample is not None and sample.v_close == pytest.approx(2.5, abs=TOL)
    check, sample = _check(_tau_pkt(), v_ned=(0.0, 1.5, -2.0))  # the same velocity, axis north
    assert sample is None
    check, sample = _check(_tau_pkt(los=None))
    assert sample is not None and sample.rho == pytest.approx(1.0, abs=TOL)
    check, sample = _check(_tau_pkt(), state=S.ENGAGED)
    assert sample is not None  # the unbroken packet is checked


def test_g2a_e2a5f14_ratio_is_depth_over_axis_speed_for_an_off_center_box() -> None:
    """[G2a], [G2], E2a5-F14: the ratio compares the depth Z with the speed
    along the optical axis, not the range with the speed along the line of
    sight. One off-center hand case tells them apart.

    Hand (f = 1000 px, W = 1 m, level vehicle facing north at 2.5 m/s
    north): a box 200 px wide whose center is 750 px right of the image
    center. Its ray is (0.75, 0, 1), of length 1.25, so the target is
    36.87 deg off the axis. Depth Z = 1000 / 200 = 5.0 m; range r = 6.25 m.
    Speed along the axis 2.5 m/s; along the line of sight (0.8, 0.6, 0) it
    is 2.0 m/s. tau = 200 / 100 = 2.0 s. A static target at depth 5 m,
    approached at 2.5 m/s along the axis, has exactly that tau, so the
    primed width is right and rho = 5.0 / (2.5 * 2.0) = 1.0.

    The other three combinations give other numbers: range over the axis
    speed 1.25; depth over the line-of-sight speed 1.25; range over the
    line-of-sight speed (the first build) 1.5625 = 1 / cos^2(36.87 deg)."""
    pkt = _tau_pkt(u=CX + 750.0, los=(0.8, 0.6, 0.0))
    z, r, _ = size_range(pkt, CAM, 1.0, CFG)
    assert (z, r) == (5.0, 6.25)
    check, sample = _check(pkt)
    assert sample is not None and check.checked == 1
    assert (sample.z_m, sample.v_close, sample.tau_s) == (5.0, 2.5, 2.0)
    assert sample.rho == pytest.approx(1.0, abs=TOL)


def test_g2a_e2a5f20_the_closing_speed_is_along_the_axis_of_the_configured_mount() -> None:
    """[G2a], [C3], V-D1, E2-D2 (finding E2a5-F20): the optical axis of the
    check is that of the configured mount, not the body's forward axis.
    Every other check test uses the c3_forward mount, where the two are the
    same.

    Hand, with the cone_up mount (optical axis along body -z) and the E1
    lens (f = 1000 px): for a level vehicle the axis points straight up,
    (0, 0, -1) in NED. A centered box 200 px wide that grows at 100 px/s
    has tau = 2.0 s and, for W = 1 m, a depth of 5.0 m.
    - Climbing at 2.5 m/s, velocity (0, 0, -2.5): v_c = 2.5 m/s, rho = 1.0.
    - Flying north at 2.5 m/s, velocity (2.5, 0, 0): across the axis,
      v_c = 0, not checked.
    - Pitched 30 deg nose up, the axis tilts back to (-0.5, 0, -0.866):
      climbing at 2.5 m/s gives v_c = 2.5 cos(30 deg) = 2.165 m/s.
    With c3_forward the first two are the other way round."""
    cone = CameraModel.named(mount="cone_up")
    assert cone.f_px == F and cone.r_body_cam[2] == (0.0, 0.0, -1.0)
    up, north = (0.0, 0.0, -V_CLOSE), (V_CLOSE, 0.0, 0.0)
    check, sample = _check(_tau_pkt(), v_ned=up, cam=cone)
    assert sample is not None and check.checked == 1
    assert (sample.v_close, sample.z_m, sample.tau_s) == (2.5, 5.0, 2.0)
    assert sample.rho == pytest.approx(1.0, abs=TOL)
    check, sample = _check(_tau_pkt(), v_ned=north, cam=cone)
    assert sample is None and check.checked == 0
    check, sample = _check(_tau_pkt(), v_ned=up, cam=cone, att=_att(1000, pitch=30.0 * DEG))
    assert sample is not None
    assert sample.v_close == pytest.approx(2.5 * math.cos(30.0 * DEG), abs=TOL)

    check, sample = _check(_tau_pkt(), v_ned=up)  # c3_forward: up is across the axis
    assert sample is None
    check, sample = _check(_tau_pkt(), v_ned=north)
    assert sample is not None and sample.v_close == 2.5


def test_g2a_e2a5f20_depth_from_the_undistorted_width_and_tau_from_the_raw_one() -> None:
    """[G2a], [G2], [G1], V-D11 (findings E2a5-F11 a, E2a5-F20): with a
    distorted lens the check takes the depth from the undistorted width, as
    [G2] does, and tau from the raw w and dw, as [G2a] says.

    The E2a-2 placeholder lens (k1 = -0.3) and a box 200 px wide, 300 px
    right of the image center, growing at 100 px/s. tau is 200 / 100 =
    2.0 s exactly, from the raw numbers. The depth is the [G2] function's
    own output for that packet (the system's own number, pinned by the
    V-D11 tests): about 4.55 m, more than 5 % under the 5.0 m that the raw
    width would give, because barrel distortion shrinks the box in the raw
    image. rho is that depth over 2.5 m/s times 2.0 s."""
    lens = CameraModel.named(dist=(-0.3, 0.0, 0.0, 0.0, 0.0))
    pkt = _tau_pkt(u=CX + 300.0)
    z, _, source = size_range(pkt, lens, 1.0, CFG)
    assert source is RangeSource.SIZE and z < 0.95 * (F * 1.0 / pkt.w)
    check, sample = _check(pkt, cam=lens)
    assert sample is not None and check.checked == 1
    assert (sample.tau_s, sample.v_close, sample.z_m) == (2.0, 2.5, z)
    assert sample.rho == pytest.approx(z / 5.0, abs=TOL)


@pytest.mark.parametrize(
    ("lens", "width_m", "east_m"),
    [("e1_f1000", 1.0, 3.0), ("hfov100", 0.3, 5.6)],
    ids=["e1_1m_3m_east", "hfov100_0.3m_5.6m_east"],
)
def test_g2a_e2a5f14_an_off_axis_target_with_the_right_width_is_no_mismatch(
    lens: str, width_m: float, east_m: float
) -> None:
    """[G2a], [K1], E2a5-F14: with the right primed width, a static target
    and a steady attitude, rho does not depend on where the target is in the
    image. Two of the reviewer's runs: a level vehicle flies north at
    2.5 m/s past a static balloon that lies east of its path (noise-free
    boxes, real tracker), so the balloon moves from 18 to 39 deg off the
    optical axis (E1 lens, 1 m balloon 3 m east) or from 31 to 49 deg
    (100 deg lens, 0.3 m balloon 5.6 m east). Every packet with a tau is
    checked as an engaged-track packet in ENGAGED.

    The same approach flown straight at the balloon gives the reference:
    there rho is below 1 only by the lag of tau (E2a5-F7). Off axis, every
    rho stays inside the range of the head-on run (widened by 0.02), and
    there is no mismatch. In the first build the off-axis rho rose to 1.41
    and 2.05 on these two runs, with 3 false mismatches on the second."""
    cam = CameraModel.named(lens=lens)

    def rhos(east: float) -> tuple[TauCheck, list[float]]:
        balloon = StaticBalloon(anchor_ned=(12.0, east, -10.0), width_m=width_m, height_m=width_m)
        check = TauCheck(cam, CFG)
        trial = PrimeParams(trial_type=TrialType.STANDOFF, target_width_m=width_m)
        out = []
        for _, pkts in _approach(balloon, start_n=0.0, seconds=4.6, cam=cam):
            for pkt in pkts:
                view = _view(S.ENGAGED, trial, engaged=pkt.track_id)
                sample = check.on_track(pkt, view, (V_CLOSE, 0.0, 0.0), _att(pkt.t_cap))
                if sample is not None:
                    out.append(sample.rho)
        return check, out

    head_on, ref = rhos(0.0)
    off_axis, got = rhos(east_m)
    assert len(ref) >= 90 and len(got) >= 90
    assert (head_on.mismatch, off_axis.mismatch) == (0, 0)
    assert max(ref) < 1.0
    assert min(ref) - 0.02 <= min(got) and max(got) <= max(ref) + 0.02


def test_g2a_e2a5f13_a_product_that_underflows_is_skipped_not_divided_by() -> None:
    """[G2a], E2a5-F13: a packet whose v_c * tau is not a finite number above 0
    has no ratio and is not counted as checked. The one input that reached a
    division by zero in the first build: a box 5e-324 px wide (the smallest
    float above 0) that grows at 1 px/s has a tau of 5e-324 s; at a closing
    speed of 0.5 m/s the product rounds to 0. It takes a w_min_px that small
    for such a box to count as a size range (the default is 4 px). The check
    returns no sample and raises nothing."""
    tiny = 5e-324
    pkt = _tau_pkt(w=tiny, h=tiny, dw=1.0)
    assert time_to_contact(pkt, CAM) == tiny and 0.5 * tiny == 0.0
    check, sample = _check(
        pkt, v_ned=(0.5, 0.0, 0.0), guidance=dataclasses.replace(CFG, w_min_px=tiny)
    )
    assert sample is None and (check.checked, check.mismatch, check.last) == (0, 0, None)


class _KeepingCheck(TauCheck):
    """The real check; it also keeps every sample it returns."""

    def __init__(self, *args: Any) -> None:
        super().__init__(*args)
        self.samples: list[Any] = []

    def on_track(self, *args: Any) -> Any:
        sample = super().on_track(*args)
        if sample is not None:
            self.samples.append(sample)
        return sample


T_TURN = 6_000  # board ms at which a turning approach starts to yaw


def _turn_yaw(t_ms: int, yaw_rate_dps: float) -> float:
    """The yaw (rad) of a vehicle that turns right at ``yaw_rate_dps`` from ``T_TURN``."""
    return yaw_rate_dps * DEG * max(0, t_ms - T_TURN) / 1000.0


class _RaisingCheck(TauCheck):
    """A check that fails on every packet (E2a5-F13)."""

    def on_track(self, *args: Any) -> Any:
        raise RuntimeError("injected: the log fails")


def _closed_loop_approach(
    primed_width_m: float,
    sim_cfg: CameraSimConfig,
    tau_cfg: TauConfig | None = None,
    *,
    trial_type: TrialType = TrialType.STANDOFF,
    t_end: int = 8_200,
    seed: int = 20261128,
    check_cls: type[TauCheck] = TauCheck,
    yaw_rate_dps: float = 0.0,
) -> tuple[CompanionCore, list[str], list[CoreOutput]]:
    """One trial through the real core (tracker, mission, guidance, the [G2a]
    check) while the vehicle flies north at a constant 2.5 m/s at a static
    1 m balloon. Returns the core, its recording, and every ``CoreOutput``
    in input order (track packets, mission states, FC requests, setpoints).

    The FC is scripted, as in ``_closed_loop_hold``: frames every 20 ms from
    board ms 1000 (ATTITUDE; every 100 ms also HEARTBEAT, EXTENDED_SYS_STATE,
    GLOBAL_POSITION_INT and LOCAL_POSITION_NED), a UI poll every 1000 ms, a
    tick every 50 ms. The switch goes to GUIDED at 2000; the vehicle is in
    the air at 10 m as soon as the mission has left PRIMED. From 3000 it
    moves north at 2.5 m/s whatever the setpoints say, and its
    LOCAL_POSITION_NED reports that velocity. The balloon is 16 m north of
    the start, at the vehicle's height. Frames come from the real synthetic
    camera (60 fps from 3000, delivered 28 ms after capture). The trial is
    primed with ``primed_width_m`` and ``engage_preauthorized``, so the track
    is engaged as soon as it confirms. The run ends at ``t_end``: by default
    3 m short of the balloon, at 8200. A touch trial run to 9200 ends 0.5 m
    short of it; its box fills 0.4 of the frame 1.3 m out (near 8900), so it
    commits ([G4]) and flies the first part of the terminal segment. ``check_cls``
    and ``tau_cfg`` replace the core's [G2a] check; ``seed`` is the camera's
    noise seed. With ``yaw_rate_dps`` the vehicle also turns right at that
    rate from 6000 on (``_turn_yaw``), still moving north: its ATTITUDE
    frames and the camera's truth carry the same yaw."""
    buf = io.StringIO()
    core = CompanionCore(CoreConfig().with_tracker(1_000), recorder=Recorder(buf), t_start_ms=1_000)
    if tau_cfg is not None or check_cls is not TauCheck:
        core.tau = check_cls(core.config.camera, core.config.guidance, tau_cfg or TAU)
    trial = PrimeParams(
        trial_type=trial_type, target_width_m=primed_width_m, engage_preauthorized=True
    )
    balloon = StaticBalloon(anchor_ned=(16.0, 0.0, -10.0))
    sim = SyntheticCamera(sim_cfg, seed=seed, nominal=CAM, t0_ms=3_000)

    def north(t: int) -> float:
        return V_CLOSE * max(0, t - 3_000) / 1000.0

    events: list[tuple[int, int, Any]] = []  # (stamp, order at that stamp, action)

    def fc_frames(t: int) -> None:
        flying = core.mission.state not in (None, S.PRIMED)
        yaw = _turn_yaw(t, yaw_rate_dps)
        msgs = [FC.attitude_encode(t + FC_BOOT_MS, 0.0, 0.0, yaw, 0.0, 0.0, 0.0)]
        if t % 100 == 0:
            base = mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            if flying:
                base |= mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
            landed = LandedState.IN_AIR if flying else LandedState.ON_GROUND
            rel_alt_mm = 10_000 if flying else 0
            vx = V_CLOSE if t >= 3_000 else 0.0
            msgs += [
                FC.heartbeat_encode(
                    mavlink2.MAV_TYPE_QUADROTOR,
                    mavlink2.MAV_AUTOPILOT_ARDUPILOTMEGA,
                    base,
                    4 if t >= 2_000 else 0,  # GUIDED, STABILIZE
                    mavlink2.MAV_STATE_ACTIVE,
                ),
                FC.extended_sys_state_encode(0, int(landed)),
                FC.global_position_int_encode(
                    t + FC_BOOT_MS, 0, 0, rel_alt_mm, rel_alt_mm, 0, 0, 0, 0
                ),
                FC.local_position_ned_encode(t + FC_BOOT_MS, north(t), 0.0, -10.0, vx, 0.0, 0.0),
            ]
        core.on_mavlink_rx(b"".join(bytes(m.pack(FC)) for m in msgs), t)

    def prime(t: int) -> CoreOutput:
        cmd = CommandPacket(
            cmd_id="ui-prime", token="test-token", command=CommandName.PRIME, params=trial.to_obj()
        )
        return core.on_command(cmd, True, t)

    for t in range(1_000, t_end, 10):
        if t % 20 == 0:
            events.append((t, 0, fc_frames))
        if t % 1_000 == 0:
            events.append((t, 1, core.on_ground_heartbeat))
        if t == 1_300:
            events.append((t, 2, prime))
        if t % 50 == 0:
            events.append((t, 4, core.on_tick))
    k = 0
    while sim.capture_time(k) < t_end - 100:
        t_cap = sim.capture_time(k)
        pose = Pose(pos_ned=(north(t_cap), 0.0, -10.0), yaw=_turn_yaw(t_cap, yaw_rate_dps))
        frame = sim.capture(k, pose, [balloon])
        events.append(
            (frame.t_deliver_ms, 3, lambda t, det=frame.packet: core.on_detection(det, t))
        )
        k += 1
    outputs: list[CoreOutput] = []
    for t, _, action in sorted(events, key=lambda e: (e[0], e[1])):
        result = action(t)
        if isinstance(result, CoreOutput):
            outputs.append(result)
    return core, buf.getvalue().splitlines(), outputs


def test_g2a_e2a5f13_a_failing_check_drops_no_output(caplog: pytest.LogCaptureFixture) -> None:
    """[G2a], [R3], [C10], E2a5-F13: the check is a log and cannot drop an
    output. A touch trial through the real core, flown to its commit and
    into the terminal segment, is run twice: as it is, and with a check that
    raises on every packet (the first build let such an exception out of the
    core, and the frame's outputs were never returned).

    Every output of every input is the same in both runs: track packets,
    mission state packets, FC requests, acks and setpoints. So are the two
    recordings, byte for byte. In the failing run, the frame that commits
    still returns its track packet, the tone request TOUCH and the mission
    state with the commit event. The core counted one failure per track
    packet (tau_errors) and none in the sound run. The failing run's
    recording replays exactly: a caught failure touches no recorded stream.

    The core logs the first failure only ([G2a], E2a5-F20): over the more
    than 300 failures of the failing run its logger gets one record, an
    error with the traceback of the injected exception. The sound run logs
    nothing."""
    touch = {"trial_type": TrialType.TOUCH, "t_end": 9_200}
    with caplog.at_level(logging.DEBUG, logger="skyweave2.drone.core"):
        ok_core, ok_lines, ok_out = _closed_loop_approach(1.0, CLEAN, **touch)
        assert [r for r in caplog.records if r.name == "skyweave2.drone.core"] == []
        bad_core, bad_lines, bad_out = _closed_loop_approach(
            1.0, CLEAN, check_cls=_RaisingCheck, **touch
        )
    (record,) = [r for r in caplog.records if r.name == "skyweave2.drone.core"]
    assert record.levelno == logging.ERROR and record.exc_info is not None
    assert isinstance(record.exc_info[1], RuntimeError)
    assert bad_out == ok_out and bad_lines == ok_lines
    n_tracks = sum(len(o.tracks) for o in ok_out)
    assert n_tracks > 300 and (ok_core.tau_errors, bad_core.tau_errors) == (0, n_tracks)
    assert ok_core.tau.checked > 60 and bad_core.tau.checked == 0

    def commits(out: CoreOutput) -> bool:
        return any(e.name.startswith("commit:") for m in out.mission_states for e in m.events)

    (frame,) = [o for o in bad_out if commits(o)]
    assert len(frame.tracks) == 1
    assert [(r.kind, r.value) for r in frame.requests] == [(FcRequestKind.TONE, "TOUCH")]
    assert bad_core.mission.state is S.TOUCH
    assert sum(o.setpoint is not None for o in bad_out) > 50
    assert replay(bad_lines).mismatch() is None


@pytest.mark.parametrize(
    ("sim_cfg", "right_max", "wrong_min", "gmean_min", "gmean_max", "wrong_gmean_max"),
    [(CLEAN, 0.0, 1.0, 0.75, 1.0, 0.3), (NOISY, 0.10, 0.90, 0.93, 1.10, 0.33)],
    ids=["clean", "detector_noise"],
)
def test_g2a_cross_check_logs_a_wrong_primed_width_and_not_a_right_one(
    sim_cfg: CameraSimConfig,
    right_max: float,
    wrong_min: float,
    gmean_min: float,
    gmean_max: float,
    wrong_gmean_max: float,
) -> None:
    """[G2a], [G2], [K1], V-D9: a mismatch means the primed W is wrong. One
    approach at 2.5 m/s at a static 1 m balloon through the real core
    (``_closed_loop_approach``), primed with the right width (1.0 m) and
    with a wrong one (0.3 m, the P4 paper plane's).

    Declared before the first run (with the test, from the hand estimates of
    E2a5-F3 to E2a5-F5): with noise-free boxes the right width gives no
    mismatch at all and the wrong one a mismatch on every checked packet.
    With the harness's Provisional detector noise (1 px, 3 % size, 2 %
    misses) the right width gives a mismatch on at most 10 % of the checked
    packets and the wrong one on at least 90 %. In all four runs more than a
    second of packets is checked. The geometric mean of rho is between 0.75
    and 1.0 for the right width (tau reads late, so the depth from tau reads
    long) and under 0.3 for the wrong one.

    What the first run showed (commit 6c80d1b; findings E2a5-F8, E2a5-F16):
    the noise-free numbers and all four mismatch fractions held. Two
    declared numbers were wrong under noise: the mean was 1.003 for the
    right width (declared at most 1.0) and 0.301 for the wrong one (declared
    under 0.3). The cause is one: the growth limit lets a packet in when
    noise makes its tau read short, and those packets have a high rho. The
    hand estimate left that out.

    The two noisy bounds below were set after runs; they are not declared
    tolerances. They pin what the code does: over 41 noise seeds of this
    fixture (a scratch run) the mean for the right width was 1.014 with a
    standard deviation of 0.028, from 0.952 to 1.095. The bounds are that
    mean with three standard deviations to each side, 0.93 to 1.10; a bias
    of 10 % either way fails on this seed, which gives 1.003. For the wrong
    width the bound is 0.3 times the upper one. The noise-free bounds are
    as declared (the run gives 0.900 and 0.270).

    Both runs check the same packets, and rho is proportional to the primed
    width. So the mean for the wrong width is 0.3 times the other one,
    exactly; that is asserted too, and it is not an independent fact."""
    right, _, _ = _closed_loop_approach(1.0, sim_cfg)
    wrong, _, _ = _closed_loop_approach(0.3, sim_cfg)
    assert right.mission.state in (S.ENGAGED, S.COASTING)
    for core in (right, wrong):
        assert core.tau.checked >= 60 and core.tau_errors == 0
    assert right.tau.mismatch <= right_max * right.tau.checked
    assert wrong.tau.mismatch >= wrong_min * wrong.tau.checked
    assert gmean_min <= right.tau.ratio_gmean <= gmean_max
    assert wrong.tau.ratio_gmean < wrong_gmean_max
    assert wrong.tau.checked == right.tau.checked
    assert wrong.tau.ratio_gmean == pytest.approx(0.3 * right.tau.ratio_gmean, rel=1e-9)


def _replayed_check(lines: list[str]) -> CompanionCore:
    """A fresh core fed a recording's input records in file order ([R3])."""
    records = list(read_records(lines))
    core = CompanionCore(CoreConfig.from_obj(records[0].config))
    for r in records[1:]:
        if r.stream is Stream.MAVLINK and r.direction == "rx":
            assert r.raw is not None
            core.on_mavlink_rx(r.raw, r.t_rx)
        elif r.stream is Stream.DETECTION:
            assert isinstance(r.packet, DetectionPacket)
            core.on_detection(r.packet, r.t_rx)
        elif r.stream is Stream.COMMAND:
            assert isinstance(r.packet, CommandPacket) and r.auth_ok is not None
            core.on_command(r.packet, r.auth_ok, r.t_rx)
        elif r.stream is Stream.TICK:
            core.on_tick(r.t_rx)
        elif r.stream is Stream.GROUND_HB:
            core.on_ground_heartbeat(r.t_rx)
    return core


def test_g2a_the_check_changes_no_output_and_can_be_made_again_from_the_recording() -> None:
    """[G2a], [R2], [R3], V-D9: the check is a log. Nothing steers on it, no
    output and no record depends on it, and it reads only what a recording
    carries.

    A touch trial under detector noise, flown through the real core to its
    commit and into the terminal segment, is run twice: with the §9
    constants, and with constants that count every checked packet as a
    mismatch and check more of them. The counters differ. Every output of
    every input is the same in both runs: each setpoint of the pursuit and
    of the terminal segment, each FC request, each mission state packet with
    its events (the commit and its miss vector among them), each track
    packet. The two recordings are identical, byte for byte. (The run
    without any check at all is the failing-check test above.)

    A fresh core fed the first recording's input records in file order
    (mavlink rx, detection, command, tick, ground_hb) arrives at the same
    three numbers as the live core.

    Before the review this test compared two recordings of a standoff
    approach. A recording made without fc_link holds no setpoints, so it
    did not show that no setpoint changed (E2a5-F16)."""
    touch = {"trial_type": TrialType.TOUCH, "t_end": 9_200}
    live, lines, outputs = _closed_loop_approach(1.0, NOISY, **touch)
    strict = TauConfig(tau_max_s=8.0, tau_vc_min=0.1, tau_ratio_max=1.0001)
    other, other_lines, other_outputs = _closed_loop_approach(1.0, NOISY, strict, **touch)
    assert other.tau.checked > live.tau.checked >= 60
    assert other.tau.mismatch > live.tau.mismatch
    assert other_outputs == outputs and other_lines == lines

    setpoints = [o.setpoint for o in outputs if o.setpoint is not None]
    moving = [c for c in setpoints if math.hypot(c.vn, c.ve, c.vd) > 0.5]
    events = [e.name for o in outputs for m in o.mission_states for e in m.events]
    assert len(setpoints) > 50 and len(moving) > 30
    assert any(n.startswith("commit:") for n in events) and "tone:TOUCH" in events
    assert live.mission.state is S.TOUCH

    assert _replayed_check(lines).tau.counters() == live.tau.counters()


def test_g2a_e2a5f20_the_axis_is_the_one_at_t_cap_not_at_the_input_stamp() -> None:
    """[G2a], [G1], [C10] (finding E2a5-F20): the core gives the check the
    attitude sample for the packet's t_cap, not the attitude at the stamp of
    the input. Every other run through the core has a constant attitude,
    where the two are the same.

    The closed-loop approach with a vehicle that keeps flying north at
    2.5 m/s and, from 6000 on, yaws right at 15 deg/s (noise-free boxes; the
    FC's ATTITUDE frames and the camera's truth carry the same yaw). The
    optical axis is level and points along the yaw, so the speed along it is
    2.5 cos(yaw) m/s. For every checked packet the sample's closing speed is
    that number with the scripted yaw at the packet's t_cap, within
    1e-5 m/s (the yaw is linear in time, so the [G1] interpolation between
    two 50 Hz samples is exact).

    A detection reaches the core 28 ms after its capture, and the newest
    ATTITUDE sample is then 8 to 28 ms newer than t_cap. The yaw 8 ms later
    gives a closing speed that differs by more than 1e-4 m/s, ten times the
    tolerance, on more than 60 of the checked packets: an axis taken at the
    input stamp fails on each of them."""
    rate = 15.0
    core, _, _ = _closed_loop_approach(1.0, CLEAN, check_cls=_KeepingCheck, yaw_rate_dps=rate)
    assert isinstance(core.tau, _KeepingCheck) and core.tau_errors == 0
    samples = core.tau.samples
    assert len(samples) == core.tau.checked >= 100

    def along_axis(t_ms: int) -> float:
        return V_CLOSE * math.cos(_turn_yaw(t_ms, rate))

    decided = 0
    for sample in samples:
        assert sample.v_close == pytest.approx(along_axis(sample.t_cap), abs=1e-5)
        decided += abs(along_axis(sample.t_cap + 8) - along_axis(sample.t_cap)) > 1e-4
    assert decided > 60
    assert _turn_yaw(samples[-1].t_cap, rate) > 25.0 * DEG
