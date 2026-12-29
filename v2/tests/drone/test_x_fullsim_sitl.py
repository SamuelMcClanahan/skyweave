"""X series, slow tier: the pinned ArduCopter 4.7.0 flies the full simulator
(fullsim/README.md [X4], [X6]).

SITL runs on the JSON backend against ``fullsim.bridge`` and the reference
plant. Every asserted number is the system's own output: MAVLink truth and
estimates from SITL, the bridge's counters, and the plant's own state.
The Isaac Sim plant is not covered here (it needs a GPU; README "GPU day").
"""

from __future__ import annotations

import math

import pytest

from skyweave2.drone.fullsim.check import HOVER_RATE_P2P_MAX_DPS, run_reference
from skyweave2.drone.fullsim.forces import Wind
from skyweave2.drone.fullsim.model import load_model
from skyweave2.drone.harness.environment import CONE_X
from skyweave2.drone.sitl import SitlPaths, free_instance

pytestmark = [pytest.mark.slow, pytest.mark.sitl]


def test_x6_arducopter_flies_the_reference_plant(sitl_paths: SitlPaths) -> None:
    """[X4], [X6]: lock step holds for a whole flight (no repeated, skipped or restarted
    frame); ArduCopter arms, hovers at the commanded height, reaches the commanded speed,
    lands and disarms; its EKF agrees with the truth; SITL's truth is the plant's state;
    SITL parsed the battery and wind fields. The hover does not oscillate (SIM-F45), and the
    report says which flight-controller settings flew."""
    report = run_reference(sitl_paths, load_model("cone_x"), instance=free_instance())
    assert report["completed"], report
    bridge = report["bridge"]
    assert bridge["frames"] > 50_000
    assert (bridge["duplicates"], bridge["skipped"], bridge["restarts"]) == (0, 0, 0)
    assert bridge["rate_mismatch"] == 0

    hover = report["hover"]
    assert 9.7 < hover["alt_min_m"] <= hover["alt_max_m"] < 10.3
    assert hover["drift_m"] < 0.5 and hover["tilt_max_deg"] < 2.0
    assert hover["ekf_err_max_m"] < 0.5
    assert 1100 < hover["pwm_mean_us"] < 1900
    assert 0.0 < hover["rate_p2p_max_dps"] < HOVER_RATE_P2P_MAX_DPS
    assert hover["pwm_p2p_max_us"] > 0.0
    assert report["fc_params"] == {**CONE_X.params, **load_model("cone_x").fc_params}

    cruise = report["cruise"]
    assert cruise["vn_mean_mps"] == pytest.approx(5.0, abs=0.4)
    assert cruise["pitch_mean_deg"] < -3.0  # nose down to fly north against drag
    assert 9.5 < cruise["alt_min_m"] <= cruise["alt_max_m"] < 10.5

    assert abs(report["land"]["final_alt_m"]) < 0.05
    truth, plant = report["final_truth"], report["plant_final_pos_ned"]
    assert math.dist((truth["n"], truth["e"], truth["d"]), plant) < 0.05
    assert truth["n"] > 20.0  # it did fly north
    assert report["battery"]["used_ah"] > 0.01
    for name in ("quaternion", "velocity_wind", "battery: voltage", "battery: current"):
        assert name in report["json_fields"]


def test_x6_wind_pushes_the_way_it_blows(sitl_paths: SitlPaths) -> None:
    """[X2], [X6]: air that moves east at 5 m/s makes the hovering, north-facing vehicle lean
    west (negative roll) and hold its place, and it still reaches the commanded speed. The
    flight ends in the air (finding XF-8)."""
    wind = Wind(mean_ned=(0.0, 5.0, 0.0), gust_sigma=0.5, seed=11)
    report = run_reference(
        sitl_paths, load_model("cone_x"), instance=free_instance(), wind=wind, land=False
    )
    assert report["completed"], report
    assert report["hover"]["roll_mean_deg"] < -3.0
    assert report["hover"]["drift_m"] < 1.5 and report["hover"]["ekf_err_max_m"] < 0.5
    assert report["cruise"]["vn_mean_mps"] == pytest.approx(5.0, abs=0.5)
    assert report["bridge"]["duplicates"] == 0
