"""B series: the motor bench dashboard, ``deploy/bench/bench_dashboard.py`` and
``dashboard.html`` (decision SIM-D5; finding SIM-F14 in DRONE_CONTRACTS_D0.md §11.7).

Fast tier, no FC. The dashboard is a front end for what the console logs. The tests hold
three things: without a controller it only reads (GET on two paths of 127.0.0.1, nothing
else; control with a controller is in ``test_b_bench_control.py``); a value that
is not fresh reaches the page as missing, not as the last number (SIM-F13); the page
needs nothing from outside this computer, so it works on a bench with no network.
"""

from __future__ import annotations

import importlib.util
import json
import re
import sys
import urllib.error
import urllib.request
from pathlib import Path
from types import ModuleType

import pytest

BENCH = Path(__file__).resolve().parents[2] / "deploy" / "bench"


@pytest.fixture(scope="module")
def dash() -> ModuleType:
    sys.path.insert(0, str(BENCH))  # the dashboard takes Snapshot and STALE_S from motor_bench.py
    spec = importlib.util.spec_from_file_location("bench_dashboard", BENCH / "bench_dashboard.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class StillLink:
    """An FC link whose telemetry stopped: every value of its snapshot is missing."""

    error = None
    armed = False
    rc_count = 0
    tlog_path = None
    tlog_bytes = 0
    texts = [(3.0, "<b>Motor Test: Motor Emergency Stopped</b>")]

    def __init__(self, dash: ModuleType) -> None:
        self._snapshot = dash.Snapshot

    def snapshot(self):  # noqa: ANN201
        return self._snapshot(42.0)

    def silent_s(self) -> float:
        return 7.5


def test_b_sim_f13_stale_values_reach_the_page_as_missing(dash: ModuleType) -> None:
    stale = dash.Snapshot(42.0)
    assert dash.history_row(stale) == [42.0, None, None, None, None, None, None, None, None,
                                       None, None]
    live = dash.Snapshot(43.0, 24.1, 9.0, (0, 9000, 0, 0), (30, 41, 30, 30),
                         (1000, 1300, 1000, 1000), (1.0, -2.0, 90.0))
    history = [dash.history_row(stale), dash.history_row(live)]
    state = dash.build_state(stale, history, 42.0, {"error": None}, [], {})
    assert state["snap"] == {"volts": None, "amps": None, "rpm": [], "esc_temp": [], "pwm": [],
                             "attitude": None}
    # Only the samples after `since` go out again.
    assert state["history"] == [[43.0, 24.1, 9.0, 0, 9000, 0, 0, 1000, 1300, 1000, 1000]]
    # A link that stopped has no snapshot at all.
    assert dash.build_state(None, history, -1.0, {"error": "OSError"}, [], {})["snap"] is None


def test_b_sim_f22_the_page_names_motors_only_from_the_fc(dash: ModuleType,
                                                          tmp_path: Path) -> None:
    class RemappedLink(StillLink):
        def output_params(self) -> dict[str, float]:
            return {"SERVO1_FUNCTION": 36.0, "SERVO2_FUNCTION": 34.0, "SERVO3_FUNCTION": 33.0,
                    "SERVO4_FUNCTION": 35.0, "FRAME_CLASS": 1.0, "FRAME_TYPE": 1.0}

    def outputs(link: object, port: int) -> object:
        ui = dash.serve(link, tmp_path, port)
        try:
            with urllib.request.urlopen(ui.url + "state.json?since=-1", timeout=5) as res:
                return json.load(res)["outputs"]
        finally:
            ui.close()

    # Telemetry comes by output: with the remap of SIM-D9, output 1 is motor B's.
    assert [o["letter"] for o in outputs(RemappedLink(dash), 18775)] == ["B", "C", "A", "D"]
    # A link that has not seen the functions: nothing is named.
    assert outputs(StillLink(dash), 18785) is None
    # The page holds no table of its own that ties an output to a letter.
    page = dash.PAGE.read_text(encoding="utf-8")
    assert "letter:" not in page and "data-out" not in page and "applyOutputs(d.outputs" in page


def test_b_the_dashboard_only_reads(dash: ModuleType, tmp_path: Path) -> None:
    (tmp_path / "motor-runs.csv").write_text(
        "motor,throttle_pct,seconds,status,rpm\nB,30.0,2.0,refused: failed (4),\n",
        encoding="utf-8",
    )
    ui = dash.serve(StillLink(dash), tmp_path, 18765)
    try:
        assert ui.url.startswith("http://127.0.0.1:")
        with urllib.request.urlopen(ui.url + "state.json?since=-1", timeout=5) as res:
            state = json.load(res)
        assert state["snap"]["volts"] is None and state["link"]["silent_s"] == 7.5
        assert state["runs"] == [{"motor": "B", "throttle_pct": "30.0", "seconds": "2.0",
                                  "status": "refused: failed (4)", "rpm": ""}]
        with urllib.request.urlopen(ui.url, timeout=5) as res:
            assert b"SkyWeave motor bench" in res.read()
        # No other path, and no file of the folder or the repository by its name.
        for path in ("motor-runs.csv", "../motor_bench.py", "state.json/../../x"):
            with pytest.raises(urllib.error.HTTPError) as err:
                urllib.request.urlopen(ui.url + path, timeout=5)
            assert err.value.code == 404
        # No controller was given, so nothing can be asked for: a POST finds no path,
        # the state says that control is off, and the page's address carries no key.
        for path in ("control", "state.json"):
            request = urllib.request.Request(ui.url + path, data=b'{"action": "stop"}',
                                             method="POST")
            with pytest.raises(urllib.error.HTTPError) as err:
                urllib.request.urlopen(request, timeout=5)
            assert err.value.code == 404
        assert state["control"] == {"enabled": False}
        assert ui.window_url == ui.url
    finally:
        ui.close()


def test_b_the_page_needs_nothing_from_outside(dash: ModuleType) -> None:
    page = dash.PAGE.read_text(encoding="utf-8")
    links = set(re.findall(r"https?://[^\s\"'`<>)]+", page))
    assert links == {"http://www.w3.org/2000/svg"}  # an XML namespace name, never fetched
    assert "<link" not in page and "@import" not in page and 'src="' not in page
    # Text from the FC and from the CSV goes in as text, never as markup.
    assert "innerHTML" not in page
    # The dashboard module itself sends nothing to the FC.
    source = dash.PAGE.with_name("bench_dashboard.py").read_text(encoding="utf-8")
    for forbidden in ("motor_test", "command_long", "param_", "stop_motor"):
        assert forbidden not in source
