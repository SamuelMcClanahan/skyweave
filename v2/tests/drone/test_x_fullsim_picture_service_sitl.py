"""Provisional [X18], [X14], [X12], [X4]: rendered delivery with real SITL."""

from __future__ import annotations

import json
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import probe_seeds
from skyweave2.drone.sitl import SitlPaths, free_instance


@pytest.mark.slow
@pytest.mark.sitl
def test_x18_s2_lands_with_bridge_pictures(tmp_path: Path, sitl_paths: SitlPaths) -> None:
    instance = free_instance(52, 64)
    seed = probe_seeds("S2", 2)[1]
    command = [sys.executable, "-m", "skyweave2.drone.fullsim"]
    common = ["--seed", str(seed), "--vehicle", "cone_x_tmotor", "--instance", str(instance)]
    log_path = tmp_path / "serve.log"
    out = tmp_path / "run"
    with log_path.open("wb") as log:
        server = subprocess.Popen(
            [*command, "serve", "--plant", "reference", "--pictures", *common],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            deadline = time.monotonic() + 30
            while not log_path.read_text().startswith("serving "):
                assert server.poll() is None and time.monotonic() < deadline, log_path.read_text()
                time.sleep(0.05)
            result = subprocess.run(
                [
                    *command,
                    "loop",
                    "--external",
                    "--pictures",
                    "rendered",
                    "--scenario",
                    "S2",
                    "--speedup",
                    "1",
                    "--out",
                    str(out),
                    *common,
                ],
                capture_output=True,
                text=True,
                timeout=1200,
                check=False,
            )
        finally:
            if server.poll() is None:
                server.send_signal(signal.SIGINT)
            server.wait(timeout=10)

    assert result.returncode == 0, (result.stdout, result.stderr, log_path.read_text())
    report = json.loads(result.stdout)
    assert report["end_reason"] == END_LANDED
    assert report["passed"], report["checks"]
    assert report["replay_ok"]
    assert report["plant"]["picture_service"]["kind"] == "painted"
    run_dir = out / "pure_pursuit" / "rep1" / "S2" / str(seed)
    hit = json.loads((run_dir / "hit.json").read_text())
    assert hit["hit_in_pass"], hit
    detection = json.loads((run_dir / "detect.json").read_text())
    assert detection["target_wholly_in_view"] > 0
    assert detection["target_found"] / detection["target_wholly_in_view"] >= 0.95, detection
    counters = json.loads(log_path.read_text().splitlines()[-1])["pictures"]
    assert counters["frames"] == counters["released"] == detection["frames_delivered"]
    assert counters["disconnected"] == counters["timed_out"] == counters["refused"] == 0
