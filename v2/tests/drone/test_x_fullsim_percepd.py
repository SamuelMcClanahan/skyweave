"""[X9], [X11], [C1], [C2], [P1] and [K2]. Fast tier on the reference plant."""

from __future__ import annotations

import json
from collections.abc import Iterator
from dataclasses import replace
from functools import partial
from pathlib import Path

import numpy as np
import pytest

from skyweave2.drone import packets as P
from skyweave2.drone.fullsim.__main__ import main
from skyweave2.drone.fullsim.balloon import BalloonModel
from skyweave2.drone.fullsim.bridge import Simulator
from skyweave2.drone.fullsim.model import load_model
from skyweave2.drone.fullsim.percepd_feed import (
    BoxError,
    FrameRecordSource,
    FrameRow,
    RedBalloonBackend,
    capture_frames,
    judge,
    paint_balloon,
    run_frames,
)
from skyweave2.drone.fullsim.rigid_body import ReferencePlant
from skyweave2.drone.fullsim.world import (
    FrameRecord,
    ReferenceBalloonBody,
    TruthBox,
    World,
    sim_camera,
)
from skyweave2.drone.percepd.sources import EndOfSource
from skyweave2.drone.tracker import Tracker, TrackerConfig
from tests.drone.fc_attitude import FcAttitude


def test_x_percepd_source_uses_bgr_and_simulator_ms() -> None:
    """[X9], [C1]: the source changes colour order and stamps from the simulator."""
    image = np.array([[[201, 43, 17], [45, 60, 108]]], dtype=np.uint8)
    source = FrameRecordSource(
        [FrameRecord(7, 15, 0.0125, None, image), FrameRecord(8, 690, 0.575, None, image)]
    )
    source.open()

    frame = source.read()
    assert frame.t_cap == source.clock() == 12
    assert frame.image.tolist() == [[[17, 43, 201], [108, 60, 45]]]
    assert source.read().t_cap == source.clock() == 575
    with pytest.raises(EndOfSource):
        source.read()
    source.close()


def test_x_red_backend_bounds_the_painted_pixels() -> None:
    """[X11], [C2]: detect the painted ellipse using edges from the image corner."""
    camera = sim_camera()
    truth = TruthBox((942.0, 580.0), (40.0, 24.0), 6.0, 6.0, True)
    backend = RedBalloonBackend()
    (box,) = backend.detect(paint_balloon(camera, truth)[..., ::-1])
    assert (box.x1, box.y1, box.x2, box.y2) == pytest.approx((922.5, 568.5, 962.5, 592.5), abs=1)
    assert backend.detect(paint_balloon(camera, None)[..., ::-1]) == []
    # Pure red below the four-pixel rule and near-white that would wrap on uint8 doubling.
    specks = np.array([[(0, 0, 255)] * 3 + [(160, 160, 230)] * 4], dtype=np.uint8)
    assert backend.detect(specks) == []


def _world(seed: int, position: tuple[float, float, float]) -> World:
    camera = sim_camera()
    model = load_model("cone_x")
    return World(
        Simulator(model, ReferencePlant(model)),
        camera=camera,
        balloon=ReferenceBalloonBody(BalloonModel(), pos_ned=position),
        render_truth=partial(paint_balloon, camera),
        seed=seed,
    )


def _frames(seed: int, count: int) -> Iterator[FrameRecord]:
    world = _world(seed, (1.0, 0.0, -6.0))
    yield from capture_frames(world, (count - 1) * world.frame_every)
    world.balloon = None
    yield from capture_frames(world, world.frame_every)


def test_x_reference_pictures_reach_percepd_and_the_tracker() -> None:
    """[X9], [X11], [P1], [C2], [K2]: the real pipeline and tracker accept a seeded run."""
    config = TrackerConfig(id_base=0)
    count = config.m_confirm + 1
    rows, packets = run_frames(_frames(13, count), RedBalloonBackend())
    encoded = [P.encode(packet) for packet in packets]
    decoded = [P.decode(P.PacketKind.DETECTION, data) for data in encoded]
    assert decoded == packets
    assert [packet.frame_seq for packet in decoded] == [0, 1, 2, 3]
    assert [packet.t_cap for packet in decoded] == [12, 25, 37, 50]
    assert [(row.index, row.t_cap) for row in rows] == [(0, 12), (1, 25), (2, 37), (3, 50)]
    assert judge(rows) == []
    for row, packet in zip(rows[:-1], decoded[:-1], strict=True):
        assert row.boxes == packet.boxes and len(packet.boxes) == 1
        assert row.error is not None and row.error.centre_px < 0.5
        assert row.error.width_px == pytest.approx(0.0, abs=1.5)
        assert row.error.height_px == pytest.approx(0.0, abs=1.5)
    assert rows[-1].truth is None and rows[-1].error is None
    assert rows[-1].boxes == decoded[-1].boxes == ()

    _, repeated = run_frames(_frames(13, count), RedBalloonBackend())
    assert [P.encode(packet) for packet in repeated] == encoded

    tracker = Tracker(config, sim_camera(), FcAttitude())
    tracks = [tracker.update(packet) for packet in decoded[:-1]]
    (first,) = tracks[0]
    (confirmed,) = tracks[-1]
    assert first.state is P.TrackState.TENTATIVE
    assert confirmed.state is P.TrackState.CONFIRMED and confirmed.track_id == first.track_id
    truth = rows[-2].truth
    assert truth is not None
    assert (confirmed.u, confirmed.v_px) == pytest.approx(truth.centre_px, abs=1)


def test_x_percepd_checks_raw_pixels_and_excludes_clipped_truth() -> None:
    """[C2], [X11]: raw pixel centres agree even when percepd scales the source."""
    rgb = np.zeros((16, 32, 3), dtype=np.uint8)
    rgb[5:9, :4] = (230, 20, 20)
    full = TruthBox((1.5, 6.5), (4.0, 4.0), 6.0, 6.0, True)
    clipped = replace(full, size_px=(5.0, 4.0))
    rows, _ = run_frames(
        [FrameRecord(0, 15, 0.0125, full, rgb), FrameRecord(1, 30, 0.025, clipped, rgb)],
        RedBalloonBackend(),
    )
    assert rows[0].fully_in_view and not rows[1].fully_in_view
    for row, width_error in zip(rows, (0.0, -1.0), strict=True):
        assert row.error is not None
        assert row.error.centre_px == pytest.approx(0.0)
        assert (row.error.width_px, row.error.height_px) == pytest.approx((width_error, 0.0))


def test_x_percepd_verdict_enforces_coverage_and_both_error_limits() -> None:
    """[X11]: Provisional inclusive limits on found share, median and worst error."""
    truth = TruthBox((942.0, 580.0), (40.0, 24.0), 6.0, 6.0, True)

    def shifted(offset: float) -> FrameRow:
        box = P.Box(x=922 + offset, y=568, w=40, h=24, conf=1)
        return FrameRow(0, 12, truth, True, (box,), BoxError(offset, 0.0, 0.0))

    good = shifted(3.0)
    miss = replace(good, boxes=(), error=None)
    assert judge([good] * 18 + [shifted(10.0), miss]) == []
    assert judge([good] * 18 + [miss, miss]) == [
        "the balloon was found in 18 of 20 wholly visible frames"
    ]
    assert judge([shifted(3.01)] * 20) == ["box centre error: median 3.01 px, limit 3"]
    assert judge([good] * 19 + [shifted(10.01)]) == [
        "box centre error: worst frame 10.01 px, limit 10"
    ]


@pytest.mark.parametrize("seconds, status, count", [("0.025", 0, 2), ("0", 1, 0)])
def test_x_percepd_check_reference_writes_report_and_packets(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], seconds: str, status: int, count: int
) -> None:
    """[X11], [P1]: the command reports the verdict and writes packets that decode."""
    assert (
        main(
            [
                "percepd-check",
                "--seed",
                "1",
                "--out",
                str(tmp_path),
                "--plant",
                "reference",
                "--seconds",
                seconds,
            ]
        )
        == status
    )
    output = capsys.readouterr()
    report = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
    assert report["summary"] == json.loads(output.out)
    assert report["summary"]["passed"] == (status == 0)
    assert ("FAIL: " in output.err) == (status == 1)
    assert len(report["rows"]) == count
    assert bool(report["problems"]) == (status == 1)
    lines = (tmp_path / "detections.jsonl").read_bytes().splitlines()
    assert len(lines) == count
    for row, line in zip(report["rows"], lines, strict=True):
        packet = P.decode(P.PacketKind.DETECTION, line)
        assert packet.frame_seq == row["index"] and packet.t_cap == row["t_cap"]
