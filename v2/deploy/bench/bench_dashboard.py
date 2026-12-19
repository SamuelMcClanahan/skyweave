"""The motor bench dashboard: a local page that shows what the console logs.

Decision SIM-D5 and finding SIM-F14 (DRONE_CONTRACTS_D0.md section 11.7).

``motor_bench.py spin`` starts it. It is a front end for the same data the console
writes: the link's telemetry, the rows of ``motor-runs.csv`` and the size of the
session's ``.tlog``. It reads; it has no way to turn a motor or to write to the FC.
The server listens on 127.0.0.1 only and answers GET for two paths: ``/`` (the page,
``dashboard.html``, with no outside resource) and ``/state.json``.

The page shows a value only while it is fresh (``motor_bench.STALE_S``); a stale value
is a dash, not the last number.
"""

from __future__ import annotations

import csv
import json
import shutil
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from motor_bench import STALE_S, BenchError, Snapshot

HERE = Path(__file__).resolve().parent
PAGE = HERE / "dashboard.html"
WINDOW = HERE / "dashboard_window.swift"
SAMPLE_S = 0.1
HISTORY = 900  # 90 s at 10 samples per second
RUNS_SHOWN = 50


def history_row(s: Snapshot) -> list[object]:
    """One chart sample: t, volts, amps, four RPM, four outputs. Missing is ``None``."""

    def four(values: tuple[int, ...]) -> list[object]:
        return [*values[:4], *[None] * (4 - len(values[:4]))]

    return [round(s.t, 2), s.volts, s.amps, *four(s.rpm), *four(s.pwm)]


def read_runs(folder: Path) -> list[dict[str, str]]:
    path = folder / "motor-runs.csv"
    if not path.exists():
        return []
    with path.open(encoding="utf-8", newline="") as fh:
        return list(csv.DictReader(fh))


def build_state(
    snap: Snapshot | None, history: list[list[object]], since: float, link_info: dict[str, object],
    runs: list[dict[str, str]], files: dict[str, object],
) -> dict[str, object]:
    """The JSON of ``/state.json``. ``snap`` is ``None`` when the link has stopped."""
    return {
        "t": snap.t if snap else None,
        "stale_s": STALE_S,
        "snap": None if snap is None else {
            "volts": snap.volts,
            "amps": snap.amps,
            "rpm": list(snap.rpm),
            "esc_temp": list(snap.esc_temp),
            "pwm": list(snap.pwm),
            "attitude": list(snap.attitude) if snap.attitude else None,
        },
        "history": [row for row in history if row[0] > since],
        "link": link_info,
        "runs": runs[-RUNS_SHOWN:],
        "runs_total": len(runs),
        "files": files,
    }


class Dashboard:
    """The sampler and the HTTP server. ``close`` stops both."""

    def __init__(self, link: object, out: Path, port: int) -> None:
        self._link = link
        self._out = out
        self._history: deque[list[object]] = deque(maxlen=HISTORY)
        self._last: Snapshot | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        dashboard = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self) -> None:  # noqa: N802 - the base class's name
                url = urlparse(self.path)
                if url.path == "/":
                    self._send(200, "text/html; charset=utf-8", PAGE.read_bytes())
                elif url.path == "/state.json":
                    try:
                        since = float(parse_qs(url.query).get("since", ["-1"])[0])
                    except ValueError:
                        since = -1.0
                    body = json.dumps(dashboard.state(since)).encode()
                    self._send(200, "application/json", body)
                else:
                    self._send(404, "text/plain", b"not found")

            def _send(self, code: int, kind: str, body: bytes) -> None:
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *_args: object) -> None:  # the prompt stays clean
                return

        self.handler = Handler
        self._server = None
        for candidate in range(port, port + 10):
            try:
                self._server = ThreadingHTTPServer(("127.0.0.1", candidate), Handler)
                break
            except OSError:
                continue
        if self._server is None:
            raise BenchError(f"no free port from {port} to {port + 9} for the dashboard")
        self.url = f"http://127.0.0.1:{self._server.server_address[1]}/"
        self._threads = [
            threading.Thread(target=self._server.serve_forever, daemon=True),
            threading.Thread(target=self._sample, daemon=True),
        ]
        for thread in self._threads:
            thread.start()

    def _sample(self) -> None:
        while not self._stop.is_set():
            try:
                snap = self._link.snapshot()  # type: ignore[attr-defined]
            except BenchError:
                snap = None
            with self._lock:
                self._last = snap
                if snap is not None:
                    self._history.append(history_row(snap))
            self._stop.wait(SAMPLE_S)

    def state(self, since: float) -> dict[str, object]:
        link = self._link
        with self._lock:
            snap = self._last
            history = list(self._history)
        tlog = getattr(link, "tlog_path", None)
        raw = self._out / "motor-raw.csv"
        return build_state(
            snap, history, since,
            {
                "error": getattr(link, "error", None),
                "silent_s": round(link.silent_s(), 2),  # type: ignore[attr-defined]
                "armed": bool(getattr(link, "armed", False)),
                "rc": int(getattr(link, "rc_count", 0)),
                "texts": [[round(t, 1), text] for t, text in getattr(link, "texts", [])],
            },
            read_runs(self._out),
            {
                "folder": str(self._out),
                "tlog": tlog.name if tlog else None,
                "tlog_bytes": int(getattr(link, "tlog_bytes", 0)),
                "raw_bytes": raw.stat().st_size if raw.exists() else 0,
            },
        )

    def close(self) -> None:
        self._stop.set()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()


def serve(link: object, out: Path, port: int) -> Dashboard:
    return Dashboard(link, out, port)


def open_window(url: str) -> None:
    """Show the page in its own Mac window (``dashboard_window.swift``); if Swift is not
    there, in the default browser."""
    swift = shutil.which("swift")
    if swift and WINDOW.exists():
        subprocess.Popen([swift, str(WINDOW), url], stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)
        print("The dashboard window opens in a few seconds (Swift starts it).")
        return
    opener = shutil.which("open")
    if opener:
        subprocess.Popen([opener, url])
    else:
        print(f"Open {url} in a browser.")
        time.sleep(0)
