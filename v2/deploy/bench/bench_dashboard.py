"""The motor bench dashboard: a local page that shows what the console logs.

Decisions SIM-D5 and SIM-D6, findings SIM-F14 and SIM-F16 (DRONE_CONTRACTS_D0.md
section 11.7).

``motor_bench.py spin`` starts it. It is a front end for the same data the console
writes: the link's telemetry, the rows of ``motor-runs.csv`` and the size of the
session's ``.tlog``. This module reads; nothing in it sends to the FC.
The server listens on 127.0.0.1 only and answers GET for two paths: ``/`` (the page,
``dashboard.html``, with no outside resource) and ``/state.json``.

Control (decision SIM-D6) is one more path, ``POST /control``, and only when ``spin``
gave the server a controller (``bench_control.py``, which holds everything that can
reach the FC). Any web page in a browser on this computer can send a request to
127.0.0.1, so the path is closed to all but this session's own page:
the request must carry the session's token in the ``X-Bench-Token`` header (a header
that another site's page cannot set without a permission this server never gives), its
``Host`` must be this server's own address, and its ``Origin``, if it has one, too.
The token goes to the page in the address's fragment, which is not sent on.

The page shows a value only while it is fresh (``motor_bench.STALE_S``); a stale value
is a dash, not the last number.
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import subprocess
import threading
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from motor_bench import STALE_S, BenchError, Snapshot, output_motors

HERE = Path(__file__).resolve().parent
PAGE = HERE / "dashboard.html"
WINDOW = HERE / "dashboard_window.swift"
SAMPLE_S = 0.1
HISTORY = 900  # 90 s at 10 samples per second
RUNS_SHOWN = 50
MAX_BODY = 4096  # bytes of a control request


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
    control: dict[str, object] | None = None,
    outputs: list[dict[str, object] | None] | None = None,
) -> dict[str, object]:
    """The JSON of ``/state.json``. ``snap`` is ``None`` when the link has stopped.

    ``outputs`` is what each of outputs 1 to 4 turns (``motor_bench.output_motors``), or
    ``None`` when the FC did not say: the page then names no motor.
    """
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
        "control": control if control is not None else {"enabled": False},
        "outputs": outputs,
    }


class Dashboard:
    """The sampler and the HTTP server. ``close`` stops both."""

    def __init__(self, link: object, out: Path, port: int, control: object = None) -> None:
        self._link = link
        self._out = out
        self._history: deque[list[object]] = deque(maxlen=HISTORY)
        self._last: Snapshot | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        dashboard = self
        control = self._control = control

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
                    key_ok = control is not None and control.authorized(
                        self.headers.get("X-Bench-Token"))
                    if key_ok:
                        control.touch()
                    body = json.dumps(dashboard.state(since, key_ok)).encode()
                    self._send(200, "application/json", body)
                else:
                    self._send(404, "text/plain", b"not found")

            def do_POST(self) -> None:  # noqa: N802 - the base class's name
                if control is None or urlparse(self.path).path != "/control":
                    self._send(404, "text/plain", b"not found")
                    return
                origin = self.headers.get("Origin")
                if (self.headers.get("Host") not in dashboard.hosts
                        or (origin is not None and origin not in dashboard.origins)
                        or not control.authorized(self.headers.get("X-Bench-Token"))):
                    self._send(403, "text/plain", b"refused")
                    return
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 < length <= MAX_BODY:
                        # Take what was sent (up to a limit) so that the answer arrives.
                        self.rfile.read(max(0, min(length, 16 * MAX_BODY)))
                        raise ValueError
                    payload = json.loads(self.rfile.read(length))
                except ValueError:
                    self._send(400, "text/plain", b"bad request")
                    return
                ok, text = control.handle(payload)
                body = json.dumps({"ok": ok, "text": text}).encode()
                self._send(200, "application/json", body)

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
        number = self._server.server_address[1]
        self.url = f"http://127.0.0.1:{number}/"
        self.hosts = (f"127.0.0.1:{number}", f"localhost:{number}")
        self.origins = tuple(f"http://{host}" for host in self.hosts)
        # The page takes the token from the fragment; without it the page only shows.
        self.window_url = self.url + (f"#k={control.token}" if control is not None else "")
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

    def state(self, since: float, key_ok: bool = False) -> dict[str, object]:
        """``key_ok``: the page that asks holds this session's key. A window left open
        from an earlier console does not, and the page says so (finding SIM-F22)."""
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
                # Not known (None) is shown as armed: the page never says "disarmed"
                # on no evidence.
                "armed": getattr(link, "armed", False) is not False,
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
            {**self._control.status(), "key_ok": key_ok}  # type: ignore[attr-defined]
            if self._control is not None else None,
            # What the link has seen of the FC's output functions; this module asks for nothing.
            output_motors(seen()) if (seen := getattr(link, "output_params", None)) else None,
        )

    def close(self) -> None:
        self._stop.set()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()


def serve(link: object, out: Path, port: int, control: object = None) -> Dashboard:
    return Dashboard(link, out, port, control)


def open_window(url: str) -> None:
    """Show the page in its own Mac window (``dashboard_window.swift``); if Swift is not
    there, in the default browser. The window gets this console's process number and
    ends with it: a window left open holds an old key (finding SIM-F22)."""
    swift = shutil.which("swift")
    if swift and WINDOW.exists():
        subprocess.Popen([swift, str(WINDOW), url, str(os.getpid())],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)
        print("The dashboard window opens in a few seconds (Swift starts it).")
        return
    opener = shutil.which("open")
    if opener:
        subprocess.Popen([opener, url])
    else:
        print(f"Open {url} in a browser.")
