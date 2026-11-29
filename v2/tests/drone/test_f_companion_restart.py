"""F series: the Cubie service starts the companion again only after the FC has seen its
loss (decision B-D9, DRONE_CONTRACTS_D0.md §11.4; closes finding B-F37).

The FC goes to RTL when the companion's HEARTBEAT stops for ``FS_GCS_TIMEOUT`` (B-D5).
A new companion process sends a heartbeat when it starts and is not primed, so a start
inside the timeout hides the loss. The gap between the last heartbeat of the old process
and the first of the new one is the service's ``RestartSec`` or more: the start time of
the program adds to it. For a restart that systemd does by itself, nothing makes it
shorter. A restart by the operator (``systemctl restart``) does not wait; that is an
operator rule (B-F51), not a line this test can read.

The two numbers live in two deploy files that are loaded on two machines. This test ties
them: it reads ``FS_GCS_TIMEOUT`` from the FC parameter baseline and ``RestartSec`` from
the unit file, and fails when the delay is not above the timeout plus
:data:`RESTART_MARGIN_S`.

The check is here and not in ``check_params.py``. That script is about the FC file: each
of its rules takes the parameter values only, and it runs for a parameter file with no
checkout of the Cubie directory next to it.

Fast tier only. The gap on the board is a bench check (B-F39, B-F53). The SITL
measurement of the gap (B-F52) and the runs of these lines under a real systemd (B-F54)
are findings, not tests.
"""

from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path
from types import ModuleType

import pytest

DEPLOY_DIR = Path(__file__).resolve().parents[2] / "deploy"
FC_DIR = DEPLOY_DIR / "fc"
BASELINE = FC_DIR / "skyweave_cone_x.param"
COMPANION_UNIT = DEPLOY_DIR / "cubie" / "skyweave-companion.service"

RESTART_MARGIN_S = 1.5
"""B-D9: ``RestartSec`` must be more than ``FS_GCS_TIMEOUT`` plus this (Provisional).

Declared on 2026-11-28, before the SITL measurement of the gap. 0.3 s of it is the time
the FC took to act after the timeout in SITL (3.0 to 3.3 s for a 3 s timeout, B-F33).
The other 1.2 s is reserve for what SITL cannot show: the loop timing of the real FC and
the UART. The heartbeat phase and the start time of the program are not counted: both
only add to the gap, and the phase can be 0."""

PLAIN_SECONDS = re.compile(r"^(\d+(?:\.\d+)?)\s*(?:s|sec)?$", re.ASCII)
"""A systemd time span written as plain seconds (``5``, ``5s``, ``5 s``, ``4.6``).
systemd also takes ``500ms`` or ``1min 5s``; this test does not parse those and reports
them. ASCII digits only: systemd refuses any other digit and then uses its default of
100 ms (B-F54)."""


def _check_params() -> ModuleType:
    """``check_params.py`` is a script beside the parameter file, not a package module."""
    spec = importlib.util.spec_from_file_location("fc_check_params", FC_DIR / "check_params.py")
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # its dataclass looks the module up while it loads
    spec.loader.exec_module(module)
    return module


def _baseline() -> dict[str, float]:
    return _check_params().parse_param_file(BASELINE)


def _service_settings(unit_text: str) -> dict[str, list[str]]:
    """Every ``KEY=value`` of the ``[Service]`` section, in file order.

    A key can occur more than once; systemd then uses the last value, so the caller
    refuses that for the keys it reads. Lines end at a newline only, as in systemd.
    This reader does not join a line that ends with a backslash to the next one, as
    systemd does; :func:`restart_delay_problems` reports such a line."""
    out: dict[str, list[str]] = {}
    section = ""
    for raw in unit_text.split("\n"):
        line = raw.strip()
        if not line or line[0] in "#;":
            continue
        if line.startswith("[") and line.endswith("]"):
            section = line[1:-1]
            continue
        key, sep, value = line.partition("=")
        if section == "Service" and sep:
            out.setdefault(key.strip(), []).append(value.strip())
    return out


def _one_time_span(settings: dict[str, list[str]], key: str, problems: list[str]) -> float | None:
    """The value of ``key`` in seconds, or None with a line added to ``problems``."""
    values = settings.get(key, [])
    if len(values) != 1:
        problems.append(f"{key} is set {len(values)} times in [Service]; expected one time")
        return None
    match = PLAIN_SECONDS.match(values[0])
    if match is None:
        problems.append(f"{key}={values[0]} is not written as plain seconds")
        return None
    return float(match.group(1))


def restart_delay_problems(unit_text: str, params: dict[str, float]) -> list[str]:
    """Why this unit can start the companion again before the FC has seen the loss.

    An empty list means the B-D9 rule holds: ``RestartSec`` is above ``FS_GCS_TIMEOUT``
    plus the margin, and no other line of the unit lets systemd use a shorter delay."""
    problems: list[str] = []
    settings = _service_settings(unit_text)
    # systemd joins a line that ends with a backslash to the next line, so the line
    # above ``RestartSec=`` can take it away (systemd then uses 100 ms, B-F54). This
    # check does not join lines; it reports the backslash and so fails closed.
    for raw in unit_text.split("\n"):
        line = raw.strip()
        if line.endswith("\\") and line[0] not in "#;":
            problems.append(f"line continuation (a backslash at the end) in the unit: {line!r}")
    if settings.get("Restart") != ["always"]:
        problems.append(f"Restart is {settings.get('Restart')}; expected one line, always")
    timeout_s = params.get("FS_GCS_TIMEOUT")
    if timeout_s is None:
        problems.append("the parameter file has no FS_GCS_TIMEOUT line")
    delay_s = _one_time_span(settings, "RestartSec", problems)
    if delay_s is not None and timeout_s is not None:
        floor_s = timeout_s + RESTART_MARGIN_S
        if not delay_s > floor_s:
            problems.append(
                f"RestartSec is {delay_s:g} s; it must be above FS_GCS_TIMEOUT "
                f"({timeout_s:g} s) plus {RESTART_MARGIN_S:g} s = {floor_s:g} s"
            )
    # systemd: the delay grows from RestartSec to RestartMaxDelaySec in RestartSteps
    # steps. If RestartMaxDelaySec is below RestartSec, systemd lowers RestartSec to it.
    if "RestartMaxDelaySec" in settings or "RestartSteps" in settings:
        max_s = _one_time_span(settings, "RestartMaxDelaySec", problems)
        if max_s is not None and delay_s is not None and not max_s > delay_s:
            problems.append(
                f"RestartMaxDelaySec is {max_s:g} s; it must be above RestartSec ({delay_s:g} s)"
            )
    return problems


def _with_setting(unit_text: str, key: str, value: str | None) -> str:
    """The unit text with its one ``key=`` line changed to ``value`` (None: removed)."""
    line = re.compile(rf"^{key}=.*\n", re.MULTILINE)
    assert len(line.findall(unit_text)) == 1, key
    return line.sub("" if value is None else f"{key}={value}\n", unit_text)


# ---------------------------------------------------------------------------
# Fast tier
# ---------------------------------------------------------------------------


def test_bd9_restart_delay_is_above_the_fc_failsafe_timeout() -> None:
    """B-D9: the unit file that install.sh puts on the Cubie holds the rule against the
    FC parameter baseline. The floor comes from the baseline's own ``FS_GCS_TIMEOUT``."""
    params = _baseline()
    unit_text = COMPANION_UNIT.read_text(encoding="utf-8")
    assert restart_delay_problems(unit_text, params) == []


@pytest.mark.parametrize(
    ("key", "value", "holds"),
    [
        ("RestartSec", "1", False),  # the value before B-D9: the 2.0 s gap of B-F37
        ("RestartSec", "3", False),  # the timeout itself: the FC acts at 3.0 to 3.3 s
        ("RestartSec", "4.5", False),  # timeout plus margin exactly: not above
        ("RestartSec", "4.6", True),
        ("RestartSec", "5s", True),  # systemd reads these three as 5 s (B-F54)
        ("RestartSec", "5 s", True),
        ("RestartSec", "5sec", True),
        ("RestartSec", "500ms", False),  # not plain seconds: reported, not guessed
        ("RestartSec", "\u0665", False),  # ARABIC-INDIC DIGIT FIVE: systemd uses 100 ms
        # systemd joins the two lines: Environment gets the text and RestartSec is 100 ms.
        ("Restart", "always\nEnvironment=A=1 \\", False),
        ("RestartSec", "5\nRestartSec=1", False),  # systemd uses the last line
        ("RestartSec", None, False),  # the systemd default is 100 ms
        ("RestartMaxDelaySec", "4", False),  # systemd would lower RestartSec to 4 s
        ("RestartMaxDelaySec", "5", False),
        ("RestartMaxDelaySec", None, False),  # RestartSteps with no end value
        ("Restart", "on-failure", False),  # not this unit's rule; the test must see it
    ],
)
def test_bd9_restart_delay_check_discriminates(key: str, value: str | None, holds: bool) -> None:
    """B-D9: the check fails for each unit line that lets the companion come back before
    the FC acts (``RestartSec`` 1 and 3 among them) and passes just above the floor."""
    unit_text = _with_setting(COMPANION_UNIT.read_text(encoding="utf-8"), key, value)
    assert (restart_delay_problems(unit_text, _baseline()) == []) is holds


@pytest.mark.parametrize(
    ("timeout_s", "holds"),
    [(3.0, True), (3.4, True), (3.5, False), (4.0, False), (5.0, False), (None, False)],
)
def test_bd9_a_longer_fc_timeout_fails_the_check(timeout_s: float | None, holds: bool) -> None:
    """B-D9: the tie works from the FC side too. A baseline with a longer
    ``FS_GCS_TIMEOUT`` (5 s is the ArduCopter default), or with no such line, fails until
    the unit's delay follows. The 3.4 / 3.5 pair pins the margin against the unit's 5 s."""
    params = dict(_baseline())
    del params["FS_GCS_TIMEOUT"]
    if timeout_s is not None:
        params["FS_GCS_TIMEOUT"] = timeout_s
    unit_text = COMPANION_UNIT.read_text(encoding="utf-8")
    assert (restart_delay_problems(unit_text, params) == []) is holds
