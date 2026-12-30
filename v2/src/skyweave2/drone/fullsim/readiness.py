"""Fly named fullsim readiness suites and write one deterministic report ([X16]).

Readiness runs are Provisional development evidence on probe seeds. They reuse
the sweep's checked value conversion, worker pool, SITL retry and instance
allocation, then judge each suite against the expectation written in its plan.
"""

from __future__ import annotations

import copy
import json
import math
import re
import shutil
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from skyweave2.drone.fullsim.faults import Fault, parse_fault
from skyweave2.drone.fullsim.loop import PlantSpec
from skyweave2.drone.fullsim.sweep import (
    Case,
    RunRow,
    _check_grid_camera,
    _finite_number,
    _grid_spec,
    _nonnegative_int,
    _picture_options,
    _run_tasks,
    _stats,
    _Task,
    _uint32,
    _wall_scale,
    git_revision,
    plan_id,
)
from skyweave2.drone.harness.batch import plan_seeds, versions
from skyweave2.drone.harness.camera_sim import BENCH_TIMING_20261221
from skyweave2.drone.harness.scorecard import END_LANDED
from skyweave2.drone.harness.seeds import ALL_SCENARIOS, SeedSet
from skyweave2.drone.harness.sitl_loop import RunSpec
from skyweave2.drone.packets import canonical_json
from skyweave2.drone.sitl import SitlPaths

SCHEMA = "skyweave.fullsim.readiness/1"

_PLAN_KEYS = {
    "schema",
    "name",
    "vehicle",
    "law",
    "label",
    "source",
    "not_covered",
    "suites",
}
_SUITE_REQUIRED = {"name", "what", "scenarios", "seeds", "expect"}
_SUITE_KEYS = _SUITE_REQUIRED | {
    "pictures",
    "detector",
    "sensor_step",
    "values",
    "camera_timing",
    "min_hits",
    "known",
    "wall_scale",
    "faults",
}
_EXPECTATIONS = ("hit", "safe", "report")
_OUTPUT_NAMES = {"readiness.json", "readiness.md"}
_SUITE_MARKER = ".skyweave-readiness-suite"
_ABSOLUTE_PATH = re.compile(
    r"(?<![A-Za-z0-9_.-])/(?:[^\s,;:'\")]+/)*[^\s,;:'\")]*"
    r"|[A-Za-z]:\\(?:[^\s,;:'\")]+\\?)*"
)
_FINAL_LINE = (
    "Every number is Provisional, from a simulator, on probe seeds, and is not "
    "an acceptance result."
)


@dataclass(frozen=True, kw_only=True)
class ReadinessSuite:
    """One checked suite and its effective settings."""

    name: str
    what: str
    scenarios: tuple[str, ...]
    seeds: int
    pictures: str | None
    detector: str | None
    sensor_step: bool | None
    values: Mapping[str, float]
    camera_timing: str | None
    expect: str
    min_hits: int | None
    known: str | None
    wall_scale: float | None
    faults: tuple[Fault, ...]

    @property
    def run_count(self) -> int:
        return len(self.scenarios) * self.seeds

    def case(self, vehicle: str) -> Case:
        return Case(
            name=self.name,
            values=dict(self.values),
            camera_timing=self.camera_timing,
            vehicle=vehicle,
            pictures=self.pictures,
            detector=self.detector,
            sensor_step=self.sensor_step,
            wall_scale=self.wall_scale,
            faults=self.faults,
        )

    def plant_spec(self, vehicle: str, seed: int) -> PlantSpec:
        return self.case(vehicle).plant_spec(seed)

    def settings(self) -> dict[str, Any]:
        """Effective settings, including defaults omitted from the YAML."""
        return {
            "name": self.name,
            "what": self.what,
            "scenarios": list(self.scenarios),
            "seeds": self.seeds,
            "pictures": self.pictures,
            "detector": "red" if self.detector is None else self.detector,
            "sensor_step": True if self.sensor_step is None else self.sensor_step,
            "values": {name: float(value) for name, value in self.values.items()},
            "camera_timing": self.camera_timing,
            "expect": self.expect,
            "min_hits": self.min_hits,
            "known": self.known,
            "wall_scale": self.wall_scale,
            "faults": [fault.to_text() for fault in self.faults],
        }


@dataclass(frozen=True, kw_only=True)
class ReadinessPlan:
    """A checked readiness plan and its canonical YAML-equivalent object."""

    schema: str
    name: str
    vehicle: str
    law: str
    label: str
    source: str
    not_covered: tuple[str, ...]
    suites: tuple[ReadinessSuite, ...]
    _raw: Mapping[str, Any]

    def to_obj(self) -> dict[str, Any]:
        return copy.deepcopy(dict(self._raw))


def _required_string(doc: Mapping[str, Any], key: str, where: str) -> str:
    value = doc[key]
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{where}: {key} must be a non-empty string")
    return value


def _single_component(value: str, where: str) -> str:
    if (
        value in {".", "..", *_OUTPUT_NAMES}
        or "/" in value
        or "\\" in value
    ):
        raise ValueError(f"{where} must be a single path component, got {value!r}")
    return value


def _suite_camera_timing(raw: Mapping[str, Any], where: str) -> str | None:
    if "camera_timing" not in raw or raw["camera_timing"] is None:
        return None
    timing = raw["camera_timing"]
    if not isinstance(timing, str) or timing not in BENCH_TIMING_20261221:
        raise ValueError(
            f"{where}: unknown camera timing {timing!r}; known: null, "
            + ", ".join(sorted(BENCH_TIMING_20261221))
        )
    return timing


def _suite_values(
    raw: Mapping[str, Any], camera_timing: str | None, where: str
) -> dict[str, float]:
    if "values" not in raw:
        return {}
    values = raw["values"]
    if not isinstance(values, Mapping):
        raise ValueError(f"{where}: values must be a mapping")
    if not values:
        return {}

    singletons: dict[Any, list[Any]] = {
        name: [value] for name, value in values.items()
    }
    grid = _grid_spec(
        {
            "label": "Provisional",
            "source": "readiness suite values",
            "values": singletons,
        },
        set(),
    )
    _check_grid_camera(grid, camera_timing)
    return {name: sequence[0] for name, sequence in grid.values}


def _suite_faults(raw: Mapping[str, Any], where: str) -> tuple[Fault, ...]:
    if "faults" not in raw:
        return ()
    values = raw["faults"]
    if not isinstance(values, list):
        raise ValueError(f"{where}: faults must be a list of fault texts")
    faults: list[Fault] = []
    for index, text in enumerate(values):
        if not isinstance(text, str):
            raise ValueError(f"{where}: faults[{index}] must be a string")
        try:
            faults.append(parse_fault(text))
        except ValueError as exc:
            raise ValueError(f"{where}: faults[{index}]: {exc}") from exc
    return tuple(faults)


def _suite_from_obj(raw: Any, index: int) -> ReadinessSuite:
    where = f"suite {index + 1}"
    if not isinstance(raw, Mapping):
        raise ValueError(f"{where} must be a mapping")
    unknown = set(raw) - _SUITE_KEYS
    missing = _SUITE_REQUIRED - set(raw)
    if unknown or missing:
        raise ValueError(
            f"{where}: missing keys {sorted(missing)}, unknown keys {sorted(unknown)}"
        )

    name = _single_component(
        _required_string(raw, "name", where),
        f"{where}: name",
    )
    where = f"suite {name!r}"
    what = _required_string(raw, "what", where)

    raw_scenarios = raw["scenarios"]
    if not isinstance(raw_scenarios, list) or not raw_scenarios:
        raise ValueError(f"{where}: scenarios must be a non-empty list")
    scenarios: list[str] = []
    for scenario in raw_scenarios:
        if not isinstance(scenario, str) or scenario not in ALL_SCENARIOS:
            raise ValueError(
                f"{where}: unknown scenario {scenario!r}; known: "
                + ", ".join(ALL_SCENARIOS)
            )
        if scenario in scenarios:
            raise ValueError(f"{where}: duplicate scenario {scenario!r}")
        scenarios.append(scenario)

    seeds = raw["seeds"]
    if isinstance(seeds, bool) or not isinstance(seeds, int) or seeds < 1:
        raise ValueError(f"{where}: seeds must be an int >= 1, got {seeds!r}")

    pictures, detector, sensor_step = _picture_options(raw, where)
    camera_timing = _suite_camera_timing(raw, where)
    values = _suite_values(raw, camera_timing, where)
    wall_scale = _wall_scale(raw, where)
    faults = _suite_faults(raw, where)

    expect = raw["expect"]
    if not isinstance(expect, str) or expect not in _EXPECTATIONS:
        raise ValueError(
            f"{where}: unknown expect {expect!r}; known: "
            + ", ".join(_EXPECTATIONS)
        )

    run_count = len(scenarios) * seeds
    raw_min_hits = raw.get("min_hits")
    if expect == "hit":
        min_hits = run_count if raw_min_hits is None else raw_min_hits
        if (
            isinstance(min_hits, bool)
            or not isinstance(min_hits, int)
            or min_hits < 0
        ):
            raise ValueError(
                f"{where}: min_hits must be an int >= 0, got {min_hits!r}"
            )
    else:
        if raw_min_hits is not None:
            raise ValueError(f"{where}: min_hits is only valid when expect is 'hit'")
        min_hits = None

    raw_known = raw.get("known")
    if raw_known is not None and (
        not isinstance(raw_known, str) or not raw_known.strip()
    ):
        raise ValueError(f"{where}: known must be a non-empty string or null")

    return ReadinessSuite(
        name=name,
        what=what,
        scenarios=tuple(scenarios),
        seeds=seeds,
        pictures=pictures,
        detector=detector,
        sensor_step=sensor_step,
        values=values,
        camera_timing=camera_timing,
        expect=expect,
        min_hits=min_hits,
        known=raw_known,
        wall_scale=wall_scale,
        faults=faults,
    )


def _canonical_plan_obj(doc: Mapping[str, Any]) -> dict[str, Any]:
    return copy.deepcopy(dict(doc))


def plan_from_obj(doc: Any) -> ReadinessPlan:
    """Check a parsed readiness plan."""
    if not isinstance(doc, Mapping):
        raise ValueError("a readiness plan must be a mapping")
    unknown = set(doc) - _PLAN_KEYS
    missing = _PLAN_KEYS - set(doc)
    if unknown or missing:
        raise ValueError(
            "readiness plan: "
            f"missing keys {sorted(missing)}, unknown keys {sorted(unknown)}"
        )
    if doc["schema"] != SCHEMA:
        raise ValueError(f"schema must be {SCHEMA!r}, got {doc['schema']!r}")

    name = _required_string(doc, "name", "readiness plan")
    vehicle = _required_string(doc, "vehicle", "readiness plan")
    law = _required_string(doc, "law", "readiness plan")
    label = _required_string(doc, "label", "readiness plan")
    if label != "Provisional":
        raise ValueError("readiness plan: label must be 'Provisional'")
    source = _required_string(doc, "source", "readiness plan")

    raw_not_covered = doc["not_covered"]
    if not isinstance(raw_not_covered, list):
        raise ValueError("readiness plan: not_covered must be a list of strings")
    not_covered: list[str] = []
    for line in raw_not_covered:
        if not isinstance(line, str) or not line.strip():
            raise ValueError(
                "readiness plan: not_covered entries must be non-empty strings"
            )
        not_covered.append(line)

    raw_suites = doc["suites"]
    if not isinstance(raw_suites, list) or not raw_suites:
        raise ValueError("readiness plan: suites must be a non-empty list")
    suites: list[ReadinessSuite] = []
    seen: set[str] = set()
    for index, raw in enumerate(raw_suites):
        suite = _suite_from_obj(raw, index)
        if suite.name in seen:
            raise ValueError(f"readiness plan: duplicate suite name {suite.name!r}")
        seen.add(suite.name)
        suites.append(suite)

    canonical = _canonical_plan_obj(doc)
    return ReadinessPlan(
        schema=SCHEMA,
        name=name,
        vehicle=vehicle,
        law=law,
        label=label,
        source=source,
        not_covered=tuple(not_covered),
        suites=tuple(suites),
        _raw=canonical,
    )


def load_plan(path: str | Path) -> ReadinessPlan:
    """Load and check a readiness YAML plan."""
    try:
        with open(path, encoding="utf-8") as fh:
            raw = yaml.safe_load(fh)
    except yaml.YAMLError as exc:
        raise ValueError(f"{path}: invalid YAML: {exc}") from exc
    return plan_from_obj(raw)


def select_suites(
    plan: ReadinessPlan, names: Sequence[str] | None
) -> list[ReadinessSuite]:
    """Return selected suites in plan order, refusing unknown names."""
    if names is None:
        return list(plan.suites)
    requested = set(names)
    known = {suite.name for suite in plan.suites}
    unknown = sorted(requested - known)
    if unknown:
        raise ValueError(f"unknown suite(s): {', '.join(unknown)}")
    return [suite for suite in plan.suites if suite.name in requested]


def list_suites(
    plan: ReadinessPlan, names: Sequence[str] | None = None
) -> list[dict[str, Any]]:
    """The stable ``--list`` payload: suite names and their run counts."""
    return [
        {"name": suite.name, "runs": suite.run_count}
        for suite in select_suites(plan, names)
    ]


def _tasks_for_suite(
    plan: ReadinessPlan,
    suite: ReadinessSuite,
    *,
    out_dir: Path,
    jobs: int,
    speedup: float,
    sitl_paths: SitlPaths,
    run_versions: Mapping[str, str],
    instance_base: int,
) -> list[_Task]:
    case = suite.case(plan.vehicle)
    tasks: list[_Task] = []
    for scenario in suite.scenarios:
        probe = sorted(
            plan_seeds(scenario, SeedSet.PROBE, None, suite.seeds)
        )
        for probe_seed in probe:
            spec = RunSpec(
                scenario=scenario,
                seed=probe_seed,
                seed_set=SeedSet.PROBE,
                law=plan.law,
                speedup=speedup,
                jobs=jobs,
                instance=instance_base,
                out_dir=out_dir / suite.name / scenario / str(probe_seed),
                sitl_paths=sitl_paths,
                versions=dict(run_versions),
            )
            tasks.append(
                _Task(
                    index=0,
                    case=case,
                    scenario=scenario,
                    seed=probe_seed,
                    spec=spec,
                    plant=case.plant_spec(probe_seed),
                )
            )
    return tasks


def _model_id(run_dir: Path) -> str | None:
    try:
        doc = json.loads((run_dir / "plant.json").read_text(encoding="utf-8"))
    except (OSError, UnicodeError, ValueError):
        return None
    if not isinstance(doc, Mapping):
        return None
    value = doc.get("model_id")
    return value if isinstance(value, str) and value else None


def _finite_or_none(value: Any) -> int | float | None:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        return None
    return value


def _count_or_none(value: Any) -> int | None:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        return None
    return value


def _detect_values(run_dir: Path) -> dict[str, Any]:
    values: dict[str, Any] = {
        "target_wholly_in_view": None,
        "target_found": None,
        "centre_error_px": {"median": None, "max": None},
    }
    try:
        doc = json.loads((run_dir / "detect.json").read_text(encoding="utf-8"))
    except (OSError, UnicodeError, ValueError):
        return values
    if not isinstance(doc, Mapping):
        return values
    values["target_wholly_in_view"] = _count_or_none(
        doc.get("target_wholly_in_view")
    )
    values["target_found"] = _count_or_none(doc.get("target_found"))
    centre = doc.get("centre_error_px")
    if isinstance(centre, Mapping):
        values["centre_error_px"] = {
            "median": _finite_or_none(centre.get("median")),
            "max": _finite_or_none(centre.get("max")),
        }
    return values


def _portable_text(value: str | None) -> str:
    if value is None:
        return ""
    return _ABSOLUTE_PATH.sub("<path>", value)


def _end_reason(row: RunRow) -> str:
    if row.error is not None:
        error_type = row.error.partition(":")[0].strip() or "RunError"
        return f"error: {error_type}"
    if row.end_reason.startswith("error:"):
        detail = row.end_reason[len("error:") :].strip()
        error_type = detail.partition(":")[0].strip()
        return f"error: {error_type or 'RunError'}"
    return _portable_text(row.end_reason)


def _faults_confirmed(
    run_dir: Path, faults: tuple[Fault, ...]
) -> bool | None:
    """Whether every Provisional fault write recorded by the FC was confirmed."""
    if not faults:
        return None
    try:
        doc = json.loads((run_dir / "faults.json").read_text(encoding="utf-8"))
    except (OSError, UnicodeError, ValueError):
        return False
    if not isinstance(doc, Mapping):
        return False
    writes = doc.get("writes")
    if not isinstance(writes, list) or not writes:
        return False
    expected_writes = sum(
        1 + int(fault.hold_ms is not None) for fault in faults
    )
    if len(writes) != expected_writes:
        return False
    for write in writes:
        if not isinstance(write, Mapping):
            return False
        confirmed_ms = write.get("confirmed_ms")
        if (
            isinstance(confirmed_ms, bool)
            or not isinstance(confirmed_ms, (int, float))
            or not math.isfinite(confirmed_ms)
        ):
            return False
    return True


def _run_output(
    row: RunRow, run_dir: Path, faults: tuple[Fault, ...]
) -> dict[str, Any]:
    detect = _detect_values(run_dir)
    return {
        "scenario": row.scenario,
        "seed": row.seed,
        "end_reason": _end_reason(row),
        "passed": bool(row.passed),
        "replay_ok": bool(row.replay_ok),
        "final_state": row.final_state,
        "miss_m": _finite_or_none(row.miss_m),
        "closest_run_m": _finite_or_none(row.closest_run_m),
        "hit": row.hit,
        "hit_in_pass": row.hit_in_pass,
        "closest_minus_commit_ms": _finite_or_none(
            row.closest_minus_commit_ms
        ),
        "target_wholly_in_view": detect["target_wholly_in_view"],
        "target_found": detect["target_found"],
        "centre_error_px": detect["centre_error_px"],
        "faults_confirmed": _faults_confirmed(run_dir, faults),
    }


def _evaluate_suite(
    suite: ReadinessSuite,
    rows: Sequence[RunRow],
    out_dir: Path,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    normal: list[bool] = []
    errors = 0
    hit_present: list[bool] = []
    run_dirs: list[Path] = []
    for row in rows:
        run_dir = out_dir / suite.name / row.scenario / str(row.seed)
        run_dirs.append(run_dir)
        error_file = (run_dir / "error.txt").is_file()
        has_error = (
            row.error is not None
            or error_file
            or row.end_reason.startswith("error:")
        )
        errors += int(has_error)
        normal.append(
            not has_error
            and row.end_reason == END_LANDED
            and bool(row.replay_ok)
        )
        hit_present.append(
            (run_dir / "hit.json").is_file()
            and row.hit is not None
            and row.hit_in_pass is not None
        )

    raw_stats = _stats(rows, include_pass_metrics=True)
    stats = {
        key: _finite_or_none(value)
        if isinstance(value, float)
        else value
        for key, value in raw_stats.items()
    }
    counts = {
        "runs": len(rows),
        "normal": sum(normal),
        "passed": sum(1 for row in rows if row.passed),
        "hits": stats["hits"],
        "hits_in_pass": stats["hits_in_pass"],
        "hit_unknown": stats["hit_unknown"],
        "errors": errors,
    }

    complete = len(rows) == suite.run_count and bool(rows)
    all_normal = complete and all(normal)
    all_passed = complete and all(row.passed for row in rows)
    run_outputs = [
        _run_output(row, run_dir, suite.faults)
        for row, run_dir in zip(rows, run_dirs, strict=True)
    ]
    all_faults_confirmed = all(
        output["faults_confirmed"] is not False for output in run_outputs
    )
    if suite.expect == "report":
        verdict = "report"
    elif suite.expect == "safe":
        verdict = (
            "pass"
            if all_normal and all_passed and all_faults_confirmed
            else "fail"
        )
    else:
        verdict = (
            "pass"
            if (
                all_normal
                and all_passed
                and all(hit_present)
                and all_faults_confirmed
                and counts["hits_in_pass"] >= (suite.min_hits or 0)
            )
            else "fail"
        )

    breaking: list[dict[str, Any]] = []
    if verdict == "fail":
        for row, output, is_normal, has_hit in zip(
            rows, run_outputs, normal, hit_present, strict=True
        ):
            broke = (
                not is_normal
                or not row.passed
                or output["faults_confirmed"] is False
            )
            if suite.expect == "hit":
                broke = broke or not has_hit or row.hit_in_pass is not True
            if broke:
                breaking.append(output)

    evaluation = {
        "name": suite.name,
        "what": suite.what,
        "settings": suite.settings(),
        "verdict": verdict,
        "counts": counts,
        "summary": stats,
        "runs": run_outputs,
    }
    for name in (
        "miss_p95_m",
        "miss_max_m",
        "no_miss",
        "no_crossing",
        "closest_max_m",
        "closest_run_max_m",
        "closest_before_commit",
    ):
        evaluation[name] = stats[name]
    return evaluation, breaking


def _md_cell(value: Any) -> str:
    if value is None:
        return ""
    return str(value).replace("|", "\\|").replace("\n", "<br>")


def _write_markdown(
    path: Path,
    report: Mapping[str, Any],
    evaluations: Sequence[Mapping[str, Any]],
    breaking: Mapping[str, Sequence[Mapping[str, Any]]],
    plan: ReadinessPlan,
) -> None:
    if report["overall"] == "partial":
        overall = "Overall: partial (ready_in_sim false)"
    elif report["ready_in_sim"]:
        overall = "Overall: ready_in_sim true"
    else:
        overall = "Overall: ready_in_sim false"

    lines = [
        "# Readiness run",
        "",
        overall,
        "",
        "| Suite | What | Runs | Normal | Passed | Hits in pass | Verdict | Known |",
        "| --- | --- | ---: | ---: | ---: | ---: | --- | --- |",
    ]
    for suite in evaluations:
        counts = suite["counts"]
        settings = suite["settings"]
        lines.append(
            "| "
            + " | ".join(
                (
                    _md_cell(suite["name"]),
                    _md_cell(suite["what"]),
                    str(counts["runs"]),
                    str(counts["normal"]),
                    str(counts["passed"]),
                    str(counts["hits_in_pass"]),
                    _md_cell(suite["verdict"]),
                    _md_cell(settings["known"]),
                )
            )
            + " |"
        )

    failed = [suite for suite in evaluations if suite["verdict"] == "fail"]
    if failed:
        lines.extend(["", "## Failed suites"])
        for suite in failed:
            name = suite["name"]
            lines.extend(["", f"### {name}"])
            rows = breaking.get(name, ())
            if not suite["runs"]:
                lines.append("No runs were flown.")
            elif not rows:
                lines.append(
                    "No individual run broke the suite; its aggregate threshold "
                    "was not met."
                )
            else:
                lines.extend(
                    [
                        "| Scenario | Seed | End reason | Passed | Replay OK | Hit | Hit in pass |",
                        "| --- | ---: | --- | --- | --- | --- | --- |",
                    ]
                )
                for row in rows:
                    lines.append(
                        "| "
                        + " | ".join(
                            (
                                _md_cell(row["scenario"]),
                                str(row["seed"]),
                                _md_cell(row["end_reason"]),
                                "true" if row["passed"] else "false",
                                "true" if row["replay_ok"] else "false",
                                _md_cell(row["hit"]),
                                _md_cell(row["hit_in_pass"]),
                            )
                        )
                        + " |"
                    )

    lines.extend(["", "## Not Covered"])
    if plan.not_covered:
        lines.extend(f"- {line}" for line in plan.not_covered)
    else:
        lines.append("- None listed.")
    lines.extend(["", _FINAL_LINE, ""])
    path.write_text("\n".join(lines), encoding="utf-8")


def run_readiness(
    plan: ReadinessPlan,
    *,
    seed: int,
    out: str | Path,
    jobs: int,
    speedup: float,
    sitl_paths: SitlPaths,
    instance_base: int,
    suites: Sequence[str] | None = None,
    runner: Callable[[RunSpec, PlantSpec], Any] | None = None,
    in_process: bool = False,
) -> dict[str, Any]:
    """Fly selected suites, judge them and write ``readiness.json`` and ``.md``.

    ``in_process`` runs tasks sequentially in the calling process; production
    and CLI calls retain the spawned worker pool.
    """
    seed = _uint32(seed)
    if isinstance(jobs, bool) or not isinstance(jobs, int) or jobs < 1:
        raise ValueError(f"jobs must be an int >= 1, got {jobs!r}")
    speedup = _finite_number(speedup, "speedup")
    if speedup <= 0.0:
        raise ValueError(f"speedup must be > 0, got {speedup!r}")
    instance_base = _nonnegative_int(instance_base, "instance_base")

    selected = select_suites(plan, suites)
    partial = suites is not None
    out_dir = Path(out)
    out_dir.mkdir(parents=True, exist_ok=True)
    suite_dirs: list[tuple[ReadinessSuite, Path]] = []
    for suite in selected:
        suite_dir = out_dir / suite.name
        if suite_dir.exists():
            if not suite_dir.is_dir():
                raise ValueError(
                    f"refusing output path for suite {suite.name!r}: "
                    f"{suite_dir} is not a directory"
                )
            marker = suite_dir / _SUITE_MARKER
            if not marker.is_file() and any(suite_dir.iterdir()):
                raise ValueError(
                    f"refusing to replace output path for suite {suite.name!r}: "
                    f"{suite_dir} has no {_SUITE_MARKER} marker"
                )
        suite_dirs.append((suite, suite_dir))

    for _suite, suite_dir in suite_dirs:
        if suite_dir.exists() and (suite_dir / _SUITE_MARKER).is_file():
            shutil.rmtree(suite_dir)
        suite_dir.mkdir(parents=True, exist_ok=True)
        (suite_dir / _SUITE_MARKER).touch(exist_ok=True)

    run_versions = versions()
    revision = git_revision(Path(__file__).resolve().parent)
    tasks: list[_Task] = []
    for suite in selected:
        suite_tasks = _tasks_for_suite(
            plan,
            suite,
            out_dir=out_dir,
            jobs=jobs,
            speedup=speedup,
            sitl_paths=sitl_paths,
            run_versions=run_versions,
            instance_base=instance_base,
        )
        for task in suite_tasks:
            tasks.append(
                _Task(
                    index=len(tasks),
                    case=task.case,
                    scenario=task.scenario,
                    seed=task.seed,
                    spec=task.spec,
                    plant=task.plant,
                )
            )

    rows = _run_tasks(
        tasks,
        jobs=jobs,
        instance_base=instance_base,
        runner=runner,
        in_process=in_process,
    )
    order = {
        (task.case.name, task.scenario, task.seed): task.index for task in tasks
    }
    grouped: dict[str, dict[tuple[str, int], RunRow]] = {
        suite.name: {} for suite in selected
    }
    for row in rows:
        grouped.setdefault(row.case, {})[(row.scenario, row.seed)] = row

    evaluations: list[dict[str, Any]] = []
    breaking: dict[str, list[dict[str, Any]]] = {}
    model_ids: set[str] = set()
    for suite in selected:
        suite_rows = list(grouped.get(suite.name, {}).values())
        suite_rows.sort(
            key=lambda row: (
                order.get((row.case, row.scenario, row.seed), len(order)),
                row.scenario,
                row.seed,
            )
        )
        for row in suite_rows:
            model = _model_id(out_dir / suite.name / row.scenario / str(row.seed))
            if model is not None:
                model_ids.add(model)
        evaluation, broken = _evaluate_suite(suite, suite_rows, out_dir)
        evaluations.append(evaluation)
        breaking[suite.name] = broken

    failed = any(
        evaluation["verdict"] == "fail"
        and evaluation["settings"]["expect"] in ("hit", "safe")
        for evaluation in evaluations
    )
    full_plan = not partial and len(selected) == len(plan.suites)
    ready = full_plan and not failed
    overall = "partial" if partial else ("ready" if ready else "not_ready")
    ordered_models = sorted(model_ids)
    report: dict[str, Any] = {
        "plan": plan.to_obj(),
        "plan_id": plan_id(plan, seed, run_versions, revision),
        "git_revision": revision,
        "versions": run_versions,
        "seed": seed,
        "model_id": ordered_models[0] if len(ordered_models) == 1 else None,
        "overall": overall,
        "ready_in_sim": ready,
        "suites": evaluations,
    }
    (out_dir / "readiness.json").write_bytes(canonical_json(report) + b"\n")
    _write_markdown(
        out_dir / "readiness.md",
        report,
        evaluations,
        breaking,
        plan,
    )
    return report


__all__ = [
    "SCHEMA",
    "ReadinessPlan",
    "ReadinessSuite",
    "list_suites",
    "load_plan",
    "plan_from_obj",
    "run_readiness",
    "select_suites",
]
