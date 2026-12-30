"""Command line of the full simulator (README.md, "Commands").

    python -m skyweave2.drone.fullsim check        scripted flight, reference plant
    python -m skyweave2.drone.fullsim check --external
                                                   the same flight against a bridge
                                                   that runs in another process
    python -m skyweave2.drone.fullsim serve --plant isaac
                                                   run the bridge on this thread
    python -m skyweave2.drone.fullsim plant-check --plant isaac
                                                   open-loop A/B against the reference

    python -m skyweave2.drone.fullsim loop --scenario S2 --seed 1 --out DIR
                                                   the closed-loop scenarios on the
                                                   reference plant
    python -m skyweave2.drone.fullsim loop --external --seed 1 --out DIR
                                                   the closed loop against ``serve``

    python -m skyweave2.drone.fullsim sweep --plan FILE --seed 1 --out DIR
                                                   assumption sweep with probe seeds

    python -m skyweave2.drone.fullsim readiness --plan FILE --seed 1 --out DIR
                                                   named readiness suites with probe seeds

    python -m skyweave2.drone.fullsim isaac-smoke --scene field/overcast --out DIR
                                                   vehicle, scene, balloon and camera
                                                   in Isaac Sim; pictures and a report

    python -m skyweave2.drone.fullsim percepd-check --seed 1 --out DIR
                                                   simulator pictures through percepd

    python -m skyweave2.drone.fullsim rehearse --scenario S2 --seed 1 --out DIR
                                                   the real companiond process flies
                                                   the simulator in real time ([X17])

``serve`` and ``plant-check`` with ``--plant isaac``, and ``isaac-smoke``, run
under Isaac Sim's Python. ``check`` runs under this repo's Python 3.10
environment.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import traceback
from collections.abc import Callable
from dataclasses import asdict
from functools import partial
from pathlib import Path
from typing import Any

from skyweave2.drone.fullsim.bridge import DEFAULT_PHYSICS_HZ, SimBridge, Simulator
from skyweave2.drone.fullsim.forces import Wind
from skyweave2.drone.fullsim.model import VehicleModel, known_sim_params, load_model
from skyweave2.drone.fullsim.picture_service import PictureError, PictureServer, picture_port
from skyweave2.drone.fullsim.rigid_body import Plant, ReferencePlant
from skyweave2.drone.fullsim.variation import Variation, apply_variation


def _wind(args: argparse.Namespace) -> Wind:
    return Wind(
        mean_ned=tuple(args.wind_ned), gust_sigma=args.gust_sigma, gust_tau_s=args.gust_tau,
        seed=args.seed,
    )  # fmt: skip


def _variation(args: argparse.Namespace) -> Variation:
    return Variation(
        mass=args.mass,
        inertia=args.inertia,
        thrust=args.thrust,
        torque=args.torque,
        motor_lag=args.motor_lag,
        body_drag=args.body_drag,
        rotor_drag=args.rotor_drag,
        com_offset_m=tuple(args.com_offset),
    )


def _sitl_param(text: str) -> tuple[str, float]:
    name, separator, raw_value = text.partition("=")
    if not separator or not name or not raw_value or name != name.strip():
        raise argparse.ArgumentTypeError("expected NAME=VALUE")
    if name == "SIM_RATE_HZ":
        raise argparse.ArgumentTypeError(
            "SIM_RATE_HZ belongs to the bridge (physics_hz)"
        )
    if name not in known_sim_params():
        raise argparse.ArgumentTypeError(
            f"{name!r} is not a SIM_* parameter of ArduCopter 4.7.0"
        )
    try:
        value = float(raw_value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            f"{name!r} must have a finite number value, got {raw_value!r}"
        ) from exc
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError(
            f"{name!r} must have a finite number value, got {raw_value!r}"
        )
    return name, value


def _serve_model(args: argparse.Namespace) -> VehicleModel:
    return apply_variation(load_model(args.vehicle), _variation(args))


def _plant(args: argparse.Namespace, model: VehicleModel) -> tuple[Plant, Any]:
    if args.plant == "reference":
        return ReferencePlant(model), None
    from skyweave2.drone.fullsim.isaac_plant import IsaacPlant, start_app

    app = start_app(headless=not args.gui)
    return IsaacPlant(app, model, physics_hz=args.physics_hz), app


def _run(app: Any, job: Callable[[], int]) -> int:
    """Run ``job`` and close Isaac Sim with its status (finding SIM-F38).

    With Isaac Sim's default fast shutdown, ``SimulationApp.close()`` ends the process
    there and then, with status 0 unless ``exit_code`` says otherwise. So everything is
    printed before the close, a traceback too, and the status goes in as ``exit_code``.
    ``app`` is None on the reference plant."""
    if app is None:
        return job()
    status = 1
    try:
        status = job()
    except Exception:  # noqa: BLE001 - the close below would swallow it
        traceback.print_exc()
    sys.stdout.flush()
    sys.stderr.flush()
    app.close(exit_code=status)
    return status


def _smoke(args: argparse.Namespace, model: VehicleModel) -> int:
    from skyweave2.drone.fullsim.balloon import BalloonModel
    from skyweave2.drone.fullsim.isaac_plant import start_app
    from skyweave2.drone.fullsim.isaac_world import build_world, smoke
    from skyweave2.drone.fullsim.scenes import SceneSpec
    from skyweave2.drone.fullsim.sensor import SensorModel

    if args.out is None:
        raise SystemExit("isaac-smoke needs --out DIR")
    place, _, light = args.scene.partition("/")
    spec = SceneSpec(place=place, light=light, seed=args.seed)
    assets = None if args.assets is None else Path(args.assets)
    app = start_app(headless=not args.gui)

    def job() -> int:
        world = build_world(
            app, model, spec, physics_hz=args.physics_hz, balloon=BalloonModel(),
            wind=_wind(args), sensor=SensorModel(), seed=args.seed, assets=assets,
        )  # fmt: skip
        report = smoke(
            world, spec, Path(args.out), seconds=args.seconds, pwm=args.pwm, assets=assets
        )
        short = {k: v for k, v in report.items() if k != "frames"}
        print(json.dumps(short, indent=1, sort_keys=True))
        for problem in report["problems"]:
            print(f"FAIL: {problem}", file=sys.stderr)
        return 0 if report["passed"] else 1

    return _run(app, job)


def _percepd_check(args: argparse.Namespace, model: VehicleModel) -> int:
    from skyweave2.drone import packets
    from skyweave2.drone.fullsim.balloon import BalloonModel
    from skyweave2.drone.fullsim.percepd_feed import (
        RedBalloonBackend,
        capture_frames,
        judge,
        paint_balloon,
        run_frames,
        summarize,
    )
    from skyweave2.drone.fullsim.scenes import SceneSpec
    from skyweave2.drone.fullsim.world import ReferenceBalloonBody, World, sim_camera
    from skyweave2.drone.percepd.detect import Backend, BackendError, DetectConfig

    if args.out is None:
        raise SystemExit("percepd-check needs --out DIR")
    if not math.isfinite(args.seconds) or args.seconds < 0:
        raise SystemExit("percepd-check needs finite --seconds >= 0")
    place, _, light = args.scene.partition("/")
    backend: Backend = RedBalloonBackend()
    try:
        spec = SceneSpec(place=place, light=light, seed=args.seed)
        if args.backend == "onnx":
            if args.model is None:
                raise BackendError("--backend onnx needs --model PATH")
            from skyweave2.drone.percepd.layouts import LAYOUTS
            from skyweave2.drone.percepd.onnx_backend import OnnxBackend

            backend = OnnxBackend(args.model, LAYOUTS["yolox"], DetectConfig(), threads=1)
    except (ValueError, BackendError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    app = None
    if args.plant == "isaac":
        from skyweave2.drone.fullsim.isaac_plant import start_app

        app = start_app(headless=not args.gui)

    def job() -> int:
        balloon = BalloonModel()
        if app is None:
            camera = sim_camera()
            sim = Simulator(
                model, ReferencePlant(model), physics_hz=args.physics_hz, wind=_wind(args)
            )
            world = World(
                sim, balloon=ReferenceBalloonBody(balloon, pos_ned=(1.0, 0.0, -6.0)),
                camera=camera, render_truth=partial(paint_balloon, camera), seed=args.seed,
            )  # fmt: skip
        else:
            from skyweave2.drone.fullsim.isaac_world import build_world

            world = build_world(
                app, model, spec, physics_hz=args.physics_hz, balloon=balloon,
                wind=_wind(args), seed=args.seed,
                assets=None if args.assets is None else Path(args.assets),
            )  # fmt: skip
        steps = round(args.seconds * world.sim.physics_hz)
        expected = steps // world.frame_every
        rows, detections = run_frames(capture_frames(world, steps), backend)
        problems = judge(rows)
        if len(rows) != expected:
            problems.append(f"{len(rows)} frames, {expected} expected")
        summary = {
            "plant": args.plant,
            "scene": args.scene,
            "backend": args.backend,
            "seed": args.seed,
            "seconds": args.seconds,
            "frames_expected": expected,
            "packets": len(detections),
            "limits_status": "Provisional",
            "passed": not problems,
            **summarize(rows),
        }
        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
        report = {"summary": summary, "problems": problems, "rows": [asdict(row) for row in rows]}
        (out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        with (out / "detections.jsonl").open("wb") as stream:
            for packet in detections:
                stream.write(packets.encode(packet) + b"\n")
        print(json.dumps(summary, indent=1, sort_keys=True))
        for problem in problems:
            print(f"FAIL: {problem}", file=sys.stderr)
        return 1 if problems else 0

    return _run(app, job)


def _loop(args: argparse.Namespace) -> int:
    if args.out is None:
        raise SystemExit("loop needs --out DIR")

    from skyweave2.drone.fullsim.faults import parse_fault
    from skyweave2.drone.fullsim.loop import PlantSpec, run_fullsim
    from skyweave2.drone.harness.batch import plan_runs, plan_seeds, versions
    from skyweave2.drone.harness.scorecard import END_LANDED
    from skyweave2.drone.harness.seeds import SeedSet
    from skyweave2.drone.percepd.detect import BackendError
    from skyweave2.drone.sitl import ensure_sitl

    try:
        plant_spec = PlantSpec(
            vehicle=args.vehicle,
            variation=_variation(args),
            physics_hz=args.physics_hz,
            camera_fps=args.camera_fps,
            camera_latency_ms=args.camera_latency_ms,
            external=args.external,
            camera_latency_jitter_ms=args.camera_latency_jitter_ms,
            camera_latency_jitter_max_ms=args.camera_latency_jitter_max_ms,
            pictures=args.pictures,
            detector=args.detector,
            detector_model=args.model,
            sensor_step=args.sensor_step,
            sitl_params=dict(args.sitl_param),
            faults=tuple(parse_fault(text) for text in args.fault),
            wall_scale=args.wall_scale,
        )
        seeds = {
            args.scenario: plan_seeds(
                args.scenario, SeedSet.PROBE, [args.seed], 0
            )
        }
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    spec = plan_runs(
        out=Path(args.out),
        scenarios=[args.scenario],
        seeds=seeds,
        seed_set=SeedSet.PROBE,
        laws=[args.law],
        repeats=1,
        speedup=args.speedup,
        sitl_paths=ensure_sitl(),
        run_versions=versions(),
        instance_base=args.instance,
    )[0].spec
    try:
        result = run_fullsim(spec, plant_spec)
    except (BackendError, PictureError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    plant = json.loads(
        (result.spec.out_dir / "plant.json").read_text(encoding="utf-8")
    )
    card = result.scorecard
    report = {
        "scenario": result.spec.scenario,
        "seed": result.spec.seed,
        "end_reason": result.end_reason,
        "replay_ok": result.replay_ok,
        "passed": bool(card["passed"]),
        "final_state": card["final_state"],
        "checks": card["checks"],
        "plant": plant,
    }
    print(json.dumps(report, indent=1, sort_keys=True))
    if args.strict and not report["passed"]:
        return 1
    return 0 if result.end_reason == END_LANDED and result.replay_ok else 1


def _rehearse(args: argparse.Namespace) -> int:
    """[X17]: 0 when the rehearsal passed, 1 when it ran and did not, 2 when refused."""
    import signal

    from skyweave2.drone.fullsim.rehearsal import (
        DEFAULT_CAMERA_FPS,
        DEFAULT_TIMEOUT_S,
        RehearsalRefused,
        RehearsalSpec,
        run_rehearsal,
    )

    if args.out is None:
        print("error: rehearse needs --out DIR", file=sys.stderr)
        return 2
    if args.model is not None:
        print("error: rehearse has the red-blob detector only; no --model", file=sys.stderr)
        return 2

    def interrupt(*_: object) -> None:  # so SIGTERM stops the children as Ctrl-C does
        raise KeyboardInterrupt

    previous = signal.signal(signal.SIGTERM, interrupt)
    try:
        report = run_rehearsal(
            RehearsalSpec(
                scenario=args.scenario,
                seed=args.seed,
                out_dir=Path(args.out),
                vehicle=args.vehicle,
                camera_fps=DEFAULT_CAMERA_FPS if args.camera_fps is None else args.camera_fps,
                detector=args.detector,
                sensor_step=args.sensor_step,
                instance=args.instance,
                timeout_s=DEFAULT_TIMEOUT_S if args.timeout_s is None else args.timeout_s,
                physics_hz=args.physics_hz,
            )
        )
    except (RehearsalRefused, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:  # every child is stopped by now; no report is written
        print("rehearse: interrupted", file=sys.stderr)
        return 130
    finally:
        signal.signal(signal.SIGTERM, previous)
    short = {k: v for k, v in report.items() if k not in ("mission", "operator")}
    short["mission_states"] = [row["state"] for row in report["mission"]["states"]]
    print(json.dumps(short, indent=1, sort_keys=True))
    for problem in report["problems"]:
        print(f"FAIL: {problem}", file=sys.stderr)
    return 0 if report["passed"] else 1


def _sweep(args: argparse.Namespace) -> int:
    from skyweave2.drone.fullsim.sweep import all_runs_normal, cases, load_plan, run_sweep

    if args.plan is None:
        raise SystemExit("sweep needs --plan FILE")
    try:
        plan = load_plan(args.plan)
    except (OSError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    if args.list:
        print(
            json.dumps(
                [case.to_obj() for case in cases(plan, args.seed)],
                indent=1,
                sort_keys=True,
            )
        )
        return 0
    if args.out is None:
        raise SystemExit("sweep needs --out DIR")
    if args.jobs < 1 or args.speedup <= 0:
        print("error: --jobs must be >= 1 and --speedup must be > 0", file=sys.stderr)
        return 2

    from skyweave2.drone.sitl import ensure_sitl

    summary = run_sweep(
        plan,
        seed=args.seed,
        out=Path(args.out),
        jobs=args.jobs,
        speedup=args.speedup,
        sitl_paths=ensure_sitl(),
        instance_base=args.instance,
    )
    print(json.dumps(summary, indent=1, sort_keys=True))
    return 0 if all_runs_normal(Path(args.out) / "results.csv") else 1


def _readiness(args: argparse.Namespace) -> int:
    from skyweave2.drone.fullsim.readiness import (
        list_suites,
        load_plan,
        run_readiness,
    )

    if args.plan is None:
        print("error: readiness needs --plan FILE", file=sys.stderr)
        return 2
    try:
        plan = load_plan(args.plan)
    except (OSError, UnicodeError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    suite_names = (
        None
        if not args.suite
        else [name for group in args.suite for name in group]
    )
    if (
        args.seed < 0
        or args.seed >= 2**32
        or args.jobs < 1
        or not math.isfinite(args.speedup)
        or args.speedup <= 0
    ):
        print(
            "error: --seed must be a 32-bit unsigned int, --jobs must be >= 1 "
            "and --speedup must be > 0",
            file=sys.stderr,
        )
        return 2
    try:
        planned = list_suites(plan, suite_names)
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    if args.list:
        print(json.dumps(planned, indent=1, sort_keys=True))
        return 0
    if args.out is None:
        print("error: readiness needs --out DIR unless --list is used", file=sys.stderr)
        return 2

    from skyweave2.drone.sitl import ensure_sitl

    try:
        sitl_paths = ensure_sitl()
        report = run_readiness(
            plan,
            seed=args.seed,
            out=Path(args.out),
            jobs=args.jobs,
            speedup=args.speedup,
            sitl_paths=sitl_paths,
            instance_base=args.instance,
            suites=suite_names,
        )
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(report, indent=1, sort_keys=True, allow_nan=False))
    return 1 if args.strict and not report["ready_in_sim"] else 0


def _parse_args(argv: list[str] | None) -> argparse.Namespace:
    from skyweave2.drone.guidance import LAWS
    from skyweave2.drone.harness.seeds import ALL_SCENARIOS

    p = argparse.ArgumentParser(prog="python -m skyweave2.drone.fullsim")
    p.add_argument(
        "command",
        choices=(
            "check",
            "serve",
            "plant-check",
            "isaac-smoke",
            "percepd-check",
            "loop",
            "sweep",
            "readiness",
            "rehearse",
        ),
    )
    p.add_argument("--scene", default="field/overcast", help="serve or camera checks: place/light")
    p.add_argument(
        "--out", default=None, help="camera checks, loop, sweep or readiness: output directory"
    )
    p.add_argument("--backend", choices=("red", "onnx"), default="red", help="percepd-check")
    p.add_argument("--model", type=Path, help="percepd-check or loop: YOLOX ONNX model path")
    p.add_argument(
        "--pictures", nargs="?", const=True, choices=("painted", "rendered"),
        help="serve: enable picture service; loop: choose painted or rendered",
    )
    p.add_argument(
        "--detector", choices=("red", "onnx"), default="red", help="loop or rehearse: detector"
    )
    p.add_argument(
        "--no-sensor-step", dest="sensor_step", action="store_false",
        help="loop or rehearse: skip the sensor step on pictures",
    )
    p.add_argument(
        "--plan", default=None, metavar="FILE", help="sweep or readiness: plan YAML"
    )
    p.add_argument(
        "--list", action="store_true", help="sweep or readiness: print without flying"
    )
    p.add_argument(
        "--jobs", type=int, default=4, help="sweep or readiness: parallel SITL workers"
    )
    p.add_argument(
        "--suite",
        action="append",
        nargs="+",
        metavar="NAME",
        help="readiness: fly only the named suite (repeatable)",
    )
    p.add_argument(
        "--strict",
        action="store_true",
        help=(
            "loop: also require a passing scorecard for exit 0 (not a contact check); "
            "readiness: exit 1 when ready_in_sim is false"
        ),
    )
    p.add_argument("--assets", default=None, metavar="DIR",
                   help="isaac: NVIDIA's models (docker/isaac/fetch-assets.sh)")  # fmt: skip
    p.add_argument("--seconds", type=float, default=2.0, help="camera checks: simulated time")
    p.add_argument("--pwm", type=int, default=1000, help="isaac-smoke: all motors")
    p.add_argument("--vehicle", default="cone_x", help="packaged vehicle name or a YAML path")
    p.add_argument(
        "--scenario", choices=ALL_SCENARIOS, default="S2", help="loop: scenario"
    )
    p.add_argument(
        "--law", choices=sorted(LAWS), default="pure_pursuit", help="loop: guidance law"
    )
    p.add_argument(
        "--plant", choices=("reference", "isaac"), default="reference",
        help="serve or plant-check: physics plant",
    )
    p.add_argument("--instance", type=int, default=None, help="SITL instance base")
    p.add_argument("--physics-hz", type=int, default=DEFAULT_PHYSICS_HZ)
    p.add_argument(
        "--camera-fps",
        type=float,
        default=None,
        help="loop or rehearse: camera frame rate in frames per second (> 0)",
    )
    p.add_argument(
        "--camera-latency-ms",
        type=float,
        default=None,
        help="loop: camera latency in milliseconds (>= 0)",
    )
    p.add_argument(
        "--camera-latency-jitter-ms",
        type=float,
        default=None,
        help="loop: mean camera latency jitter in milliseconds (>= 0)",
    )
    p.add_argument(
        "--camera-latency-jitter-max-ms",
        type=float,
        default=None,
        help="loop: maximum camera latency jitter in milliseconds (>= 0)",
    )
    p.add_argument("--speedup", type=float, default=None)
    p.add_argument(
        "--wall-scale",
        type=float,
        default=None,
        help="loop: wall-clock timeout multiplier (finite and >= 1)",
    )
    p.add_argument("--seed", type=int, required=True, help="seed of the gusts or loop run")
    p.add_argument("--wind-ned", type=float, nargs=3, default=(0.0, 0.0, 0.0),
                   metavar=("N", "E", "D"), help="air velocity, m/s")  # fmt: skip
    p.add_argument("--gust-sigma", type=float, default=0.0, help="m/s per axis")
    p.add_argument("--gust-tau", type=float, default=2.0, help="gust correlation time, s")
    p.add_argument("--mass", type=float, default=1.0, help="loop or serve: mass scale (> 0)")
    p.add_argument("--inertia", type=float, default=1.0, help="loop or serve: inertia scale (> 0)")
    p.add_argument("--thrust", type=float, default=1.0, help="loop or serve: thrust scale (> 0)")
    p.add_argument("--torque", type=float, default=1.0, help="loop or serve: torque scale (> 0)")
    p.add_argument(
        "--motor-lag",
        type=float,
        default=1.0,
        help="loop or serve: motor time-constant scale (> 0)",
    )
    p.add_argument(
        "--body-drag", type=float, default=1.0, help="loop or serve: body drag scale (> 0)"
    )
    p.add_argument(
        "--rotor-drag", type=float, default=1.0, help="loop or serve: rotor drag scale (> 0)"
    )
    p.add_argument(
        "--com-offset",
        type=float,
        nargs=3,
        default=(0.0, 0.0, 0.0),
        metavar=("X", "Y", "Z"),
        help="loop or serve: body-frame CoM offset, m",
    )
    p.add_argument(
        "--sitl-param",
        action="append",
        default=[],
        type=_sitl_param,
        metavar="NAME=VALUE",
        help="loop: extra ArduPilot SIM_* sensor error parameter (repeatable)",
    )
    p.add_argument(
        "--fault",
        action="append",
        default=[],
        metavar="TEXT",
        help="loop: timed SIM_* write, trigger[+delay_ms]:NAME=VALUE[:hold_ms] (repeatable)",
    )
    p.add_argument(
        "--external", action="store_true",
        help="check or loop: use a running bridge on the same instance",
    )
    p.add_argument("--no-land", action="store_true", help="check: end in the air (XF-8)")
    p.add_argument(
        "--timeout-s", type=float, default=None, help="rehearse: wall-clock limit of the run, s"
    )
    p.add_argument("--gui", action="store_true", help="isaac: show the window")
    args = p.parse_args(argv)
    if args.pictures is not None:
        if args.command == "serve" and args.pictures is not True:
            p.error("serve --pictures takes no value")
        if args.command == "loop" and args.pictures is True:
            p.error("loop --pictures needs painted or rendered")
        if args.command not in ("serve", "loop"):
            p.error("--pictures is available with serve and loop")
    if args.speedup is None:
        args.speedup = 4.0 if args.command in ("sweep", "readiness") else 5.0
    if args.instance is None:
        if args.command == "rehearse":
            args.instance = 30
        else:
            args.instance = 20 if args.command in ("sweep", "readiness") else 0
    return args


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    if args.command == "loop":
        return _loop(args)
    if args.command == "sweep":
        return _sweep(args)
    if args.command == "readiness":
        return _readiness(args)
    if args.command == "rehearse":
        return _rehearse(args)
    scene_spec = None
    if args.command == "serve":
        try:
            model = _serve_model(args)
            if args.pictures and args.plant == "isaac":
                from skyweave2.drone.fullsim.scenes import SceneSpec

                place, _, light = args.scene.partition("/")
                scene_spec = SceneSpec(place=place, light=light, seed=args.seed)
        except ValueError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
    else:
        model = load_model(args.vehicle)

    if args.command == "check":
        from skyweave2.drone.fullsim import check
        from skyweave2.drone.sitl import ensure_sitl

        if args.external:
            report = check.run_external(
                ensure_sitl(), model, instance=args.instance, speedup=args.speedup,
                physics_hz=args.physics_hz, land=not args.no_land,
            )  # fmt: skip
        else:
            report = check.run_reference(
                ensure_sitl(), model, instance=args.instance, speedup=args.speedup,
                wind=_wind(args), physics_hz=args.physics_hz, land=not args.no_land,
            )  # fmt: skip
        report["problems"] = check.problems(report)
        print(json.dumps(report, indent=1, sort_keys=True))
        for problem in report["problems"]:
            print(f"FAIL: {problem}", file=sys.stderr)
        return 1 if report["problems"] else 0

    if args.command == "isaac-smoke":
        return _smoke(args, model)
    if args.command == "percepd-check":
        return _percepd_check(args, model)

    plant, app = _plant(args, model)

    def job() -> int:
        if args.command == "plant-check":
            from skyweave2.drone.fullsim.plant_check import compare, format_rows

            reference = Simulator(model, ReferencePlant(model), physics_hz=args.physics_hz)
            rows = compare(reference, Simulator(model, plant, physics_hz=args.physics_hz))
            print(format_rows(rows))
            return 0 if all(r.ok for r in rows) else 1
        maker = None
        if args.pictures:
            if scene_spec is not None:
                from skyweave2.drone.fullsim.isaac_world import IsaacPictureMaker

                maker = IsaacPictureMaker(
                    scene_spec, plant.origin_enu,
                    assets=None if args.assets is None else Path(args.assets),
                )  # fmt: skip
                kind, scene = "isaac", args.scene
            else:
                from skyweave2.drone.fullsim.picture_painter import PaintedPictureMaker

                maker = PaintedPictureMaker()
                kind, scene = "painted", "painted-horizon"
        sim = Simulator(model, plant, wind=_wind(args), physics_hz=args.physics_hz)
        bridge = SimBridge(sim, instance=args.instance)
        try:
            endpoint = f"UDP {bridge._sock.port}"
            if maker is not None:
                bridge.picture_service = PictureServer(
                    maker, kind=kind, scene=scene, instance=args.instance
                )
                endpoint += f" and picture TCP {picture_port(args.instance)}"
            print(f"serving {model.name} ({args.plant} plant) on {endpoint}", flush=True)
            bridge.serve(threading.Event())
        except KeyboardInterrupt:
            pass
        finally:
            bridge.close()
        counters = asdict(bridge.counters)
        if bridge.picture_service is not None:
            counters["pictures"] = asdict(bridge.picture_service.counters)
        print(json.dumps(counters))
        return 0

    return _run(app, job)


if __name__ == "__main__":
    sys.exit(main())
