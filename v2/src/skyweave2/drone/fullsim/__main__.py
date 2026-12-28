"""Command line of the full simulator (README.md, "Commands").

    python -m skyweave2.drone.fullsim check        scripted flight, reference plant
    python -m skyweave2.drone.fullsim check --external
                                                   the same flight against a bridge
                                                   that runs in another process
    python -m skyweave2.drone.fullsim serve --plant isaac
                                                   run the bridge on this thread
    python -m skyweave2.drone.fullsim plant-check --plant isaac
                                                   open-loop A/B against the reference

    python -m skyweave2.drone.fullsim isaac-smoke --scene field/overcast --out DIR
                                                   vehicle, scene, balloon and camera
                                                   in Isaac Sim; pictures and a report

``serve`` and ``plant-check`` with ``--plant isaac``, and ``isaac-smoke``, run
under Isaac Sim's Python. ``check`` runs under this repo's Python 3.10
environment.
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import traceback
from collections.abc import Callable
from typing import Any

from skyweave2.drone.fullsim.bridge import DEFAULT_PHYSICS_HZ, SimBridge, Simulator
from skyweave2.drone.fullsim.forces import Wind
from skyweave2.drone.fullsim.model import VehicleModel, load_model
from skyweave2.drone.fullsim.rigid_body import Plant, ReferencePlant


def _wind(args: argparse.Namespace) -> Wind:
    return Wind(
        mean_ned=tuple(args.wind_ned), gust_sigma=args.gust_sigma, gust_tau_s=args.gust_tau,
        seed=args.seed,
    )  # fmt: skip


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
    from pathlib import Path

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


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="python -m skyweave2.drone.fullsim")
    p.add_argument("command", choices=("check", "serve", "plant-check", "isaac-smoke"))
    p.add_argument("--scene", default="field/overcast", help="isaac-smoke: place/light")
    p.add_argument("--out", default=None, help="isaac-smoke: folder for pictures and report")
    p.add_argument("--assets", default=None, metavar="DIR",
                   help="isaac-smoke: NVIDIA's models (docker/isaac/fetch-assets.sh)")  # fmt: skip
    p.add_argument("--seconds", type=float, default=2.0, help="isaac-smoke: simulated time")
    p.add_argument("--pwm", type=int, default=1000, help="isaac-smoke: all motors")
    p.add_argument("--vehicle", default="cone_x", help="packaged vehicle name or a YAML path")
    p.add_argument("--plant", choices=("reference", "isaac"), default="reference")
    p.add_argument("--instance", type=int, default=0, help="SITL instance (-I)")
    p.add_argument("--physics-hz", type=int, default=DEFAULT_PHYSICS_HZ)
    p.add_argument("--speedup", type=float, default=5.0)
    p.add_argument("--seed", type=int, required=True, help="seed of the gusts")
    p.add_argument("--wind-ned", type=float, nargs=3, default=(0.0, 0.0, 0.0),
                   metavar=("N", "E", "D"), help="air velocity, m/s")  # fmt: skip
    p.add_argument("--gust-sigma", type=float, default=0.0, help="m/s per axis")
    p.add_argument("--gust-tau", type=float, default=2.0, help="gust correlation time, s")
    p.add_argument("--external", action="store_true", help="check: the bridge runs elsewhere")
    p.add_argument("--no-land", action="store_true", help="check: end in the air (XF-8)")
    p.add_argument("--gui", action="store_true", help="isaac: show the window")
    args = p.parse_args(argv)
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

    plant, app = _plant(args, model)

    def job() -> int:
        if args.command == "plant-check":
            from skyweave2.drone.fullsim.plant_check import compare, format_rows

            reference = Simulator(model, ReferencePlant(model), physics_hz=args.physics_hz)
            rows = compare(reference, Simulator(model, plant, physics_hz=args.physics_hz))
            print(format_rows(rows))
            return 0 if all(r.ok for r in rows) else 1
        sim = Simulator(model, plant, wind=_wind(args), physics_hz=args.physics_hz)
        bridge = SimBridge(sim, instance=args.instance)
        print(f"serving {model.name} ({args.plant} plant) on UDP {bridge._sock.port}", flush=True)
        try:
            bridge.serve(threading.Event())
        except KeyboardInterrupt:
            pass
        finally:
            bridge.close()
        print(json.dumps(vars(bridge.counters)))
        return 0

    return _run(app, job)


if __name__ == "__main__":
    sys.exit(main())
