# Drone SITL tier in Docker (Apple-silicon Mac)

The pinned ArduCopter 4.7.0 SITL (`skyweave2.drone.sitl`) is an x86-64 Linux
binary. This folder runs the SITL tests and the closed-loop harness in a
`linux/amd64` container (`python:3.10-slim` + uv), under Rosetta in colima.
SITL only: nothing here talks to hardware or writes ArduPilot parameters.

## One-time setup

```bash
brew install colima
colima start --vm-type vz --vz-rosetta --cpus 6 --memory 8
docker run --rm --platform linux/amd64 alpine uname -m   # must print x86_64
v2/docker/sitl/run.sh build                              # image skyweave-sitl:py310
```

colima mounts `$HOME` read-write over virtiofs by default, which covers the
repo. Run `colima start` (no flags) after a reboot; it reuses the settings.

**Speed under Rosetta.** At the default `--speedup` 4, Rosetta stalls give
`ATTITUDE` gaps over `attitude_bound_ms` (100 ms; worst seen 800 ms). They
restarted some S1 holds; the 2026-11-20 gate still passed 70/70. Pass
`--speedup 2` to `harness`/`gate` (or `SKYWEAVE_HARNESS_SPEEDUP=2` for
pytest) to remove the gaps at twice the wall time.

## Commands (from the repo root)

```bash
v2/docker/sitl/run.sh fast                                   # drone fast tier
v2/docker/sitl/run.sh pytest tests/drone -m sitl -k "not test_s_gate"   # F series on SITL
v2/docker/sitl/run.sh harness --seed-set probe --probe-count 1 --scenarios S1 S2 \
    --out "$PWD/_local/sim-runs/$(date +%F)/probe"
v2/docker/sitl/run.sh gate "$PWD/_local/sim-runs/$(date +%F)/gate" --jobs 4   # full gate, 70 runs
v2/docker/sitl/run.sh harness --seed-set probe --probe-count 3 \
    --scenarios P1 P2 P3 P4 P5 P6 P7 --speedup 2 \
    --out "$PWD/_local/sim-runs/$(date +%F)/probes"          # probe scenarios ([S9]), never gate
v2/docker/sitl/run.sh pytest tests/drone -m sitl             # F series + the gate again via pytest
v2/docker/sitl/run.sh shell                                  # bash inside the container
```

`-m slow` and `-m sitl` select the same 13 tests (counted by collection on
2026-11-28); the six
`test_s_gate_scenario_green_every_repeat[S*]` tests are the whole gate
(`SKYWEAVE_HARNESS_JOBS` and `SKYWEAVE_HARNESS_SPEEDUP` are passed through).
The three in `test_s_probes.py` fly the cone frame, the wind and the
placeholder-lens probe (V-D11). The other four are the F series: three in
`test_f_sitl.py` and the companion-loss test in `test_f_companion_loss.py`
(B-D5).

Probe scenarios P1-P7 (contract §8.1) run under `--seed-set probe` only; the
gate set refuses them. Their airframe and wind reach SITL through the launch
defaults file, as everything else does.

## How it is wired

- The repo is mounted at its own host path, and the container works in
  `<repo>/v2`. In a git worktree, the main checkout's `.git` is also mounted
  read-only at its own path, so `git rev-parse HEAD` works in the container. Give `--out` an absolute path under `<repo>/_local/` (git-excluded);
  a relative `harness --out` lands inside the tracked `v2/` tree. `gate` turns a
  relative OUT into an absolute one and refuses a path outside the repo.
- The environment is the named volume `skyweave-sitl-venv` at `/opt/venv`
  (`UV_PROJECT_ENVIRONMENT`). The host's arm64 `v2/.venv` is never touched.
- Each command first runs `uv sync --frozen --extra dev --no-install-project`
  (dependencies only, from `uv.lock`) and `ensure_sitl()`. The project is
  imported through `PYTHONPATH=<repo>/v2/src` and never installed, so the tracked
  `v2/src/skyweave2.egg-info` is not rewritten; `UV_NO_SYNC=1` keeps `uv run`
  from installing it.
- The SITL binary and `copter.parm` (SHA-256 pinned) and the uv cache live in the
  named volume `skyweave-sitl-cache` (`SKYWEAVE_SITL_DIR=/cache/sitl-copter-4.7.0`),
  so they download once.
- No bytecode or `.pytest_cache` is written into the tree.
- Scorecards record `versions.git` as `<rev>+dirty` when the tree has
  uncommitted changes.

Reset: `docker volume rm skyweave-sitl-venv skyweave-sitl-cache`.

## The OpenBLAS kernel pin (E1-D17)

The test environment sets `OPENBLAS_CORETYPE=NEHALEM` (decision E1-D17 as
amended, findings E1-F34 and E1-F35 in `DRONE_CONTRACTS_D0.md` §11.3).

Why: numpy's `@` runs in OpenBLAS. OpenBLAS picks a kernel from the CPU when
the library loads. On a CPU with AVX-512 it picks `SkylakeX`. That kernel
fuses multiply and add in two 3x3 products of the synthetic camera, and box
values move by at most 2.3e-13 px. The [S11] fingerprint test
(`test_s11_s12_gate_worlds_and_e1_camera_output_are_unchanged` in
`tests/drone/test_s_probes.py`) hashes those values, so it fails there. With
the `Nehalem` kernel the hash is the recorded one.

Which kernel gives the recorded hash, on the machine of E1-F34 (Xeon with
AVX-512, numpy 2.2.6 with its own OpenBLAS 0.3.29, which holds these five
x86-64 kernels):

| `OPENBLAS_CORETYPE` | Fingerprint test | Needs |
| --- | --- | --- |
| `PRESCOTT` | passes | no AVX |
| `NEHALEM` (the pin) | passes | no AVX |
| `SANDYBRIDGE` | passes | AVX |
| `HASWELL` | passes | AVX2 and FMA |
| `SKYLAKEX` (picked on this CPU when nothing is set) | fails | AVX-512 |

Why `NEHALEM` and not `HASWELL`: OpenBLAS does not check that the CPU can run
a kernel it is told to use. A forced `Haswell` kernel can stop with an
illegal instruction where AVX2 or FMA is missing. That was not tested. The
case that matters is this image under Rosetta on the Mac. The `Nehalem`
kernel needs no AVX: it is the kernel OpenBLAS itself falls back to when AVX
is missing. Samuel said yes to the pin with `HASWELL` in the question; the
value `NEHALEM` was chosen afterwards and is open to his objection (E1-D17).
To change the value, change it in three places: the `Dockerfile`,
`v2/tests/conftest.py` and the block below.

Which command gets the pin from where:

| Command | Source of the pin |
| --- | --- |
| Any `run.sh` command (`fast`, `pytest`, `harness`, `gate`, `shell`) | The image (`ENV` in the `Dockerfile`). Build the image again once to get it: `run.sh build` |
| `pytest` without Docker, on x86-64 | `v2/tests/conftest.py` sets it when the environment does not. A value in the environment wins |
| `python -m skyweave2.drone.harness` without Docker | Only the environment lines below. The harness is not pytest and reads no conftest |
| Anything on arm64 (the Mac without Docker, the Cubie) | Nothing. `NEHALEM` is an x86 kernel name |

A harness or gate run without the pin gives the same worlds. E1-F34: the gate
worlds do not depend on the kernel; only the sim camera's boxes move, by at
most 2.3e-13 px against 1 px of noise. The pin is not in the `skyweave2`
package and not on the vehicle.

The conftest line works only because pytest imports `v2/tests/conftest.py`
before anything loads numpy. OpenBLAS reads the variable once, at load. The
same line in `tests/drone/conftest.py` is too late (E1-F35).

To see the kernel in use: `OPENBLAS_VERBOSE=2 python -c "import numpy"`
prints `Core: Nehalem`.

Not covered (E1-F35): arm64, CPUs without FMA, and the glibc math variant
([R3] across CPUs, E2a4-F10). On a CPU without FMA glibc picks another `exp`,
and the fingerprint test gets a third hash (E1-F34); the pin does not touch
glibc. The image with the pin was built and run on an x86-64 Linux machine: the
drone fast tier passes in it. Not verified: the image under Rosetta on the
Mac. Run `run.sh build` and `run.sh fast` there once.

## Without Docker on Linux x86-64

The pinned SITL runs on Linux x86-64 as it is. These lines give the
environment of the image. Run them in `<repo>/v2`. The two paths are
examples; any directory outside the repo will do.

```bash
export UV_PROJECT_ENVIRONMENT=/tmp/skyweave-venv UV_NO_SYNC=1 UV_PYTHON=3.10
export PYTHONPATH="$PWD/src" SKYWEAVE_SITL_DIR=/tmp/sitl-copter-4.7.0
export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 PYTEST_ADDOPTS="-p no:cacheprovider"
export OPENBLAS_CORETYPE=NEHALEM   # E1-D17, E1-F34: pin the BLAS kernel in the test environment
```

Then, once, the two steps that `run.sh` does before every command:

```bash
uv sync --frozen --extra dev --no-install-project
uv run python -c "from skyweave2.drone.sitl import ensure_sitl; ensure_sitl()"
```

After that the commands are the ones `run.sh` runs, for example:

```bash
uv run pytest tests/drone -m "not slow and not sitl" -q
uv run python -m skyweave2.drone.harness --seed-set probe --probe-count 1 --scenarios S1 \
    --speedup 2 --out "$PWD/../_local/sim-runs/$(date +%F)/probe"
```
