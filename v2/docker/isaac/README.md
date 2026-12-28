# Isaac Sim on the Brev L40S VM

For the fresh Ubuntu 22.04.5 VM described in SIM-F40, run
`v2/docker/isaac/setup-host.sh` from the checkout. It uses the existing NVIDIA
apt repository, Docker and NVIDIA Container Toolkit. On the original 565.57.01
image it replaces the held driver packages, stops GPU services briefly and
reloads kernel modules. Use an idle VM with the same image for that path.

With a working driver and Docker, `v2/docker/isaac/run.sh` alone checks the
imports. It accepts the arguments after `./python.sh` in the
[GPU day instructions](../../src/skyweave2/drone/fullsim/README.md#gpu-day).
The source mounts read-only. The cache and output directories under
`~/docker/isaac-sim` and `~/sim-out` are writable by UID 1234.
