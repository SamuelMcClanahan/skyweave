"""The full simulator: our own vehicle physics behind ArduPilot's JSON backend.

See README.md in this folder. In short:

- ``model``: the vehicle file (every number with its label and source).
- ``forces``: motors, battery, thrust, torque, drag, wind.
- ``rigid_body``: the plant interface and the reference plant (no GPU).
- ``json_backend`` and ``bridge``: the lock-step link to ArduPilot SITL.
- ``check``: the scripted flight on SITL 4.7.0.
- ``plant_check``: the open-loop comparison of a plant with the reference.
- ``isaac_plant``: PhysX in Isaac Sim as the plant. Not run yet (needs a GPU).

SITL only ([F1]): nothing here can reach a real flight controller. The
bridge listens on loopback, and parameters go into the SITL launch defaults
file only.
"""
