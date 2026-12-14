"""rgisaac: the ReflexGuard 3D demo package (NVIDIA Isaac Sim 6.2 scene, L1 plant loop, L0 mirror,
offline replay, relay and VM tooling support).

Isaac Sim is a simulator and visualiser for the demo only; it is not part of the safety function.
The robot of an L1 take moves only by rg_gate's RGM1 motor datagrams, evaluated by the unchanged
rg_bridge.MotorStream plant rule.

Importing the package imports nothing else: every submodule is imported explicitly, and none of
them imports Isaac Sim modules or numpy at import time (see sim/isaac/CONTRACT.md).
Inside the package, siblings are imported relatively (`from . import wire`); entry scripts and
tests use `from rgisaac import wire` after putting sim/isaac, sim and bridge on sys.path.
A module whose public API is not implemented yet carries `__stub__ = "<build group>"`; its
builder deletes that line once the module is complete (tests/support.py's `needs` reads it).
"""

__all__ = ["wire", "paths", "cli", "control", "plant", "core", "world2d", "world_isaac",
           "recorder", "replay_data", "statelink", "relay", "scene_own", "scene_isaac", "overlay",
           "overlaps", "detector", "camgeom", "camworker", "camrange"]
