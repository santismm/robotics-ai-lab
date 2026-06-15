"""robotics_lab -- a small, offline 2D grid-world autonomy stack.

A coherent, stdlib-only pipeline covering the core of mobile autonomy:

    HRI command -> world + perception -> A* planning -> control -> trajectory

Every module is deterministic and runnable without hardware, network, or API
keys. Intended as an educational reference, not a production robotics framework.
"""

from __future__ import annotations

from .control import Execution, Step, follow_path
from .hri import Command, Intent, parse
from .perception import Observation, observe
from .planning import astar, path_length
from .simulate import (
    DEMO_MAP,
    SimResult,
    load_demo_world,
    render_ascii,
    render_svg,
    resolve_goal,
    simulate,
)
from .world import FREE, OCCUPIED, GridWorld, Heading, Pose

__version__ = "0.1.0"

__all__ = [
    # world
    "GridWorld",
    "Pose",
    "Heading",
    "FREE",
    "OCCUPIED",
    # perception
    "Observation",
    "observe",
    # planning
    "astar",
    "path_length",
    # control
    "Execution",
    "Step",
    "follow_path",
    # hri
    "Command",
    "Intent",
    "parse",
    # simulate
    "SimResult",
    "simulate",
    "resolve_goal",
    "render_ascii",
    "render_svg",
    "load_demo_world",
    "DEMO_MAP",
    "__version__",
]
