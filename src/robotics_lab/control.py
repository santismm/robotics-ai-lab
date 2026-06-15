"""Discrete path-following controller.

Given a planned path of cells, :func:`follow_path` drives the robot waypoint by
waypoint and returns the *executed* trajectory plus a per-step log. The follower
is a discrete analogue of pure pursuit: each tick it looks at the next waypoint,
turns to face it, and advances one cell. Because planning and the world are on
the same grid the executed trajectory matches the plan exactly when the path is
valid -- but the controller still validates every move so a bad plan fails
loudly rather than walking through a wall.
"""

from __future__ import annotations

from dataclasses import dataclass

from .world import HEADING_DELTA, GridWorld, Heading, Pose

Cell = tuple[int, int]


@dataclass
class Step:
    """One executed control step."""

    pose: Pose
    waypoint: Cell


@dataclass
class Execution:
    """Result of following a path.

    Attributes:
        trajectory: Cells actually visited, start first.
        steps: Per-step log (pose after the step + the waypoint targeted).
        success: Whether the robot reached the final waypoint.
        final_pose: The robot's pose at the end.
    """

    trajectory: list[Cell]
    steps: list[Step]
    success: bool
    final_pose: Pose


def _heading_towards(frm: Cell, to: Cell) -> Heading:
    """Pick the cardinal heading that best points from ``frm`` to ``to``."""
    dx = to[0] - frm[0]
    dy = to[1] - frm[1]
    # Resolve dominant axis; ties prefer horizontal for stable behaviour.
    if abs(dx) >= abs(dy):
        return Heading.EAST if dx > 0 else Heading.WEST if dx < 0 else Heading.EAST
    return Heading.SOUTH if dy > 0 else Heading.NORTH


def follow_path(world: GridWorld, path: list[Cell]) -> Execution:
    """Execute a planned ``path`` step by step.

    Args:
        world: The world to move through (used to validate each cell is free).
        path: A list of cells from the planner. ``path[0]`` is the start.

    Returns:
        An :class:`Execution` capturing the trajectory, log and outcome.

    The controller advances along consecutive cells. Each candidate cell must be
    in bounds, free, and adjacent (4- or 8-connected) to the current cell; if any
    check fails the execution stops early with ``success=False``.
    """
    if not path:
        raise ValueError("path is empty")

    start = path[0]
    pose = Pose(start[0], start[1], world.pose.heading)
    trajectory: list[Cell] = [start]
    steps: list[Step] = []

    for nxt in path[1:]:
        if not world.is_free(*nxt):
            break
        if not _adjacent(pose.cell, nxt):
            break
        heading = _heading_towards(pose.cell, nxt)
        pose = Pose(nxt[0], nxt[1], heading)
        trajectory.append(nxt)
        steps.append(Step(pose=pose, waypoint=nxt))

    success = trajectory[-1] == path[-1]
    return Execution(trajectory=trajectory, steps=steps, success=success, final_pose=pose)


def _adjacent(a: Cell, b: Cell) -> bool:
    """Return ``True`` if ``b`` is within one step (8-connected) of ``a``."""
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    return (dx, dy) != (0, 0) and dx <= 1 and dy <= 1


# Re-export so callers can build poses without importing world directly.
__all__ = ["Execution", "Step", "follow_path", "Heading", "HEADING_DELTA"]
