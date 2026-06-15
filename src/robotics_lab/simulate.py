"""End-to-end autonomy loop and renderers.

:func:`simulate` runs the full stack for one command:

    parse command (HRI) -> resolve goal -> perceive -> plan (A*) -> control

and returns a :class:`SimResult` describing what happened. Two renderers turn a
result into something a human can read: :func:`render_ascii` for the terminal
and :func:`render_svg` for the docs.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from html import escape

from . import hri
from .control import Execution, follow_path
from .perception import Observation, observe
from .planning import astar, path_length
from .world import GridWorld

Cell = tuple[int, int]

#: Built-in landmark names resolved relative to a world. ``goal``/``home`` are
#: resolved dynamically in :func:`resolve_goal`.
LANDMARKS: dict[str, Cell] = {}


@dataclass
class SimResult:
    """Outcome of a single :func:`simulate` run.

    Attributes:
        command: The parsed :class:`hri.Command`.
        goal: The resolved goal cell (or ``None`` if none was set).
        path: The planned path of cells (or ``None`` if no plan).
        execution: The controller result (or ``None`` if nothing executed).
        observation: The perception snapshot from the start pose.
        success: Whether the robot reached the goal.
        message: Human-readable summary line.
    """

    command: hri.Command
    goal: Cell | None
    path: list[Cell] | None
    execution: Execution | None
    observation: Observation | None
    success: bool
    message: str
    diagonal: bool = field(default=False)

    @property
    def steps(self) -> int:
        """Number of executed control steps."""
        return len(self.execution.steps) if self.execution else 0

    @property
    def cost(self) -> float:
        """Geometric length of the planned path (0 if no path)."""
        return path_length(self.path, diagonal=self.diagonal) if self.path else 0.0


def resolve_goal(world: GridWorld, command: hri.Command) -> Cell | None:
    """Resolve a parsed command to a concrete goal cell on ``world``.

    ``go to the goal`` resolves to ``world.goal``; ``home`` resolves to
    ``world.start``; coordinates pass through; other landmarks fall back to
    ``world.goal`` so the demo stays self-contained.
    """
    if command.intent is hri.Intent.STOP:
        return None
    if command.intent is hri.Intent.GOTO_GOAL:
        return world.goal
    if command.intent is hri.Intent.GOTO_COORD:
        return command.coord
    if command.intent is hri.Intent.GOTO_NAMED:
        if command.landmark == "home":
            return world.start
        # 'charger', 'exit', etc. map to the world goal in this self-contained lab.
        return world.goal
    return None


def simulate(
    world: GridWorld,
    command_text: str,
    *,
    diagonal: bool = False,
    sensor_radius: int = 4,
) -> SimResult:
    """Run the full perceive-plan-control loop for one command.

    Args:
        world: The world to operate in.
        command_text: Natural-language instruction (see :mod:`.hri`).
        diagonal: Use 8-connected planning if ``True``.
        sensor_radius: Perception range for the start-pose snapshot.

    Returns:
        A :class:`SimResult` with the command, plan, execution and outcome.
    """
    command = hri.parse(command_text)
    observation = observe(world, world.pose, radius=sensor_radius)

    if command.intent is hri.Intent.STOP:
        return SimResult(
            command=command,
            goal=None,
            path=None,
            execution=None,
            observation=observation,
            success=True,
            message="Command 'stop' acknowledged; robot holding position.",
            diagonal=diagonal,
        )

    if command.intent is hri.Intent.UNKNOWN:
        return SimResult(
            command=command,
            goal=None,
            path=None,
            execution=None,
            observation=observation,
            success=False,
            message=f"Could not understand command: {command.raw!r}.",
            diagonal=diagonal,
        )

    goal = resolve_goal(world, command)
    if goal is None:
        return SimResult(
            command=command,
            goal=None,
            path=None,
            execution=None,
            observation=observation,
            success=False,
            message="No goal is set for this command.",
            diagonal=diagonal,
        )

    if not world.is_free(*goal):
        return SimResult(
            command=command,
            goal=goal,
            path=None,
            execution=None,
            observation=observation,
            success=False,
            message=f"Goal {goal} is blocked or out of bounds.",
            diagonal=diagonal,
        )

    path = astar(world, world.pose.cell, goal, diagonal=diagonal)
    if path is None:
        return SimResult(
            command=command,
            goal=goal,
            path=None,
            execution=None,
            observation=observation,
            success=False,
            message=f"No path found from {world.pose.cell} to {goal}.",
            diagonal=diagonal,
        )

    execution = follow_path(world, path)
    success = execution.success and execution.trajectory[-1] == goal
    msg = (
        f"Reached {goal} in {len(execution.steps)} steps "
        f"(path cost {path_length(path, diagonal=diagonal):.2f})."
        if success
        else f"Execution stopped at {execution.trajectory[-1]} before reaching {goal}."
    )
    return SimResult(
        command=command,
        goal=goal,
        path=path,
        execution=execution,
        observation=observation,
        success=success,
        message=msg,
        diagonal=diagonal,
    )


# --- Rendering --------------------------------------------------------------

# Glyphs used in both ASCII and SVG renderers.
GLYPH_WALL = "#"
GLYPH_FREE = "."
GLYPH_PATH = "o"
GLYPH_START = "S"
GLYPH_GOAL = "G"
GLYPH_ROBOT = "@"


def _overlay_grid(world: GridWorld, result: SimResult) -> list[list[str]]:
    """Build a 2D char grid with the path overlaid."""
    rows: list[list[str]] = [
        [GLYPH_WALL if world.is_occupied(x, y) else GLYPH_FREE for x in range(world.width)]
        for y in range(world.height)
    ]
    if result.path:
        for x, y in result.path:
            rows[y][x] = GLYPH_PATH
    sx, sy = world.start
    rows[sy][sx] = GLYPH_START
    if result.goal is not None:
        gx, gy = result.goal
        rows[gy][gx] = GLYPH_GOAL
    elif world.goal is not None:
        gx, gy = world.goal
        rows[gy][gx] = GLYPH_GOAL
    return rows


def render_ascii(world: GridWorld, result: SimResult) -> str:
    """Render the map with the path overlaid, plus a summary, as text.

    Legend: ``#`` wall, ``.`` free, ``o`` path, ``S`` start, ``G`` goal.
    """
    rows = _overlay_grid(world, result)
    grid_text = "\n".join("".join(r) for r in rows)
    status = "SUCCESS" if result.success else "FAILED"
    lines = [
        grid_text,
        "",
        f"command : {result.command.raw!r} -> {result.command.intent.value}",
        f"goal    : {result.goal}",
        f"steps   : {result.steps}",
        f"cost    : {result.cost:.2f}",
        f"status  : {status}",
        f"note    : {result.message}",
        "legend  : # wall  . free  o path  S start  G goal",
    ]
    return "\n".join(lines)


def render_svg(world: GridWorld, result: SimResult, *, cell: int = 28, pad: int = 16) -> str:
    """Render the grid + path as a self-contained SVG string.

    Uses the deep-tech palette. Walls are faint, the path is cyan ``o`` markers,
    start/goal are emerald/blue. No external assets, no unicode glyphs.
    """
    w = world.width * cell + 2 * pad
    h = world.height * cell + 2 * pad
    bg, surface, line = "#070a13", "#0b0f19", "#1b2336"
    faint, cyan, emerald, blue, ink = "#5d6b85", "#22d3ee", "#10b981", "#3b82f6", "#f8fafc"

    parts: list[str] = [
        f'<svg viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg" '
        f'font-family="JetBrains Mono, monospace">',
        f'<rect x="0" y="0" width="{w}" height="{h}" fill="{bg}"/>',
        f'<rect x="{pad}" y="{pad}" width="{world.width * cell}" '
        f'height="{world.height * cell}" fill="{surface}"/>',
    ]
    # Grid lines.
    for gx in range(world.width + 1):
        x = pad + gx * cell
        parts.append(f'<line x1="{x}" y1="{pad}" x2="{x}" y2="{pad + world.height * cell}" stroke="{line}" stroke-width="1"/>')
    for gy in range(world.height + 1):
        y = pad + gy * cell
        parts.append(f'<line x1="{pad}" y1="{y}" x2="{pad + world.width * cell}" y2="{y}" stroke="{line}" stroke-width="1"/>')

    # Walls.
    for y in range(world.height):
        for x in range(world.width):
            if world.is_occupied(x, y):
                px, py = pad + x * cell, pad + y * cell
                parts.append(f'<rect x="{px}" y="{py}" width="{cell}" height="{cell}" fill="{faint}" opacity="0.55"/>')

    # Path markers (cyan 'o').
    if result.path:
        for x, y in result.path:
            cx = pad + x * cell + cell // 2
            cy = pad + y * cell + cell // 2
            parts.append(f'<circle cx="{cx}" cy="{cy}" r="{cell // 6}" fill="none" stroke="{cyan}" stroke-width="2"/>')

    def _label(c: Cell, color: str, text: str) -> str:
        cx = pad + c[0] * cell + cell // 2
        cy = pad + c[1] * cell + cell // 2
        return (
            f'<circle cx="{cx}" cy="{cy}" r="{cell // 3}" fill="{color}" opacity="0.25"/>'
            f'<text x="{cx}" y="{cy + 4}" fill="{color}" font-size="{cell // 2}" '
            f'text-anchor="middle" font-weight="700">{escape(text)}</text>'
        )

    parts.append(_label(world.start, emerald, "S"))
    goal = result.goal if result.goal is not None else world.goal
    if goal is not None:
        parts.append(_label(goal, blue, "G"))

    status = "SUCCESS" if result.success else "FAILED"
    parts.append(
        f'<text x="{pad}" y="{h - 4}" fill="{ink}" font-size="12">'
        f"{escape(status)} | steps {result.steps} | cost {result.cost:.2f}</text>"
    )
    parts.append("</svg>")
    return "".join(parts)


# Built-in demo map used by the example and tests.
DEMO_MAP = """\
S....#....
.###.#.##.
.#...#.#..
.#.###.#.#
.#.....#..
.#.#####.#
.#.#...#..
.#.#.#.##.
...#.#....
####.#..#G
"""


def load_demo_world() -> GridWorld:
    """Return the built-in 10x10 demo world."""
    return GridWorld.from_text(DEMO_MAP)
