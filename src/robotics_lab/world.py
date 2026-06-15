"""2D occupancy-grid world for the robotics autonomy stack.

The world is a rectangular grid of cells. Each cell is either ``FREE`` (the
robot may occupy it) or ``OCCUPIED`` (a wall / obstacle). The world also tracks
a robot pose (position + heading) and a start / goal pair.

Maps load from plain text, one row per line, using these characters:

    ``#``  occupied cell (wall)
    ``.``  free cell
    ``S``  free cell, marked as the start (robot spawns here)
    ``G``  free cell, marked as the goal

Everything here is stdlib-only and deterministic.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum

# --- Cell semantics ---------------------------------------------------------

FREE = 0
OCCUPIED = 1

#: Map characters interpreted as occupied cells.
WALL_CHARS = frozenset("#")
#: All recognised map characters (anything else raises on load).
_KNOWN_CHARS = frozenset("#.SG")


class Heading(IntEnum):
    """Cardinal heading of the robot, in 90-degree increments.

    The integer values double as ``(dx, dy)`` lookups via :data:`HEADING_DELTA`.
    """

    EAST = 0
    SOUTH = 1
    WEST = 2
    NORTH = 3


#: ``Heading -> (dx, dy)`` step in grid coordinates. ``y`` grows downward so
#: that text maps render top-to-bottom exactly as written.
HEADING_DELTA: dict[Heading, tuple[int, int]] = {
    Heading.EAST: (1, 0),
    Heading.SOUTH: (0, 1),
    Heading.WEST: (-1, 0),
    Heading.NORTH: (0, -1),
}


@dataclass(frozen=True)
class Pose:
    """Robot pose: an ``(x, y)`` cell and a cardinal :class:`Heading`."""

    x: int
    y: int
    heading: Heading = Heading.EAST

    @property
    def cell(self) -> tuple[int, int]:
        """Return the ``(x, y)`` cell tuple."""
        return (self.x, self.y)


@dataclass
class GridWorld:
    """A 2D occupancy grid with a robot pose, start and goal.

    Coordinates are ``(x, y)`` with the origin at the top-left, ``x`` increasing
    to the right and ``y`` increasing downward.
    """

    grid: list[list[int]]
    start: tuple[int, int]
    goal: tuple[int, int] | None = None
    pose: Pose = field(default=None)  # type: ignore[assignment]

    def __post_init__(self) -> None:
        if not self.grid or not self.grid[0]:
            raise ValueError("grid must be non-empty")
        width = len(self.grid[0])
        if any(len(row) != width for row in self.grid):
            raise ValueError("all grid rows must have the same width")
        if self.pose is None:
            sx, sy = self.start
            self.pose = Pose(sx, sy, Heading.EAST)

    # --- Dimensions ---------------------------------------------------------

    @property
    def width(self) -> int:
        """Number of columns."""
        return len(self.grid[0])

    @property
    def height(self) -> int:
        """Number of rows."""
        return len(self.grid)

    # --- Queries ------------------------------------------------------------

    def in_bounds(self, x: int, y: int) -> bool:
        """Return ``True`` if ``(x, y)`` lies inside the grid."""
        return 0 <= x < self.width and 0 <= y < self.height

    def is_free(self, x: int, y: int) -> bool:
        """Return ``True`` if ``(x, y)`` is in bounds and not a wall."""
        return self.in_bounds(x, y) and self.grid[y][x] == FREE

    def is_occupied(self, x: int, y: int) -> bool:
        """Return ``True`` if ``(x, y)`` is in bounds and a wall."""
        return self.in_bounds(x, y) and self.grid[y][x] == OCCUPIED

    # --- Loading ------------------------------------------------------------

    @classmethod
    def from_text(cls, text: str) -> GridWorld:
        """Build a :class:`GridWorld` from a text map.

        Args:
            text: Newline-separated rows using ``# . S G`` characters. Blank
                lines are ignored; rows are right-padded with free cells so the
                map need not be a perfect rectangle in the source.

        Returns:
            A populated grid world.

        Raises:
            ValueError: On unknown characters, a missing start, or multiple
                starts / goals.
        """
        rows = [line for line in text.splitlines() if line.strip("\r")]
        rows = [r for r in rows if r != ""]
        if not rows:
            raise ValueError("map text is empty")

        width = max(len(r) for r in rows)
        grid: list[list[int]] = []
        start: tuple[int, int] | None = None
        goal: tuple[int, int] | None = None

        for y, row in enumerate(rows):
            grid_row: list[int] = []
            for x in range(width):
                ch = row[x] if x < len(row) else "."
                if ch not in _KNOWN_CHARS:
                    raise ValueError(f"unknown map character {ch!r} at ({x}, {y})")
                grid_row.append(OCCUPIED if ch in WALL_CHARS else FREE)
                if ch == "S":
                    if start is not None:
                        raise ValueError("map has more than one start 'S'")
                    start = (x, y)
                elif ch == "G":
                    if goal is not None:
                        raise ValueError("map has more than one goal 'G'")
                    goal = (x, y)
            grid.append(grid_row)

        if start is None:
            raise ValueError("map has no start 'S'")
        return cls(grid=grid, start=start, goal=goal)

    # --- Rendering ----------------------------------------------------------

    def to_text(self) -> str:
        """Render the bare map back to text (no path overlay)."""
        chars = {FREE: ".", OCCUPIED: "#"}
        lines = ["".join(chars[c] for c in row) for row in self.grid]
        rows = [list(line) for line in lines]
        sx, sy = self.start
        rows[sy][sx] = "S"
        if self.goal is not None:
            gx, gy = self.goal
            rows[gy][gx] = "G"
        return "\n".join("".join(r) for r in rows)
