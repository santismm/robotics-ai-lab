"""Deterministic range-sensor model for the grid world.

The robot does not get the full map for free. Instead :func:`observe` simulates
a simple 360-degree range sensor: from the robot pose it casts rays outward and
records the first wall hit along each ray, up to a maximum radius. The result is
a *local observed occupancy* -- exactly the kind of partial belief a real robot
builds from LiDAR or sonar.

The model is intentionally simple and fully deterministic (no noise), so tests
and demos are reproducible.
"""

from __future__ import annotations

from dataclasses import dataclass

from .world import GridWorld, Pose

# Cell states in an observation.
UNKNOWN = -1
OBSERVED_FREE = 0
OBSERVED_OCCUPIED = 1


@dataclass
class Observation:
    """A local occupancy belief produced by the sensor model.

    Cells not touched by any ray remain :data:`UNKNOWN`. Cells a ray passed
    through are :data:`OBSERVED_FREE`; the cell where a ray stopped (a wall) is
    :data:`OBSERVED_OCCUPIED`.
    """

    width: int
    height: int
    cells: dict[tuple[int, int], int]
    origin: tuple[int, int]
    radius: int

    def state(self, x: int, y: int) -> int:
        """Return the observed state of ``(x, y)`` (defaults to UNKNOWN)."""
        return self.cells.get((x, y), UNKNOWN)

    def is_observed_free(self, x: int, y: int) -> bool:
        """Return ``True`` if the cell was seen and seen to be free."""
        return self.cells.get((x, y), UNKNOWN) == OBSERVED_FREE

    def is_observed_occupied(self, x: int, y: int) -> bool:
        """Return ``True`` if the cell was seen and seen to be a wall."""
        return self.cells.get((x, y), UNKNOWN) == OBSERVED_OCCUPIED


def _ray_cells(x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
    """Integer line (Bresenham) from ``(x0, y0)`` to ``(x1, y1)`` inclusive."""
    cells: list[tuple[int, int]] = []
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy
    return cells


def observe(world: GridWorld, pose: Pose | None = None, radius: int = 4) -> Observation:
    """Cast rays from ``pose`` and return the observed local occupancy.

    Rays are cast to every cell on the square perimeter at Chebyshev distance
    ``radius``. Each ray is traced with Bresenham's line algorithm; cells before
    the first wall are marked free, the wall cell is marked occupied, and the ray
    stops there (walls block line of sight).

    Args:
        world: The ground-truth world.
        pose: Robot pose to sense from. Defaults to ``world.pose``.
        radius: Maximum sensing range (Chebyshev). Must be positive.

    Returns:
        An :class:`Observation` holding the local belief.
    """
    if radius < 1:
        raise ValueError("radius must be >= 1")
    if pose is None:
        pose = world.pose

    ox, oy = pose.x, pose.y
    cells: dict[tuple[int, int], int] = {(ox, oy): OBSERVED_FREE}

    # Targets: every cell on the perimeter of the radius-sized square.
    targets: set[tuple[int, int]] = set()
    for d in range(-radius, radius + 1):
        targets.add((ox + d, oy - radius))
        targets.add((ox + d, oy + radius))
        targets.add((ox - radius, oy + d))
        targets.add((ox + radius, oy + d))

    for tx, ty in targets:
        for cx, cy in _ray_cells(ox, oy, tx, ty):
            if not world.in_bounds(cx, cy):
                break
            if world.is_occupied(cx, cy):
                cells[(cx, cy)] = OBSERVED_OCCUPIED
                break  # wall blocks the rest of this ray
            cells[(cx, cy)] = OBSERVED_FREE

    return Observation(
        width=world.width,
        height=world.height,
        cells=cells,
        origin=(ox, oy),
        radius=radius,
    )
