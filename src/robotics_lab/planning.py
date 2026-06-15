"""A* path planning on the occupancy grid.

:func:`astar` finds a shortest path of cells from a start to a goal, treating
occupied cells as blocked. It supports 4-connected (orthogonal) and 8-connected
(orthogonal + diagonal) movement and uses an admissible heuristic for each, so
the path it returns is provably optimal in cost.

stdlib-only: the priority queue is :mod:`heapq`.
"""

from __future__ import annotations

import heapq
import math

from .world import GridWorld

Cell = tuple[int, int]

# Orthogonal moves and the four diagonals.
_ORTHO: tuple[Cell, ...] = ((1, 0), (-1, 0), (0, 1), (0, -1))
_DIAG: tuple[Cell, ...] = ((1, 1), (1, -1), (-1, 1), (-1, -1))

_DIAG_COST = math.sqrt(2.0)


def _heuristic(a: Cell, b: Cell, diagonal: bool) -> float:
    """Admissible heuristic: octile distance (8-conn) or Manhattan (4-conn)."""
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    if diagonal:
        # Octile distance: cost of moving diagonally then straight.
        return (dx + dy) + (_DIAG_COST - 2) * min(dx, dy)
    return dx + dy


def _neighbors(world: GridWorld, cell: Cell, diagonal: bool) -> list[tuple[Cell, float]]:
    """Yield free, in-bounds neighbours of ``cell`` with their step cost.

    For diagonal moves we forbid "corner cutting": a diagonal step is only
    allowed when both orthogonally adjacent cells are also free, which keeps the
    robot from clipping through a wall corner.
    """
    x, y = cell
    out: list[tuple[Cell, float]] = []
    for dx, dy in _ORTHO:
        nx, ny = x + dx, y + dy
        if world.is_free(nx, ny):
            out.append(((nx, ny), 1.0))
    if diagonal:
        for dx, dy in _DIAG:
            nx, ny = x + dx, y + dy
            if not world.is_free(nx, ny):
                continue
            if world.is_free(x + dx, y) and world.is_free(x, y + dy):
                out.append(((nx, ny), _DIAG_COST))
    return out


def astar(
    world: GridWorld,
    start: Cell | None = None,
    goal: Cell | None = None,
    *,
    diagonal: bool = False,
) -> list[Cell] | None:
    """Plan a shortest path from ``start`` to ``goal`` with A*.

    Args:
        world: The grid to plan over. Occupied cells are obstacles.
        start: Start cell. Defaults to ``world.start``.
        goal: Goal cell. Defaults to ``world.goal``.
        diagonal: If ``True`` allow 8-connected movement (no corner cutting),
            otherwise 4-connected.

    Returns:
        A list of cells from ``start`` to ``goal`` inclusive, or ``None`` if no
        path exists. A start equal to the goal returns ``[start]``.

    Raises:
        ValueError: If no goal is available, or start/goal are not free cells.
    """
    if start is None:
        start = world.start
    if goal is None:
        goal = world.goal
    if goal is None:
        raise ValueError("no goal provided and world has no goal")

    if not world.is_free(*start):
        raise ValueError(f"start {start} is not a free cell")
    if not world.is_free(*goal):
        raise ValueError(f"goal {goal} is not a free cell")

    if start == goal:
        return [start]

    # Open set as a heap of (f_score, tie_breaker, cell). The tie breaker keeps
    # ordering deterministic when f-scores collide.
    counter = 0
    open_heap: list[tuple[float, int, Cell]] = [(_heuristic(start, goal, diagonal), counter, start)]
    came_from: dict[Cell, Cell] = {}
    g_score: dict[Cell, float] = {start: 0.0}
    closed: set[Cell] = set()

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current == goal:
            return _reconstruct(came_from, current)
        if current in closed:
            continue
        closed.add(current)

        for nbr, step in _neighbors(world, current, diagonal):
            if nbr in closed:
                continue
            tentative = g_score[current] + step
            if tentative < g_score.get(nbr, math.inf):
                came_from[nbr] = current
                g_score[nbr] = tentative
                f = tentative + _heuristic(nbr, goal, diagonal)
                counter += 1
                heapq.heappush(open_heap, (f, counter, nbr))

    return None


def _reconstruct(came_from: dict[Cell, Cell], current: Cell) -> list[Cell]:
    """Walk the came-from chain back to the start and return it forwards."""
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


def path_length(path: list[Cell], *, diagonal: bool = False) -> float:
    """Return the total geometric cost of a path of cells."""
    total = 0.0
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        if diagonal and x0 != x1 and y0 != y1:
            total += _DIAG_COST
        else:
            total += abs(x1 - x0) + abs(y1 - y0)
    return total
