"""Tests for the A* planner."""

from __future__ import annotations

import math

import pytest

from robotics_lab.planning import astar, path_length
from robotics_lab.world import GridWorld


def _world(text: str) -> GridWorld:
    return GridWorld.from_text(text)


def test_astar_finds_shortest_path_in_open_room():
    world = _world("S....\n.....\n....G")
    path = astar(world)
    assert path is not None
    assert path[0] == world.start
    assert path[-1] == world.goal
    # Manhattan-optimal: start (0,0) to goal (4,2) is 6 steps -> 7 cells.
    assert path_length(path) == 6
    assert len(path) == 7


def test_astar_avoids_walls():
    world = _world("S.#..\n...#.\n.#..G")
    path = astar(world)
    assert path is not None
    # The path must detour around walls and never step on one.
    assert all(world.is_free(x, y) for x, y in path)
    assert (2, 0) not in path  # the wall on the top row


def test_astar_returns_none_when_no_path():
    # Goal fully boxed in by walls.
    world = _world(
        "S....\n"
        ".###.\n"
        ".#G#.\n"
        ".###.\n"
        "....."
    )
    assert astar(world) is None


def test_astar_start_equals_goal():
    world = _world("S...\n....")
    path = astar(world, (0, 0), (0, 0))
    assert path == [(0, 0)]


def test_astar_diagonal_is_shorter_than_orthogonal():
    world = _world("S....\n.....\n....G")
    ortho = astar(world, diagonal=False)
    diag = astar(world, diagonal=True)
    assert ortho is not None and diag is not None
    assert path_length(diag, diagonal=True) < path_length(ortho, diagonal=False)


def test_astar_diagonal_no_corner_cutting():
    # A wall corner: the diagonal from (0,0) to (1,1) must NOT cut through.
    world = _world("S#..\n#..G")
    # (1,0) and (0,1) are walls, so the diagonal step is illegal and no path exists.
    assert astar(world, diagonal=True) is None


def test_astar_raises_when_goal_blocked():
    world = _world("S.#.\n....")
    with pytest.raises(ValueError):
        astar(world, (0, 0), (2, 0))


def test_path_length_diagonal_cost():
    path = [(0, 0), (1, 1), (2, 2)]
    assert path_length(path, diagonal=True) == pytest.approx(2 * math.sqrt(2))
