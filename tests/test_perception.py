"""Tests for the ray-casting perception model."""

from __future__ import annotations

from robotics_lab.perception import OBSERVED_FREE, OBSERVED_OCCUPIED, UNKNOWN, observe
from robotics_lab.world import GridWorld, Pose


def _world(text: str) -> GridWorld:
    return GridWorld.from_text(text)


def test_perception_sees_nearby_free_cells():
    world = _world("S....\n.....\n.....")
    obs = observe(world, Pose(0, 0), radius=2)
    assert obs.is_observed_free(0, 0)
    assert obs.is_observed_free(1, 0)
    assert obs.is_observed_free(0, 1)


def test_perception_detects_a_wall():
    world = _world("S.#..\n.....")
    obs = observe(world, Pose(0, 0), radius=4)
    assert obs.is_observed_occupied(2, 0)


def test_perception_is_occluded_behind_walls():
    # The cell directly behind the wall (3,0) should stay UNKNOWN because the
    # ray along that row stops at the wall (2,0).
    world = _world("S.#..\n.....")
    obs = observe(world, Pose(0, 0), radius=4)
    assert obs.state(3, 0) == UNKNOWN


def test_perception_respects_radius():
    world = _world("S.........\n..........")
    obs = observe(world, Pose(0, 0), radius=2)
    # A cell well beyond the radius is never touched.
    assert obs.state(9, 0) == UNKNOWN


def test_perception_origin_always_free():
    world = _world("S....\n.....")
    obs = observe(world, radius=3)
    assert obs.state(0, 0) == OBSERVED_FREE


def test_perception_is_deterministic():
    world = _world("S.#..\n..#..\n.....")
    a = observe(world, Pose(0, 0), radius=3)
    b = observe(world, Pose(0, 0), radius=3)
    assert a.cells == b.cells


def test_perception_marks_states_consistently():
    world = _world("S#\n..")
    obs = observe(world, Pose(0, 0), radius=2)
    # Every recorded cell is either free or occupied, never UNKNOWN.
    assert all(v in (OBSERVED_FREE, OBSERVED_OCCUPIED) for v in obs.cells.values())
