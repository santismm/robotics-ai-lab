"""End-to-end tests for the simulate() loop, control, and rendering."""

from __future__ import annotations

from robotics_lab import (
    follow_path,
    load_demo_world,
    render_ascii,
    render_svg,
    simulate,
)
from robotics_lab.planning import astar
from robotics_lab.world import GridWorld


def test_simulate_demo_success():
    world = load_demo_world()
    result = simulate(world, "go to the goal")
    assert result.success is True
    assert result.path is not None
    assert result.path[-1] == world.goal
    assert result.steps > 0


def test_simulate_stop_holds_position():
    world = load_demo_world()
    result = simulate(world, "stop")
    assert result.success is True
    assert result.path is None
    assert result.steps == 0


def test_simulate_unknown_command_fails_gracefully():
    world = load_demo_world()
    result = simulate(world, "make coffee")
    assert result.success is False
    assert result.path is None


def test_simulate_coordinate_command():
    world = GridWorld.from_text("S....\n.....\n.....")
    result = simulate(world, "move to 4,2")
    assert result.success is True
    assert result.goal == (4, 2)


def test_simulate_blocked_goal_reports_failure():
    world = GridWorld.from_text("S....\n.....\n.....")
    # (2,1) is free; box-in a coordinate goal that has no path.
    world2 = GridWorld.from_text("S....\n.###.\n.#G#.\n.###.")
    result = simulate(world2, "go to the goal")
    assert result.success is False
    assert "No path" in result.message
    # Sanity: the open world still works.
    assert simulate(world, "move to 0,2").success


def test_follow_path_matches_plan():
    world = load_demo_world()
    path = astar(world)
    assert path is not None
    execution = follow_path(world, path)
    assert execution.success is True
    assert execution.trajectory == path


def test_render_ascii_contains_path_and_summary():
    world = load_demo_world()
    result = simulate(world, "go to the goal")
    text = render_ascii(world, result)
    assert "o" in text  # path glyph
    assert "SUCCESS" in text
    assert "legend" in text


def test_render_svg_is_wellformed():
    world = load_demo_world()
    result = simulate(world, "go to the goal")
    svg = render_svg(world, result)
    assert svg.startswith("<svg")
    assert svg.rstrip().endswith("</svg>")
    # No stray unicode arrows / bullets that break cairosvg.
    assert all(ord(ch) < 128 for ch in svg)
