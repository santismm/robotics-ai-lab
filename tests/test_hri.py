"""Tests for the rule-based HRI command parser."""

from __future__ import annotations

import pytest

from robotics_lab.hri import Intent, parse


@pytest.mark.parametrize(
    "text",
    ["go to the goal", "navigate to the goal", "please head to the goal now"],
)
def test_parse_goto_goal(text):
    cmd = parse(text)
    assert cmd.intent is Intent.GOTO_GOAL


@pytest.mark.parametrize("text", ["stop", "STOP NOW", "halt", "freeze!"])
def test_parse_stop(text):
    assert parse(text).intent is Intent.STOP


@pytest.mark.parametrize(
    "text,coord",
    [
        ("move to 5,3", (5, 3)),
        ("go to (2, 4)", (2, 4)),
        ("drive to 7 1", (7, 1)),
    ],
)
def test_parse_coordinates(text, coord):
    cmd = parse(text)
    assert cmd.intent is Intent.GOTO_COORD
    assert cmd.coord == coord


def test_parse_named_landmark():
    cmd = parse("go to the charger")
    assert cmd.intent is Intent.GOTO_NAMED
    assert cmd.landmark == "charger"


def test_parse_landmark_synonym():
    # 'dock' is a synonym for the charger landmark.
    assert parse("please dock").intent is Intent.GOTO_NAMED
    assert parse("please dock").landmark == "charger"


def test_parse_unknown():
    assert parse("make me a sandwich").intent is Intent.UNKNOWN
    assert parse("").intent is Intent.UNKNOWN


def test_stop_takes_priority():
    # A safety stop wins even if other keywords are present.
    assert parse("go to the goal but stop").intent is Intent.STOP


def test_raw_text_is_preserved():
    cmd = parse("Move To 5,3")
    assert cmd.raw == "Move To 5,3"
