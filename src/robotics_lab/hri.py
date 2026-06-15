"""Tiny rule-based natural-language command parser (HRI).

This is a deliberately small, deterministic intent parser -- not an LLM. It maps
short English phrases a person might say to a robot into a structured
:class:`Command`. Keeping it rule-based makes the behaviour fully auditable: you
can read exactly which phrases map to which action, which matters for safety.

Supported intents:

    GOTO_GOAL   "go to the goal", "navigate to the goal", "head to the goal"
    GOTO_NAMED  "go to the charger" / "dock" / "home" / "exit" (named landmarks)
    GOTO_COORD  "move to 5,3", "go to (2, 4)", "drive to 7 1"
    STOP        "stop", "halt", "freeze", "stop now"

Anything unrecognised yields an ``UNKNOWN`` command with the original text.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from enum import Enum

Cell = tuple[int, int]


class Intent(Enum):
    """The recognised command intents."""

    GOTO_GOAL = "goto_goal"
    GOTO_NAMED = "goto_named"
    GOTO_COORD = "goto_coord"
    STOP = "stop"
    UNKNOWN = "unknown"


@dataclass
class Command:
    """A parsed command.

    Attributes:
        intent: The recognised :class:`Intent`.
        coord: Target cell for ``GOTO_COORD`` (else ``None``).
        landmark: Landmark key for ``GOTO_NAMED`` (else ``None``).
        raw: The original input text.
    """

    intent: Intent
    coord: Cell | None = None
    landmark: str | None = None
    raw: str = field(default="")


# Verbs that signal a "move towards X" intent.
_MOVE_VERBS = ("go", "move", "drive", "navigate", "head", "proceed", "travel")

# Known landmark phrases mapped to a canonical key. The simulator resolves these
# keys to concrete cells (see ``simulate.LANDMARKS``).
_LANDMARKS: dict[str, str] = {
    "charger": "charger",
    "dock": "charger",
    "charging station": "charger",
    "home": "home",
    "base": "home",
    "start": "home",
    "exit": "exit",
    "door": "exit",
    "goal": "goal",
}

_STOP_WORDS = frozenset({"stop", "halt", "freeze", "abort", "stay", "wait"})

# "5,3"  "(2, 4)"  "7 1" -> two integers.
_COORD_RE = re.compile(r"\(?\s*(-?\d+)\s*[, ]\s*(-?\d+)\s*\)?")


def parse(text: str) -> Command:
    """Parse a natural-language ``text`` into a :class:`Command`.

    The parser is case-insensitive and tolerant of extra words. Resolution order
    is: stop -> explicit goal -> coordinates -> named landmark -> unknown.
    """
    raw = text
    norm = text.strip().lower()
    if not norm:
        return Command(Intent.UNKNOWN, raw=raw)

    words = set(re.findall(r"[a-z]+", norm))

    # 1. Stop has highest priority -- it is a safety action.
    if words & _STOP_WORDS:
        return Command(Intent.STOP, raw=raw)

    has_move = bool(words & set(_MOVE_VERBS)) or "to" in words

    # 2. Explicit "goal".
    if "goal" in norm and has_move:
        return Command(Intent.GOTO_GOAL, raw=raw)

    # 3. Coordinates like "move to 5,3".
    if has_move:
        m = _COORD_RE.search(norm)
        if m:
            return Command(Intent.GOTO_COORD, coord=(int(m.group(1)), int(m.group(2))), raw=raw)

    # 4. Named landmarks (longest phrase first to prefer multi-word matches).
    for phrase in sorted(_LANDMARKS, key=len, reverse=True):
        if phrase in norm:
            key = _LANDMARKS[phrase]
            if key == "goal":
                return Command(Intent.GOTO_GOAL, raw=raw)
            return Command(Intent.GOTO_NAMED, landmark=key, raw=raw)

    return Command(Intent.UNKNOWN, raw=raw)
