#!/usr/bin/env python3
"""Run the full autonomy loop on the built-in demo map and print the result.

Usage:

    python examples/run_navigation.py

Loads the built-in 10x10 maze, issues the natural-language command
"go to the goal", plans a path with A*, executes it with the controller, and
prints the ASCII map with the path overlaid plus a summary. Optionally writes a
rendered SVG to ``docs/navigation.svg``.
"""

from __future__ import annotations

import os
import sys

# Make the package importable when run straight from a checkout (no install).
_SRC = os.path.join(os.path.dirname(__file__), "..", "src")
if os.path.isdir(_SRC):
    sys.path.insert(0, os.path.abspath(_SRC))

from robotics_lab import load_demo_world, render_ascii, render_svg, simulate  # noqa: E402


def main() -> int:
    world = load_demo_world()
    command = "go to the goal"

    print(f"Command: {command!r}\n")
    result = simulate(world, command)
    print(render_ascii(world, result))

    # Optionally drop an SVG next to the docs for reuse in the README.
    docs_dir = os.path.join(os.path.dirname(__file__), "..", "docs")
    if os.path.isdir(docs_dir):
        svg_path = os.path.join(docs_dir, "navigation.svg")
        with open(svg_path, "w", encoding="utf-8") as fh:
            fh.write(render_svg(world, result))
        print(f"\nWrote SVG render to {os.path.relpath(svg_path)}")

    return 0 if result.success else 1


if __name__ == "__main__":
    raise SystemExit(main())
