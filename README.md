# Robotics AI Lab

[![CI](https://github.com/santismm/robotics-ai-lab/actions/workflows/ci.yml/badge.svg)](https://github.com/santismm/robotics-ai-lab/actions/workflows/ci.yml)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/downloads/)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-green.svg)](LICENSE)

> A small, self-contained 2D grid-world autonomy stack — perception, planning, simulation, control, and human-robot interaction — in pure offline Python.

![Architecture](docs/architecture.png)

## What this is

A coherent, runnable mini autonomy stack that mirrors how a real mobile robot
thinks, end to end:

```
HRI command -> world + perception -> A* planning -> control -> trajectory
```

Each piece is a small, well-documented module under `src/robotics_lab/`:

| Module | Responsibility |
| --- | --- |
| `world.py` | 2D occupancy grid, robot pose, start/goal; loadable from a text map. |
| `perception.py` | Deterministic ray-casting range sensor — builds a local occupancy belief. |
| `planning.py` | A* path planning (4- or 8-connected) with an admissible heuristic. |
| `control.py` | Discrete pure-pursuit-style waypoint follower that executes the plan. |
| `hri.py` | Rule-based natural-language command parser (`"go to the goal"`, `"move to 5,3"`, `"stop"`). |
| `simulate.py` | Ties it together and renders the result as ASCII and SVG. |

Everything is **stdlib-only** (no numpy, no matplotlib), **deterministic**, and
runs with **no hardware, no network, and no API keys**.

## Why it matters

Autonomy is not one model — it is a *pipeline* where perception, planning, and
control each have to be correct and each have to fail safely. This lab makes that
pipeline small enough to read in an afternoon while keeping the parts honest:

- A* returns a **provably shortest** path (admissible heuristic, no corner cutting).
- Perception is **partial and occluded** — exactly the belief problem real robots face.
- The controller **validates every step**, so a bad plan fails loudly instead of
  clipping a wall.
- The HRI layer is **rule-based and auditable**, with a hard `stop` safety override.

It is a clean teaching and prototyping substrate, and a faithful sketch of the
concerns that scale up to warehouse AGVs and inspection robots.

## Architecture

The pipeline runs left to right: a natural-language command is parsed into an
intent and a goal; the robot perceives its surroundings on the occupancy grid;
A* plans a shortest path; the controller follows it waypoint by waypoint; and the
executed trajectory plus a per-step log come back out. See the diagram above.

## Demo / screenshots

Running the built-in example plans and executes a route through a 10x10 maze and
prints the map with the path drawn (`o`), start (`S`), and goal (`G`):

![Demo](docs/demo.png)

```text
Command: 'go to the goal'

Soooo#oooo
.###o#o##o
.#ooo#o#oo
.#o###o#o#
.#ooooo#o.
.#.#####o#
.#.#...#oo
.#.#.#.##o
...#.#...o
####.#..#G

command : 'go to the goal' -> goto_goal
goal    : (9, 9)
steps   : 32
cost    : 32.00
status  : SUCCESS
note    : Reached (9, 9) in 32 steps (path cost 32.00).
legend  : # wall  . free  o path  S start  G goal
```

`simulate.render_svg()` produces the same scene as a vector image for dashboards
and docs.

## How to run

```bash
git clone https://github.com/santismm/robotics-ai-lab.git
cd robotics-ai-lab

python3 -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate

pip install -e ".[dev]"

# run the navigation demo
python examples/run_navigation.py

# run the test suite
pytest -q
```

The package has **zero runtime dependencies**; `[dev]` only pulls in `pytest`
and `ruff` for testing and linting.

## Business use case

The same perceive-plan-act loop underpins real autonomy programs:

- **Warehouse & intralogistics (AGV/AMR):** route mobile robots around racking
  and other traffic on an occupancy map — the core of any goods-to-person fleet.
- **Inspection & maintenance:** plan coverage routes for a robot traversing a
  plant, substation, or pipeline corridor while avoiding no-go zones.
- **Operations digital twin:** simulate routing decisions offline — throughput,
  path cost, dead-ends — before committing changes to a live floor.
- **Natural-language tasking:** let an operator dispatch a robot with plain
  language (`"go to the charger"`) through an auditable command layer.

Because it is deterministic and dependency-free, it is also a clean substrate for
unit-testing planning/control logic in CI before it ever touches a fleet.

## Responsible AI considerations

- **Safety first.** The controller never executes an unvalidated move, and the
  HRI parser treats `stop`/`halt` as a hard, deterministic override that wins
  over any other intent. If you replace the rule-based parser with an LLM, keep
  that override deterministic.
- **Sim-to-real gap.** This is a *simulation*. Real sensors are noisy, wheels
  slip, localization drifts, and the world moves. Do not connect this controller
  to physical actuators without an independent safety layer (e-stop, collision
  monitoring, watchdog) and proper sensor models.
- **Human oversight.** Autonomy should be supervisable. The command layer is
  intentionally simple and inspectable so a human can always understand what the
  robot was told and why it chose a path.
- **Transparency.** Every run returns the plan, the executed trajectory, and a
  step log — the decision is fully traceable.

## Limitations

- 2D grid only; no continuous geometry, kinematics, or dynamics.
- Perception is noise-free and the world is fully static (no moving obstacles).
- Single robot; no multi-agent coordination or traffic management.
- Planning is global and one-shot — there is no replanning loop reacting to new
  observations (the perception belief is produced but not yet fed back into A*).
- The controller assumes the planned path is on the same grid as the world.

## Roadmap

- [ ] Closed-loop replanning: feed the perception belief back into A* (D*-lite style).
- [ ] Dynamic / moving obstacles and time-aware planning.
- [ ] Noisy sensor and motion models with a simple particle-filter localizer.
- [ ] Multi-robot coordination and conflict-based search.
- [ ] Cost maps (terrain / risk weighting) beyond binary free/occupied.
- [ ] Animated SVG/GIF trajectory playback.

## License

Licensed under the [Apache License 2.0](LICENSE).

## Disclaimer

Opinions are my own. No confidential client or employer information is shared
here. This is an educational lab intended for learning and prototyping, not a
production robotics framework.
