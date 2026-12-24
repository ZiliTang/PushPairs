# PushPairs protocol

[Home](../README.md) · [Scene hashes](../scenes/manifest.json) · [Recorded results](../results/reference.csv)

## What counts as solving a pair?

Each row of a suite supplies two complete initial observations. Removing the goals leaves identical geometry, ordering, physical state, materials and horizon. Use the **same frozen policy**, freshly initialized for each assignment. There is no communication between the two rollouts. Let the two success indicators be $s_{i,0}$ and $s_{i,1}$. Report these quantities **per suite** for $N$ pairs.

- Pair score = $\frac{1}{N}\sum_i s_{i,0}s_{i,1}$.
- Episode score = $\frac{1}{2N}\sum_i(s_{i,0}+s_{i,1})$.
- Report CPU timeouts and your machine, software versions, policy version and random seeds. For a stochastic controller, repeat both assignments for each seed and report the distribution across repeats. Do not pick the best seed per scene.

The primary score rewards solving both assignments. Always include failures. Avoid pooling the suites into a population estimate. There are 1,596 pairs but only 1,436 distinct initial physical states. In `polygons` two sets of 80 pairs share geometry and initial body states. In `blocked` 80 starts each support two paired tasks. Any resampling for uncertainty estimates should group by physical start.

The nine published suites are a curated subset of research evaluations. They were generated in stages as the task family grew. The reference author used separate development scenes. The evaluator selected harder families after earlier results and provided related development examples. The files are now public, so report any development on them. The fixed suites serve as regression tests. Use new seeds for fresh generalization claims. No guarantee of physical solvability is assumed for every instance.

## Interface

Run `python benchmark.py --policy my_policy.py --suite basic --id open-000`. The file must provide a zero-argument class named `Policy` with a method `act(self, obs)`. Only run code you trust. The runner imports it into the evaluation process.

```python
class Policy:
    def act(self, obs):
        x, y, vx, vy = obs["robot"]
        return 0.0, 0.0  # replace with the desired velocity in m/s
```

The controller receives a fresh copy of this dictionary at each decision. SI units are used. The origin is at the lower left. Angles increase counterclockwise from the positive x axis.

| Field | Meaning |
|---|---|
| `size` | [width, height]. The four outer boundaries are implicit. |
| `walls` | List of fixed convex polygons in global coordinates, each a list of [x, y] vertices. |
| `robot` | [x, y, vx, vy] for a disk of radius 0.14 m and mass 1 kg. |
| `objects` | List of movable rigid bodies. Each has `mass`, `parts`, `state`, `goal`. |
| `parts` | Convex polygons expressed in local coordinates about a shared center of mass. |
| `state` | [x, y, angle, vx, vy, angular velocity], in meters, seconds and radians. |
| `goal` | Null for freely movable clutter. Otherwise a circle with `kind="circle"`, `center=[x,y]`, `radius=r`, or an axis-aligned rectangle with `kind="rect"`, `center=[x,y]`, `half=[hx,hy]`. |
| `step`, `limit` | Completed decisions and maximum decisions, respectively. Use the supplied limit (300–600). |

The action is a finite 2-vector of desired velocity. The simulator clips its norm at 1 m/s. The velocity servo is limited to 18 N. One decision lasts 0.2 seconds, integrated in twelve 1/60 s substeps. At a decision boundary, **every vertex** of every required body must simultaneously lie in its assigned region. The same bodies must each have linear speed ≤ 0.08 m/s and absolute angular speed ≤ 0.20 rad/s. The episode ends there. This test does not certify subsequent settling.

### Compute and access rules

Use a single CPU thread. The per-episode allowance for policy construction and action generation is 10 CPU seconds. Imports, observation copying, logging and evaluator physics steps are excluded. The runner checks elapsed process CPU time when a call returns and discards an over-budget action. It is a cooperative runner, with no hard interruption of a hung controller. Invalid actions and uncaught exceptions stop the run, which must be reported as incomplete. Do not hide planning work in imports or launch subprocesses to evade the budget.

Forward simulation reconstructed from the observation is allowed. No live simulator access, state rollback, suite or episode IDs, saved solutions, external inference services or network calls. Keep all cross-episode state frozen. For fair timing use the same host for methods being compared.

## Designing new cases

The public development generators are in `tasks.py`, `harder.py`, `compound.py`, `freestyle.py`, `corridor.py` and `sorting.py`. Each exposes `FAMILIES` and `make(family, seed, variant)`. Specialized evaluation layouts are supplied as fixed JSON. The same seed does not by itself guarantee a valid new pair if randomized placement rejects one variant. Verify both physical starts match and the goals differ before using a new pair. Preserve the original test files.

```python
import sorting
from sim import World

starts = [sorting.make("shuffle3", seed=77, variant=i) for i in (0, 1)]
world = World(starts[0])
world.step((0.2, 0.0))
print(world.obs()["step"], world.success())
```

For a custom outline, use `freestyle.from_outline` to decompose a simple polygon without holes into convex pieces. Check for overlaps, valid placement of goals and feasible routes. The reference planner assumes valid inputs matching the included task family.

## Artifacts and reproducibility

- `results/reference.csv` contains the original frozen evaluation records, with identifiers renamed for the release. In this file `policy=astra` denotes v8. `policy=blocked` denotes v8 plus the independent check in [blocked.patch](../astra/blocked.patch). The suite also called `blocked` tests the two approaches on identical inputs. The patch was designed on an earlier set of 40 physical starts, separate from the 80 in this suite.
- An episode record includes policy, suite, pair ID, assignment (0 or 1), result, consumed decisions, policy CPU seconds and SHA-256 of the final observation serialized as compact sorted-key JSON. The runner supports parallel episodes with `--jobs`. Each episode stays single-threaded.
- Planning effort adapts to measured CPU use. Long runs can diverge across hosts or CPU loads. Replaying saved actions checks the resulting physics independently of planning. Bit-exact state hashes use the original Linux x86-64 environment and pinned dependencies.
- [examples.json](../results/examples.json) includes initial observations and commands for 52 traces. `python gallery.py --out docs/index.html` rebuilds the offline player from these commands and validates final states. The viewer rounds positions solely for display. Each sample stops at its own terminal frame.
- The README grid follows the 24 cases with a `showcase` field in file order, left to right across each row. The field selects assignment 0 or 1. Each panel samples recorded poses at equal fractions of its own duration. The player shows both assignments on the same simulation clock. To rebuild the grid, install DejaVu Sans Bold and Pillow (`python -m pip install Pillow==13.0.0`), then run `python docs/render_grid.py`. These extras are only for rendering the GIF.
- The C++ planner links against the C API exported by Pymunk 6.9.0's Chipmunk library. The small patch changes the condition for calling an existing routine. All other source files of the two compiled planners are identical.
