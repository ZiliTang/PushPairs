# PushPairs · One Python policy for 2D pushing

**Give the robot a map, the objects to move and a goal region for each.** The same program decides what to push first, where to make space and how to turn a long object through a tight opening.

[中文说明](README.zh-CN.md) · [Download the interactive replay](https://github.com/ZiliTang/PushPairs/raw/refs/heads/main/docs/index.html?download=1) · [Protocol and policy API](docs/protocol.md) · [Episode results](results/reference.csv)

![24 simulated runs of one pushing policy. Each column shows six examples of rearrangement, multi-object delivery, moving obstacles or navigating narrow passages.](docs/grid.gif)

The **green disk** can only push. Each colored piece must fit entirely inside its matching dashed target. Light gray pieces can move. Dark walls stay fixed.

[Download the interactive viewer](https://github.com/ZiliTang/PushPairs/raw/refs/heads/main/docs/index.html?download=1) and open it locally. Open **Choose a scene from the README grid** and click a thumbnail to compare **two assignments from the same start**. The grid shows 24 selected successes, each scaled to the same playback duration. The viewer uses a shared clock for each pair and includes two additional comparisons showing failures.

## What one program can do

| Watch the columns from left to right | What to look for |
|---|---|
| **Rearrangement** | Pieces cannot pass in a single-file channel. The robot pushes them out, parks them and reloads them in a new order. |
| **Multiple goals** | Up to four pieces need to be in place at once. A delivery can block the next one. |
| **Movable obstacles** | The robot can push a loose piece out of a doorway or make room among irregular polygons. |
| **Narrow passages** | A long bar has to turn before it fits. Other maps have angled openings, staggered gaps and two-way traffic. |

All 24 runs use **Astra v8**, developed by GPT-6.3 Astra (high). The [Python policy](astra/policy.py) calls a C++17 planner that reasons about geometry and simulates candidate pushes on the CPU. The program uses the full physical state and known dynamics. It runs without task IDs, model weights, API keys or a GPU.

## Try it

To run both assignments yourself, use Linux x86-64, Python 3.11, g++ with C++17, and GNU patch. Run these commands from the project root.

```bash
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python build.py
python benchmark.py --suite reorder --id shuffle3-005 --save runs/example
python benchmark.py --verify runs/example/*.json
python gallery.py runs/example/*.json --out runs/replay.html
```

Open `runs/replay.html` locally. The build links to the active Pymunk installation. Rebuild after changing environments. To test your own policy you can skip the C++ build.

```bash
# A minimal controller showing the interface
python benchmark.py --suite basic --id open-000 --policy example.py

# Run a whole suite, or all nine
python benchmark.py --suite reorder --jobs 2 --out runs/reorder.csv
python benchmark.py --suite all --jobs 4 --out runs/all.csv
python -m unittest discover -s tests -v
```

### Use the policy from Python

After building, run this from the project root. Each call to `act` takes the current observation and returns the disk's desired velocity in meters per second.

```python
from benchmark import ROOT, load_policy, load_suite
from sim import World

task = next(s for s in load_suite("reorder") if s["id"] == "shuffle3-005")
scene = task["obs"][0]
world = World(scene)
robot = load_policy(ROOT / "build/astra/policy.py")()
for _ in range(scene["limit"]):
    if world.success():
        break
    vx, vy = robot.act(world.obs())
    world.step((vx, vy))
print(world.success())
```

Change `[0]` to `[1]` to switch assignments. To supply your own scene, replace `scene` with a [scene dictionary](docs/protocol.md#interface). It specifies the map boundaries and fixed walls, the robot's start, and each body's shape, pose, velocity, mass and goal. Goals can be circles or axis-aligned rectangles. Give loose obstacles a goal of `None`.

<details>
<summary>Try your own map with a movable gate blocker</summary>

Replace the two lines starting with `task =` and `scene =` above with the following code. Two wall segments leave a gap occupied by a movable block. The robot must deliver the other block to a circular target on the right. Try changing the gap width, the obstacle mass or the goal position.

```python
def box(x, y, half_w, half_h):
    return [[x-half_w, y-half_h], [x+half_w, y-half_h],
            [x+half_w, y+half_h], [x-half_w, y+half_h]]

scene = {
    "size": [6, 4], "step": 0, "limit": 300,
    "robot": [0.6, 2, 0, 0],
    "walls": [box(3, 0.7, 0.1, 0.7), box(3, 3.3, 0.1, 0.7)],
    "objects": [
        {"parts": [box(0, 0, 0.3, 0.2)], "mass": 1,
         "state": [1.5, 2, 0, 0, 0, 0],
         "goal": {"kind": "circle", "center": [5, 2.5], "radius": 0.6}},
        {"parts": [box(0, 0, 0.2, 0.4)], "mass": 1,
         "state": [3, 2, 0, 0, 0, 0], "goal": None}
    ]
}
```

</details>

## Why pairs?

PushPairs benchmarks the same policy on **1,596 pairs across nine suites**. The 3,192 episodes use 1,436 distinct physical starts. Within a pair, only the goals change. The policy starts fresh each time and scores a pair only if it solves **both** assignments.

![Two rollouts from one channel. The robot empties it and parks the objects in different orders.](docs/shuffle.gif)

Watch which piece goes back into the channel first when the goals change. In the next pair, the same long bar must pass through a slot and reach two different destinations.

![A rod rotates to fit through a narrow opening and heads to two different destinations.](docs/slit.gif)

### Reference results

The table reports the frozen Astra v8 planner. Each row is a separate task family with a different distribution. The last row deliberately probes a weakness of this planner.

| Suite | What changes the plan? | Pairs solved | Episodes solved |
|---|---|---:|---:|
| `basic` | Detours, movable blockers, shape changes | 299/300 | 599/600 |
| `precision` | Narrow slots, docking, swaps | 239/240 | 478/480 |
| `coordination` | Queues, angled gaps, exchanges | 160/160 | 320/320 |
| `layouts` | Turns, bays and combined obstacles | 160/160 | 320/320 |
| `polygons` | Irregular bodies and free-form clutter | 238/240 | 478/480 |
| `passages` | Passing and yielding at bottlenecks | 96/96 | 192/192 |
| `reorder` | Reversing or cycling a single-file queue | 144/144 | 288/288 |
| `mixed` | Side passages, concave shapes, four-body cycles | 95/96 | 191/192 |
| `blocked` | Correct order, inaccessible middle body | **80/160** | **160/320** |

The planner receives exact geometry and known dynamics. Each episode allows 10 CPU seconds for initialization and control. It adjusts its search budget as CPU time runs out, so fresh runs can vary by machine. See the [protocol](docs/protocol.md) for the split, limits and how to report results.

### A challenge hidden in an already sorted queue

![Same goal, two policies. The original planner times out. The extension clears and reloads the channel.](docs/blocked.gif)

The pieces already appear in the right order. The middle one still has to move, but both ends are blocked. The original planner keeps trying to reach a useful pushing position. A follow-up [14-line change](astra/blocked.patch) lets it reuse its existing staging routine in this case.

| Requirement | Astra v8 | With the extra check |
|---|---:|---:|
| Move the whole queue closer together | 0/160 | 155/160 |
| Move only an end piece | 160/160 | 160/160 |
| Both assignments solved per pair | 80/160 | 155/160 |

The extension was developed separately after inspecting failures on a preceding task family. Its reported evaluation covers this challenge. The animation above compares the **same assignment** with two policies.

```bash
python benchmark.py --suite blocked --id compress3-002 --policy astra
python benchmark.py --suite blocked --id compress3-002 --policy blocked
```

## How it works

1. **Plan a route.** Estimate object clearance, turning requirements and reachable pushing positions on a grid.
2. **Choose a delivery order.** Identify when one object would block another. In a single-file channel, push the queue out, park bodies temporarily and reload from the far end.
3. **Try short pushes.** Simulate candidates with the known physics model. Score position, orientation, access to the next push and disturbance to other deliveries.
4. **Execute and observe.** Send a short sequence of velocity commands, then replan from the new state.

Start with [the planner](astra/planner.h), [the staging routine](astra/maneuver.h) or [the simulator](sim.py). The task design draws on PushingBots and Push Around. This is a separate single-robot environment. No head-to-head evaluation against those systems is claimed.

## Credits and license

Zili Tang and contributors. GPT-6.3 Astra (high) developed the reference algorithm over three development rounds with simulator access. The research team and coding assistants prepared the benchmark, independent evaluations, follow-up rule and release. All inference during the benchmark uses local code.

[MIT](LICENSE). Third-party dependencies retain their respective licenses.
