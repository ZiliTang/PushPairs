# PushPairs

**One robot. Same starting scene. Two different assignments.** Can a pushing policy solve both?

[中文说明](README.zh-CN.md) · [Download the interactive replay](https://github.com/ZiliTang/PushPairs/raw/refs/heads/main/docs/index.html?download=1) · [Protocol and policy API](docs/protocol.md) · [Episode results](results/reference.csv)

![Two rollouts from the same single-file channel. The robot empties it and parks the objects in different orders.](docs/shuffle.gif)

The green disk can only push. Each colored body must end up inside the dashed region of the same color. The bodies cannot pass each other inside this corridor. Watch which one the robot sends back in first when the goals change.

PushPairs is a **2D rigid-body manipulation benchmark** with 1,596 pairs, 3,192 episodes and 1,436 distinct physical starts. It includes a CPU simulator, randomized scene generators, a frozen test set, a Python policy interface, and a reference planner developed by **GPT-6.3 Astra (high)**. The planner uses geometric reasoning and forward simulation. Running it requires no model, API key, or GPU.

## Try it

For a quick tour, download [docs/index.html](docs/index.html) and open the file in a browser. It is self-contained and includes seven synchronized comparisons, playback controls and a failure case. The animations replay simulated states. Playback is accelerated.

To run both assignments yourself, use Linux x86-64, Python 3.11, g++ with C++17, and GNU patch. From a checkout:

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

## What changes between runs?

The robot, velocities, walls and bodies stay exactly the same. Each rollout starts from scratch with its own goal assignment. A pair scores one only if **both** rollouts succeed under the same policy. The evaluator also reports individual successes and CPU timeouts.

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
