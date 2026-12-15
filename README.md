# Warehouse Robot Path Planning and Collision Avoidance

> **Motion Sandbox · Preliminary VO and ORCA experiments in 2D and 3D**
>
> [Watch in 2D](#2d-results) · [Watch in 3D](#3d-results) · [270 warehouse runs](#3-newton-warehouse-study) · [Final slides with playback (PPTX)](slides/Warehouse_Robot_EN_Playback.pptx)

---

## About this post

Our **three-person team** studied how a warehouse robot could reach its destination safely when workers crossed its route.

| Part | Topic | Research | Deep dive |
| --- | --- | --- | --- |
| **1** | **Preliminary VO and ORCA experiments in 2D and 3D, plus the final PowerPoint** | **Lee hyun seok (me)** | **[This post](#1-preliminary-experiments-in-motion-sandbox)** |
| 2 | Main warehouse experiments in Newton | Kim Min-ju | [270-run results](#3-newton-warehouse-study) · [Main repository](https://github.com/xericen/Robot) |
| 3 | Oral presentation, Korean and English scripts, Q&A preparation, and project report | Lee Do-hyeong | [Presentation and report](#4-presentation-and-project-report) |

**I ran the preliminary experiments and created the final PowerPoint.** In the 16-agent 2D trials, both algorithms achieved 100% arrival. Yet in three of the five VO runs, at least two agents overlapped along the way.

---

## Table of contents

1. [**Preliminary experiments in Motion Sandbox (my part)**](#1-preliminary-experiments-in-motion-sandbox) · [Problem](#the-problem) · [Solutions](#two-solutions)
2. [Results by agent count](#2-results-by-agent-count) · [2D](#2d-results) · [3D](#3d-results) · [Trade-offs](#trade-offs-and-limits)
3. [Newton warehouse study](#3-newton-warehouse-study) · [270 runs across nine combinations](#results-across-nine-combinations)
4. [Presentation and project report](#4-presentation-and-project-report)
5. [Reproduce the preliminary experiments](#reproduce-the-preliminary-experiments)
6. [References](#references)

---

## 1. Preliminary experiments in Motion Sandbox

### The problem

Two agents approach a crossing. Each can reach its goal by going straight, but their paths put them in the same place at the same time. If both turn based on where the other *was* heading, their new paths can still conflict.

Before the warehouse trials, I isolated that interaction in Motion Sandbox. **As the number of agents grows, can they reach their goals within 20 seconds without overlapping?** I also measured how much CPU time each update took for the whole group.

### Two solutions

Both methods start with the velocity each agent would choose if it had a clear path to its goal. Every 0.1 seconds, all agents use the same snapshot to choose their next velocities. Both methods look two seconds ahead.

| Method | How it handles the crossing | Implementation in Motion Sandbox |
| --- | --- | --- |
| **Velocity Obstacles (VO)** · [Fiorini & Shiller, 1998][vo-paper] | Each agent rejects velocities that predict a collision if its neighbors keep their current velocities. | [`vo.py`](vo.py) samples speeds and directions and picks the feasible option closest to the preferred velocity. If none qualifies, it tries to delay contact or increase separation. |
| **Optimal Reciprocal Collision Avoidance (ORCA)** · [van den Berg et al., 2011][orca-paper] | Each agent takes half of the velocity correction needed to avoid a conflict. | [`orca.py`](orca.py) combines the constraints from all neighbors and finds the closest feasible velocity within the speed limit. It relaxes constraints if they conflict. |

### Experiment design

I tested **4, 8, 12, 16, and 20 agents** in an open 2D square and a 3D cube, each 10 m per side. Each agent had a radius of 0.30 m and a speed limit of 1 m/s. Each count used a new layout. For a given dimension, count and seed, both methods started with identical positions, velocities and goals.

Five seeds (42–46) per setting gave me **100 runs**. I recorded three measures.

- **Arrival rate** is the percentage of agents that came within 0.05 m of their goal at least once during the run.
- **Minimum clearance** is the smallest surface gap between any two agents, including [between time steps](metrics.py). With a radius of 0.30 m each, two agents overlap whenever their centers are less than 0.60 m apart. That gives a negative gap.
- **CPU time per step** is the simulation's CPU time divided by 200 steps. I excluded scenario generation, clearance analysis and rendering.

---

## 2. Results by agent count

**VO is on the left and ORCA is on the right.** Both animations use my Motion Sandbox trajectories for seed 42 at 4× speed. Each dot moves toward the × of the same color. **Reached** counts first arrivals. **Min gap** turns red once two agents overlap.

I plotted the results from [all five seeds](#reproduce-the-preliminary-experiments) in Figures 1 and 2. Lines show the mean and shaded bands show the range. CPU time uses a logarithmic scale. The clearance scale differs between figures.

### 2D results

![VO and ORCA side by side in 2D as the agent count increases from 4 to 20](assets/comparison_2d.gif)

**Follow the pink agent from the upper right in the 12-agent run.** It reaches the lower-left goal with ORCA. With VO, it changes direction several times and misses the 20-second deadline. The final count is 11 of 12 for VO and 12 of 12 for ORCA.

![2D goal arrival, minimum clearance and CPU time per step for VO and ORCA](assets/agent_count_2d.png)

*Figure 1. In 2D, the arrival rates coincide at 16 agents even though the minimum clearances differ.*

At **20 agents**, the animation ends with everyone at their goals under both methods. The other four seeds change the picture. Across all five runs, VO recorded 95 arrivals out of 100 and at least one overlap in every run. ORCA recorded 100 arrivals and no overlaps.

### 3D results

![VO and ORCA side by side in 3D as the agent count increases from 4 to 20](assets/comparison_3d.gif)

**Watch the minimum gap at 16 agents.** The smallest gap in this run is 0.011 m with VO and 0.020 m with ORCA. Agents whose paths appear to cross can be at different heights.

![3D goal arrival, minimum clearance and CPU time per step for VO and ORCA](assets/agent_count_3d.png)

*Figure 2. In 3D, both methods reached every goal without overlap. Mean minimum clearance fell from about 0.61 m at 4 agents to about 0.02 m at 20.*

At 16 agents, the five-seed averages reverse the ordering in the animation. Mean minimum clearance was **0.028 m for VO** and **0.026 m for ORCA**. With five layouts and a difference of only 2 mm, I would hesitate to choose either method on 3D clearance alone.

### Trade-offs and limits

At 20 agents, the two methods produced identical arrival rates in 3D. CPU time still differed by a factor of about nine. The table summarizes the 20-agent results from Figures 1 and 2 across five runs per method.

| Setting | Method | Arrivals | Runs with overlap | Mean CPU time per step |
| --- | --- | ---: | ---: | ---: |
| 2D, 20 agents | VO | 95/100 | 5/5 | 39.2 ms |
| 2D, 20 agents | ORCA | 100/100 | 0/5 | 5.2 ms |
| 3D, 20 agents | VO | 100/100 | 0/5 | 38.6 ms |
| 3D, 20 agents | ORCA | 100/100 | 0/5 | 4.4 ms |

**VO trades search resolution for computation time.** In 2D, the grid combines 180 directions with 8 speeds. At 20 agents, each agent checks those 1,440 candidates against 19 neighbors. A coarser grid would reduce the work but could miss a narrow opening. I kept the grid fixed, so the timings apply to that choice.

**ORCA depends on cooperation in this setup.** It used less CPU time per step at every tested count. Here, both agents in each pair split the work of avoiding each other. In the warehouse study, workers followed fixed patrols, so the robot had to make the entire adjustment.

### What I learned

I would use ORCA as the baseline for another cooperative 2D trial. It kept a positive gap in all 25 runs and reached every goal. I would also keep measuring the closest approach throughout each run. The 16-agent example shows exactly what a final count can hide.

The 3D agents could move vertically, and I sampled their positions in a volume. Those conditions change how often paths intersect. The results describe these five layouts per setting and cannot establish how a ground robot will behave in a crowded aisle.

---

## 3. Newton warehouse study

In the warehouse, avoiding contact was only part of the task. **Which combination of route planner and local avoidance method could get the robot to its goal while keeping at least 0.35 m away from workers and shelves?**

The [team repository documents 90 runs with A*][warehouse-batch]. The `newton.py` study added 90 runs with Dijkstra and 90 with RRT, bringing the main experiment to **270 runs**. [Slides 9–15 of our final presentation](slides/Warehouse_Robot_EN_Playback.pptx) report the full results. The 100 Motion Sandbox runs above are separate.

### Experimental design

We paired each global planner (**A\***, **Dijkstra**, **RRT**) with each local method (**Naive**, **VO**, **ORCA**). Each pair ran on six warehouse layouts with five environment seeds (42–46). That gave us 30 runs per pair and 90 per local method.

Four workers crossed an aisle and patrolled back and forth. The robot followed waypoints at up to 1.2 m/s. Naive steered away from nearby workers. VO screened 74 candidate velocities over three seconds. ORCA assigned the full avoidance correction to the robot. Newton simulated how the robot tracked the selected velocity and recorded contacts.

### Results across nine combinations

Each cell gives **goal reached / collision-free arrival / safe arrival**. Each criterion builds on the previous one.

| Global planner | Naive | VO | ORCA |
| --- | ---: | ---: | ---: |
| A\* | 23 / 16 / 7 | 27 / 23 / **13** | 26 / 21 / 1 |
| Dijkstra | 23 / 15 / 6 | 27 / 23 / **13** | 26 / 21 / 1 |
| RRT | 26 / 14 / 6 | **30** / 22 / 12 | 29 / 20 / 5 |
| **All planners** | **72 / 45 / 19** | **84 / 68 / 38** | **81 / 62 / 7** |

- **237 of 270** runs reached the goal within 180 s. The robot had to be within 0.25 m of the target and moving at 0.02 m/s or less.
- **175 of 270** reached the goal without any robot contacts during the run.
- **64 of 270** also maintained at least 0.35 m of clearance from both workers and fixed obstacles throughout the run.

**Why the distinction matters.** Of the 175 collision-free arrivals, 111 came too close to a worker or a fixed obstacle. On [slide 11](slides/Warehouse_Robot_EN_Playback.pptx), the robot followed the same RRT route through the maze (map 4, seed 44). VO arrived safely in 36.633 s. ORCA arrived just 0.067 s later without contact but entered the 0.35 m buffer. Naive timed out.

**Which pair performed best?** RRT + VO reached the goal in all 30 runs and had the shortest mean arrival time (39.05 s). The time averages exclude the 33 runs that missed the deadline. A\* + VO and Dijkstra + VO tied for the most safe arrivals, with 13 each. RRT + VO finished just one safe arrival behind them.

**What changed from the sandbox?** ORCA kept a positive gap in every cooperative 2D trial. In Newton, the robot took full responsibility for avoidance and had to preserve a larger buffer. VO had the most safe arrivals with every planner, but it also took the longest to choose a velocity. Mean decision times were 1.581 ms for VO, 0.071 ms for ORCA and 0.024 ms for Naive. These times cover one robot's local decision, while the sandbox charts measure a full update for all agents.

---

## 4. Presentation and project report

I created the [final PowerPoint](slides/Warehouse_Robot_EN_Playback.pptx) and placed the simulation clips side by side on slide 11 so the audience could compare the trajectories.

Lee Do-hyeong delivered the presentation, wrote the Korean and English scripts, prepared for the Q&A, and wrote the project report.

---

## Reproduce the preliminary experiments

Use Python 3.10 or later. Open a terminal in the folder containing `main.py` and install the dependencies.

```bash
python -m pip install -r requirements.txt
```

**2D · 12 agents** — Run each command separately. Close the animation window before starting the next run.

```bash
python main.py --dimensions 2 --algorithm vo --agents 12 --seed 42 --keep-running
python main.py --dimensions 2 --algorithm orca --agents 12 --seed 42 --keep-running
```

**3D · 16 agents**

```bash
python main.py --dimensions 3 --algorithm vo --agents 16 --seed 42 --keep-running
python main.py --dimensions 3 --algorithm orca --agents 16 --seed 42 --keep-running
```

Keep the seed, dimension and agent count the same within each pair. The `--keep-running` flag runs all 200 steps at 0.1 s per step, even if everyone arrives early. Add `--no-show` for terminal output only.

| Seed 42 | VO | ORCA |
| --- | --- | --- |
| 2D, 12 agents | 11/12 reached · −0.051 m minimum gap | 12/12 reached · 0.020 m minimum gap |
| 3D, 16 agents | 16/16 reached · 0.011 m minimum gap | 16/16 reached · 0.020 m minimum gap |

<details>
<summary>Reproduce the chart values across all 100 runs</summary>

Start a fresh Python session with `python` in the same folder. Paste the block below and press Enter on a blank line. For each setting, the script counts runs with an overlap and prints the mean, minimum and maximum across five seeds. The three columns in each array are arrival rate (%), minimum gap (m) and CPU time per step (ms). CPU timings vary by machine.

```python
import os
from itertools import product
from time import process_time
for key in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[key] = "1"

import numpy as np
from main import run_simulation
from metrics import minimum_clearance
from scenario import generate_scenario

for dim, n, method in product((2, 3), (4, 8, 12, 16, 20), ("vo", "orca")):
    rows = []
    for seed in range(42, 47):
        p, v, goals = generate_scenario(seed, n, dimensions=dim, max_initial_speed=0.8)
        start = process_time()
        result, info = run_simulation(method, positions=p, velocities=v, goals=goals,
                                      steps=200, dt=0.1, stop_on_all_arrived=False)
        ms = (process_time() - start) * 1000 / 200
        arrival = 100 * np.isfinite(info["first_arrival_times"]).mean()
        rows.append((arrival, minimum_clearance(result, 0.3), ms))
    values = np.array(rows)
    overlaps = np.count_nonzero(values[:, 1] < 0)
    print(f"{dim}D, {n} agents, {method.upper()} | runs with overlap: {overlaps}/5")
    print("mean", values.mean(0), "min", values.min(0), "max", values.max(0))
```

</details>

Run the tests with `python -m unittest -v`.

---

## References

1. Fiorini, P., & Shiller, Z. (1998). [Motion Planning in Dynamic Environments Using Velocity Obstacles][vo-paper]. *The International Journal of Robotics Research, 17*(7), 760–772.
2. van den Berg, J., Guy, S. J., Lin, M., & Manocha, D. (2011). [Reciprocal n-Body Collision Avoidance][orca-paper]. *Robotics Research*, 3–19. Springer.
3. RVO2-3D Library. [Version 1.0 documentation](https://gamma-web.iacs.umd.edu/RVO2/documentation/3d-1.0/) and [source code](https://github.com/snape/RVO2-3D). Background on three-dimensional reciprocal avoidance.
4. Project team. [Newton warehouse experiments with A*][warehouse-batch]. The [90-run measurements][warehouse-data] cover the A* row.
5. Project team. [Warehouse Robot Path Planning and Collision Avoidance](slides/Warehouse_Robot_EN_Playback.pptx). Slides 6–8 describe the local methods. Slides 9–15 report the design and results of the 270-run study.

[vo-paper]: https://doi.org/10.1177/027836499801700706
[orca-paper]: https://doi.org/10.1007/978-3-642-19457-3_1
[warehouse-batch]: https://github.com/xericen/Robot/blob/ac31aa99d96e7acbdffabb7444c0590e1b68c259/README.md#results-from-the-preserved-90-run-batch
[warehouse-data]: https://github.com/xericen/Robot/blob/ac31aa99d96e7acbdffabb7444c0590e1b68c259/warehouse-collision-avoidance/results/newton/studies/20261117T133155_2c92afba/measurements.csv
