# Warehouse Robot Path Planning and Collision Avoidance

> **Motion Sandbox · Preliminary study of VO and ORCA in 2D and 3D**
>
> [Watch in 2D](#2d-results) · [Watch in 3D](#3d-results) · [Final slides with playback (PPTX)](slides/Warehouse_Robot_EN_Playback.pptx)

---

## About this post

Our **three-person team** studied how a warehouse robot could reach its destination safely when workers crossed its route.

| Part | Topic | Research | Deep dive |
| --- | --- | --- | --- |
| **1** | **Preliminary VO and ORCA experiments in 2D and 3D, plus the final PowerPoint** | **Lee hyun seok (me)** | **[This post](#1-preliminary-experiments-in-motion-sandbox)** |
| 2 | Main warehouse experiments in Newton | Kim Min-ju | [Main repository](https://github.com/xericen/Robot) |
| 3 | Oral presentation, Korean and English scripts, Q&A preparation, and project report | Lee Do-hyeong | [Presentation and report](#3-presentation-and-project-report) |

**I ran the preliminary experiments and created the final PowerPoint.** Before the warehouse trials, I wanted to see how two collision avoidance algorithms behaved as more agents shared the same space.

---

## Table of contents

1. [**Preliminary experiments in Motion Sandbox (my part)**](#1-preliminary-experiments-in-motion-sandbox)
2. [Results by agent count](#2-results-by-agent-count) · [2D](#2d-results) · [3D](#3d-results)
3. [Presentation and project report](#3-presentation-and-project-report)
4. [Reproduce the preliminary experiments](#reproduce-the-preliminary-experiments)
5. [References](#references)

---

## 1. Preliminary experiments in Motion Sandbox

- **Velocity Obstacles (VO)** checks which velocities would lead to a collision if nearby agents kept moving at their current velocities.
- **Optimal Reciprocal Collision Avoidance (ORCA)** splits the adjustment needed to avoid a collision equally between each pair of agents.

I tested **4, 8, 12, 16, and 20 agents** in 2D and 3D. Each run lasted 20 seconds. For every layout, both algorithms started with the same positions, velocities, and goals. Five random seeds (42–46) per setting gave me 100 runs.

---

## 2. Results by agent count

**VO is on the left and ORCA is on the right.** The animations show seed 42 at 4× speed. Each dot moves toward the × of the same color. **Reached** counts agents that have reached their goals at least once. **Min gap** turns red if two agents overlap.

The charts summarize all five seeds. Lines show the mean and shaded bands show the range.

### 2D results

![VO and ORCA side by side in 2D as the agent count increases from 4 to 20](assets/comparison_2d.gif)

**Follow the pink agent from the upper right in the 12-agent run.** It reaches the lower-left goal with ORCA. With VO, it changes direction several times and misses the 20-second deadline. The final count is 11 of 12 for VO and 12 of 12 for ORCA.

![2D goal arrival, minimum clearance and CPU time per step for VO and ORCA](assets/agent_count_2d.png)

Across the five **20-agent** runs, 95 of 100 agents reached their goals with VO and all 100 did with ORCA. At least one pair overlapped in every VO run. All pairs maintained positive clearance with ORCA.

### 3D results

![VO and ORCA side by side in 3D as the agent count increases from 4 to 20](assets/comparison_3d.gif)

**Watch the minimum gap at 16 agents.** The paths look similar, but the smallest gap in this run is 0.011 m with VO and 0.020 m with ORCA. Agents whose paths appear to cross can be at different heights.

![3D goal arrival, minimum clearance and CPU time per step for VO and ORCA](assets/agent_count_3d.png)

Both methods reached every goal without overlap in all 3D runs. As the count rose from 4 to 20, mean minimum clearance fell from about 0.61 m to 0.02 m for both methods.

### What I learned

Goal arrival alone missed an important difference. In 2D with 16 agents, everyone reached their goals, yet agents overlapped in three of the five VO runs. Measuring clearance made those encounters visible. ORCA also used less CPU time per step at every tested count in both dimensions.

---

## 3. Presentation and project report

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

Start a fresh Python session with `python` in the same folder. Paste the block below and press Enter on a blank line. Each row reports the mean, minimum and maximum across five seeds for arrival rate (%), minimum gap (m) and CPU time per step (ms). CPU timings vary by machine.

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
    print(dim, n, method, "mean", values.mean(0), "min", values.min(0), "max", values.max(0))
```

</details>

Run the tests with `python -m unittest -v`.

---

## References

- Fiorini and Shiller (1998). [Motion Planning in Dynamic Environments Using Velocity Obstacles](https://doi.org/10.1177/027836499801700706)
- [Reciprocal n-body Collision Avoidance](https://gamma.cs.unc.edu/ORCA/publications/ORCA.pdf)
- [RVO2-3D documentation](https://gamma-web.iacs.umd.edu/RVO2/documentation/3d-1.0/) · [RVO2-3D source](https://github.com/snape/RVO2-3D)
