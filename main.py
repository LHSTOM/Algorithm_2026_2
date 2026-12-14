import argparse
from pathlib import Path

import numpy as np

from avoidance_common import preferred_velocities
from arrival import GoalTracker
from dynamics import _vectors
from metrics import minimum_clearance
from orca import compute_orca_velocities
from simulation import Simulation
from scenario import generate_scenario
from vo import compute_vo_velocities


def run_simulation(algorithm="orca", *, positions,
                   velocities, goals, dt=0.1,
                   steps=200, radii=0.3, max_speed=1.0, preferred_speed=0.85,
                   time_horizon=2.0, safety_margin=0.02, goal_tolerance=0.05,
                   stop_on_all_arrived=True):
    """선택한 알고리즘으로 이동을 시뮬레이션하고 궤적과 도착 정보를 반환한다."""
    if algorithm not in ("constant", "vo", "orca"):
        raise ValueError("algorithm must be constant, vo or orca.")
    if not isinstance(steps, (int, np.integer)) or isinstance(steps, bool) or steps < 0:
        raise ValueError("steps must be a non-negative integer.")
    sim = Simulation(positions, dt=dt)
    current_velocities = _vectors(velocities, "velocities").copy()
    tracker = GoalTracker(goals, goal_tolerance)
    if current_velocities.shape != sim.positions.shape:
        raise ValueError("positions and velocities must have matching shapes.")
    tracker.update(sim.positions, sim.time)
    infeasible_agent_steps = 0
    maximum_relaxation = 0.0
    for _ in range(steps):
        if stop_on_all_arrived and tracker.all_arrival_time is not None:
            break
        current_positions = sim.positions
        preferred = preferred_velocities(current_positions, tracker.goals, preferred_speed, sim.dt)

        if algorithm == "vo":
            new_velocities, info = compute_vo_velocities(
                current_positions, current_velocities, preferred,
                radii=radii, max_speed=max_speed, time_horizon=time_horizon,
                dt=sim.dt, safety_margin=safety_margin, return_info=True)
        elif algorithm == "orca":
            new_velocities, info = compute_orca_velocities(
                current_positions, current_velocities, preferred,
                radii=radii, max_speed=max_speed, time_horizon=time_horizon,
                dt=sim.dt, safety_margin=safety_margin, return_info=True)
            maximum_relaxation = max(maximum_relaxation, float(info["relaxation"].max()))
        else:
            new_velocities = current_velocities.copy()
            info = {"feasible": np.ones(len(current_positions), dtype=bool)}
        infeasible_agent_steps += int(np.count_nonzero(~info["feasible"]))

        sim.step(new_velocities)
        current_velocities = new_velocities.copy()
        tracker.update(sim.positions, sim.time)
    return sim.result(), {
        "infeasible_agent_steps": infeasible_agent_steps,
        "maximum_relaxation": maximum_relaxation,
        "first_arrival_times": tracker.first_arrival_times.copy(),
        "all_arrival_time": tracker.all_arrival_time,
        "at_goal": tracker.at_goal.copy(),
    }


def main():
    """명령줄 설정으로 시뮬레이션을 실행하고 결과를 출력한다."""
    parser = argparse.ArgumentParser(description="2D/3D sandbox: main -> VO/ORCA -> new velocity -> step")
    parser.add_argument("--algorithm", choices=("constant", "vo", "orca"), default="orca")
    parser.add_argument("--dimensions", type=int, choices=(2, 3), default=3)
    parser.add_argument("--seed", type=int, default=42, help="scenario seed, non-negative integer")
    parser.add_argument("--agents", "--agent-number", dest="agents", type=int, default=10)
    parser.add_argument("--bounds", type=float, nargs="+", metavar="LIMIT",
                        help="xmin xmax ymin ymax [zmin zmax]; default -5 5 per axis")
    parser.add_argument("--initial-max-speed", type=float, default=0.8, help="initial random speed limit [m/s]")
    parser.add_argument("--initial-clearance", type=float, default=0.05, help="start/start and goal/goal clearance [m]")
    parser.add_argument("--min-goal-distance", type=float, default=2.0, help="minimum start-to-own-goal distance [m]")
    parser.add_argument("--goal-tolerance", type=float, default=0.05, help="arrival distance threshold [m]")
    parser.add_argument("--keep-running", action="store_true", help="run all steps even after everyone arrives")
    parser.add_argument("--dt", type=float, default=0.1, help="simulation time step [s]")
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--radius", type=float, default=0.3, help="agent radius [m]")
    parser.add_argument("--max-speed", type=float, default=1.0, help="speed limit [m/s]")
    parser.add_argument("--preferred-speed", type=float, default=0.85, help="goal-directed speed [m/s]")
    parser.add_argument("--horizon", type=float, default=2.0, help="prediction horizon [s]")
    parser.add_argument("--margin", type=float, default=0.02, help="extra pairwise clearance [m]")
    parser.add_argument("--no-show", action="store_true")
    parser.add_argument("--snapshot", type=Path)
    parser.add_argument("--gif", type=Path)
    parser.add_argument("--data", type=Path)
    args = parser.parse_args()
    if args.bounds is None:
        args.bounds = (-5.0, 5.0) * args.dimensions
    if args.steps < 0 or not np.isfinite(args.dt) or args.dt <= 0:
        parser.error("steps must be non-negative; dt must be finite and positive.")
    if not np.isfinite(args.radius) or args.radius <= 0:
        parser.error("radius must be finite and positive.")
    try:
        positions, velocities, goals = generate_scenario(
            seed=args.seed, agent_number=args.agents, bounds=args.bounds,
            dimensions=args.dimensions,
            radius=args.radius, max_initial_speed=args.initial_max_speed,
            clearance=args.initial_clearance, min_goal_distance=args.min_goal_distance)
        result, info = run_simulation(
            args.algorithm, positions=positions, velocities=velocities, goals=goals,
            dt=args.dt, steps=args.steps, radii=args.radius,
            max_speed=args.max_speed, preferred_speed=args.preferred_speed,
            time_horizon=args.horizon, safety_margin=args.margin,
            goal_tolerance=args.goal_tolerance, stop_on_all_arrived=not args.keep_running)
    except ValueError as error:
        parser.error(str(error))
    reached = info["at_goal"]
    clearance = minimum_clearance(result, args.radius)
    print(f"Algorithm: {args.algorithm.upper()} | t: {result.times[-1]:.2f} s")
    print(f"Scenario seed: {args.seed} | agents: {args.agents} | dimensions: {args.dimensions}")
    print(f"At goal (<= {args.goal_tolerance:g} m): {reached.sum()}/{len(reached)}")
    for agent_id, time in enumerate(info["first_arrival_times"]):
        status = "not reached" if np.isnan(time) else f"{time:.2f} s"
        print(f"Agent {agent_id} first arrival: {status}")
    if info["all_arrival_time"] is None:
        print(f"All agents at goals: not achieved within {result.times[-1]:.2f} s")
    else:
        print(f"All agents at goals: {info['all_arrival_time']:.2f} s")
    print(f"Minimum surface clearance (including between frames): {clearance:.6f} m")
    print(f"Agent-steps requiring fallback: {info['infeasible_agent_steps']}")
    if info["maximum_relaxation"] > 0:
        print(f"Maximum ORCA constraint relaxation: {info['maximum_relaxation']:.6f} m/s")
    if args.data:
        result.save(
            args.data, initial_positions=positions, initial_velocities=velocities, goals=goals,
            seed=str(args.seed), agent_number=args.agents, algorithm=args.algorithm,
            scenario_version=2, dimensions=args.dimensions, numpy_version=np.__version__,
            bounds=args.bounds, radius=args.radius, initial_max_speed=args.initial_max_speed,
            initial_clearance=args.initial_clearance, min_goal_distance=args.min_goal_distance,
            goal_tolerance=args.goal_tolerance, dt=args.dt, max_steps=args.steps,
            max_speed=args.max_speed, preferred_speed=args.preferred_speed,
            time_horizon=args.horizon, safety_margin=args.margin,
            stop_on_all_arrived=not args.keep_running,
            first_arrival_times=info["first_arrival_times"],
            all_arrival_time=np.nan if info["all_arrival_time"] is None else info["all_arrival_time"],
            at_goal=info["at_goal"], minimum_clearance=clearance,
            infeasible_agent_steps=info["infeasible_agent_steps"],
            maximum_relaxation=info["maximum_relaxation"])
    if args.no_show and not (args.snapshot or args.gif):
        return
    import matplotlib
    if args.no_show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from visualization import animate, plot_snapshot, save_gif
    title = f"{args.dimensions}D Motion Sandbox - {args.algorithm.upper()}"
    if args.snapshot:
        args.snapshot.parent.mkdir(parents=True, exist_ok=True)
        fig = plot_snapshot(result, radius=args.radius, goals=goals, title=title)
        fig.savefig(args.snapshot, dpi=150)
        plt.close(fig)
    if args.gif or not args.no_show:
        fig, animation = animate(result, radius=args.radius, goals=goals, title=title)
        if args.gif:
            args.gif.parent.mkdir(parents=True, exist_ok=True)
            save_gif(animation, args.gif, args.dt)
        if not args.no_show:
            plt.show()
        plt.close(fig)


if __name__ == "__main__":
    main()
