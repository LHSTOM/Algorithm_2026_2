import numpy as np


def generate_scenario(seed, agent_number, *, dimensions=3, bounds=None,
                      radius=0.3, max_initial_speed=1.0, clearance=0.05,
                      min_goal_distance=2.0, max_attempts=10000):
    """시드로 초기 위치, 속도, 목표를 생성한다."""
    for value, name, minimum in ((seed, "seed", 0), (agent_number, "agent_number", 1),
                                  (max_attempts, "max_attempts", 1)):
        if isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value < minimum:
            raise ValueError(f"{name} must be an integer >= {minimum}.")
    if isinstance(dimensions, bool) or not isinstance(dimensions, (int, np.integer)) or dimensions not in (2, 3):
        raise ValueError("dimensions must be 2 or 3.")
    region = np.asarray((-5.0, 5.0) * dimensions if bounds is None else bounds, dtype=np.float64)
    if region.shape != (2 * dimensions,) or not np.isfinite(region).all():
        raise ValueError(f"bounds must contain {2 * dimensions} finite axis limits.")
    parameters = {}
    for value, name in ((radius, "radius"), (max_initial_speed, "max_initial_speed"),
                        (clearance, "clearance"), (min_goal_distance, "min_goal_distance")):
        a = np.asarray(value)
        if a.ndim != 0 or a.dtype.kind not in "iuf" or not np.isfinite(a) or a < 0:
            raise ValueError(f"{name} must be a finite non-negative real scalar.")
        parameters[name] = float(a)
    radius = parameters["radius"]
    if radius <= 0:
        raise ValueError("radius must be positive.")
    low = region[::2] + radius
    high = region[1::2] - radius
    if np.any(high <= low):
        raise ValueError("Every axis span must be greater than 2*radius.")
    if parameters["min_goal_distance"] > np.linalg.norm(high - low):
        raise ValueError("min_goal_distance exceeds the diagonal of the usable region.")
    min_separation = 2 * radius + parameters["clearance"]
    rng = np.random.Generator(np.random.PCG64(int(seed)))

    def sample_points(starts=None):
        """거리 조건을 만족하는 시작점 또는 목표점을 뽑는다."""
        points = np.empty((agent_number, dimensions), dtype=np.float64)
        for i in range(agent_number):
            for _ in range(max_attempts):
                candidate = rng.uniform(low, high)
                if i and np.any(np.linalg.norm(points[:i] - candidate, axis=1) < min_separation):
                    continue
                if starts is not None and np.linalg.norm(candidate - starts[i]) < parameters["min_goal_distance"]:
                    continue
                points[i] = candidate
                break
            else:
                kind = "initial positions" if starts is None else "goals"
                raise ValueError(
                    f"Could not place {kind} for agent {i} after {max_attempts} attempts. "
                    "Increase bounds/max_attempts, reduce agent_number/radius/clearance, "
                    "or reduce min_goal_distance. No overlapping fallback is used.")
        return points

    initial_positions = sample_points()
    goals = sample_points(initial_positions)
    headings = rng.uniform(0.0, 2 * np.pi, agent_number)
    if dimensions == 2:
        directions = np.column_stack((np.cos(headings), np.sin(headings)))
    else:
        z = rng.uniform(-1.0, 1.0, agent_number)
        horizontal = np.sqrt(np.maximum(0.0, 1.0 - z*z))
        directions = np.column_stack((horizontal*np.cos(headings), horizontal*np.sin(headings), z))
    speeds = rng.uniform(0.0, parameters["max_initial_speed"], agent_number)
    initial_velocities = speeds[:, None] * directions
    return initial_positions, initial_velocities, goals
