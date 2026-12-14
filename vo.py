import numpy as np

from avoidance_common import EPS, limit_speed, validate_state


def _sphere_directions(count):
    """피보나치 구면과 좌표축에서 3D 방향 후보를 생성한다."""
    index = np.arange(count, dtype=float)
    z = 1.0 - 2.0 * (index + 0.5) / count
    azimuth = index * np.pi * (3.0 - np.sqrt(5.0))
    horizontal = np.sqrt(np.maximum(0.0, 1.0 - z*z))
    sphere = np.column_stack((horizontal*np.cos(azimuth), horizontal*np.sin(azimuth), z))
    return np.vstack((sphere, np.eye(3), -np.eye(3)))


def compute_vo_velocities(positions, velocities, preferred_velocities,
                          radii=0.3, max_speed=1.0, time_horizon=2.0, dt=0.1,
                          safety_margin=0.02, angle_samples=180,
                          speed_samples=8, return_info=False):
    """각 에이전트의 속도 후보를 VO로 검사해 다음 속도를 선택한다."""
    p, v, pref, r, speeds, tau, dt, margin = validate_state(
        positions, velocities, preferred_velocities, radii, max_speed,
        time_horizon, dt, safety_margin)
    for count, name in ((angle_samples, "angle_samples"), (speed_samples, "speed_samples")):
        if not isinstance(count, (int, np.integer)) or isinstance(count, bool) or count < 1:
            raise ValueError(f"{name} must be a positive integer.")
    preferred = limit_speed(pref, speeds)
    current = limit_speed(v, speeds)
    out = np.empty_like(p)
    feasible = np.ones(len(p), dtype=bool)
    dimensions = p.shape[1]
    sphere_directions = _sphere_directions(angle_samples) if dimensions == 3 else None
    for i in range(len(p)):
        if dimensions == 2:
            heading = np.arctan2(preferred[i, 1], preferred[i, 0])
            angles = heading + 2 * np.pi * np.arange(angle_samples) / angle_samples
            directions = np.column_stack((np.cos(angles), np.sin(angles)))
        else:
            directions = sphere_directions
        magnitudes = np.linspace(speeds[i] / speed_samples, speeds[i], speed_samples)
        grid = (magnitudes[:, None, None] * directions[None, :, :]).reshape(-1, dimensions)
        candidates = np.vstack((preferred[i], current[i], np.zeros(dimensions), grid))
        allowed = np.ones(len(candidates), dtype=bool)
        earliest_contact = np.full(len(candidates), np.inf)
        for j in range(len(p)):
            if i == j:
                continue
            relative_position = p[j] - p[i]
            relative_velocity = candidates - v[j]
            radius = r[i] + r[j] + margin
            a = np.einsum("ij,ij->i", relative_velocity, relative_velocity)
            b = relative_velocity @ relative_position
            c = np.dot(relative_position, relative_position) - radius**2
            closest_time = np.clip(b / np.maximum(a, EPS), 0.0, tau)
            separation = relative_position - closest_time[:, None] * relative_velocity
            distance = np.linalg.norm(separation, axis=1)
            allowed &= distance >= radius - 1e-9
            discriminant = b*b - a*c
            contact = np.full(len(candidates), np.inf)
            if c < 0:
                contact[:] = 0.0
            else:
                mask = (a > EPS) & (b > 0) & (discriminant >= 0)
                contact[mask] = (b[mask] - np.sqrt(discriminant[mask])) / a[mask]
            earliest_contact = np.minimum(earliest_contact, contact)
        cost = np.sum((candidates - preferred[i])**2, axis=1)
        if allowed.any():
            costs = np.where(allowed, cost, np.inf)
            selected = np.flatnonzero(costs <= costs.min() + 1e-12)[0]
        else:
            feasible[i] = False
            if earliest_contact.max() <= EPS:
                end_clearance = np.full(len(candidates), np.inf)
                for j in range(len(p)):
                    if i != j:
                        delta = p[j] - p[i] - (candidates - v[j]) * dt
                        end_clearance = np.minimum(
                            end_clearance, np.linalg.norm(delta, axis=1) - r[i] - r[j] - margin)
                score = end_clearance
            else:
                score = earliest_contact
            best = np.flatnonzero(score >= score.max() - 1e-12)
            selected = best[np.argmin(cost[best])]
        out[i] = candidates[selected]
    info = {"feasible": feasible}
    return (out, info) if return_info else out
