import numpy as np

from avoidance_common import EPS, validate_state


def _cross(a, b):
    """두 2D 벡터의 외적 값을 구한다."""
    return a[0] * b[1] - a[1] * b[0]


def _perpendicular(unit):
    """3D 단위 벡터에 수직인 단위 벡터를 구한다."""
    axis = np.eye(3)[int(np.argmin(np.abs(unit)))]
    tangent = np.cross(unit, axis)
    return tangent / np.linalg.norm(tangent)


def _pair_constraint_3d(p, relative_velocity, own_velocity, radius, horizon,
                        dt, own_id, other_id):
    """3D 에이전트 쌍의 ORCA 허용 반공간을 구한다."""
    distance_sq = float(p @ p)
    if distance_sq > radius * radius:
        w = relative_velocity - p / horizon
        dot = float(w @ p)
        w_sq = float(w @ w)
        if dot < 0 and dot*dot > radius*radius*w_sq:
            length = np.sqrt(w_sq)
            normal = w / length
            correction = (radius / horizon - length) * normal
        else:
            distance = np.sqrt(distance_sq)
            axis = p / distance
            lateral = relative_velocity - (relative_velocity @ axis) * axis
            lateral_length = np.linalg.norm(lateral)
            side = lateral / lateral_length if lateral_length > EPS else _perpendicular(axis)
            sine = radius / distance
            cosine = np.sqrt(max(0.0, 1.0 - sine*sine))
            normal = -sine * axis + cosine * side
            correction = -(relative_velocity @ normal) * normal
    else:
        w = relative_velocity - p / dt
        length = np.linalg.norm(w)
        if length > EPS:
            normal = w / length
        elif distance_sq > EPS:
            normal = -p / np.sqrt(distance_sq)
        else:
            normal = np.array([1.0 if own_id < other_id else -1.0, 0.0, 0.0])
        correction = (radius / dt - length) * normal
    point = own_velocity + 0.5 * correction
    return normal, float(normal @ point)


def _pair_constraint(relative_position, relative_velocity, own_velocity,
                     combined_radius, horizon, dt, own_id, other_id):
    """에이전트 쌍의 ORCA 반공간을 정의하는 법선과 경계값을 구한다."""
    if len(relative_position) == 3:
        return _pair_constraint_3d(relative_position, relative_velocity, own_velocity,
                                   combined_radius, horizon, dt, own_id, other_id)
    p, w_rel = relative_position, relative_velocity
    distance_sq = float(p @ p)
    radius = combined_radius
    if distance_sq > radius * radius:
        cap_vector = w_rel - p / horizon
        dot = float(cap_vector @ p)
        cap_length_sq = float(cap_vector @ cap_vector)
        if dot < 0 and dot * dot > radius * radius * cap_length_sq:
            length = np.sqrt(cap_length_sq)
            normal = cap_vector / length
            correction = (radius / horizon - length) * normal
        else:
            leg = np.sqrt(max(0.0, distance_sq - radius * radius))
            x, y = p
            if _cross(p, cap_vector) > 0:
                direction = np.array([x*leg - y*radius, x*radius + y*leg]) / distance_sq
            else:
                direction = -np.array([x*leg + y*radius, -x*radius + y*leg]) / distance_sq
            normal = np.array([-direction[1], direction[0]])
            correction = (w_rel @ direction) * direction - w_rel
    else:
        cap_vector = w_rel - p / dt
        length = np.linalg.norm(cap_vector)
        if length > EPS:
            normal = cap_vector / length
        elif distance_sq > EPS:
            normal = -p / np.sqrt(distance_sq)
        else:
            normal = np.array([1.0 if own_id < other_id else -1.0, 0.0])
        correction = (radius / dt - length) * normal
    point = own_velocity + 0.5 * correction
    return normal, float(normal @ point)


def _project_velocity_2d(preferred, normals, offsets, max_speed):
    """2D 허용 영역에서 목표 속도에 가장 가까운 속도를 구한다."""
    length = np.linalg.norm(preferred)
    result = preferred * min(1.0, max_speed / max(length, EPS))
    for k, (normal, offset) in enumerate(zip(normals, offsets)):
        if normal @ result >= offset - 1e-10:
            continue
        discriminant = max_speed**2 - offset**2
        if discriminant < -1e-10:
            return None
        tangent = np.array([-normal[1], normal[0]])
        point = offset * normal
        extent = np.sqrt(max(0.0, discriminant))
        low, high = -extent, extent
        for previous, previous_offset in zip(normals[:k], offsets[:k]):
            coefficient = float(previous @ tangent)
            rhs = float(previous_offset - previous @ point)
            if abs(coefficient) < EPS:
                if rhs > 1e-10:
                    return None
            elif coefficient > 0:
                low = max(low, rhs / coefficient)
            else:
                high = min(high, rhs / coefficient)
            if low > high + 1e-10:
                return None
        parameter = np.clip(tangent @ (preferred - point), low, max(low, high))
        result = point + parameter * tangent
    return result


def _project_velocity(preferred, normals, offsets, max_speed):
    """목표 속도를 회피 제약과 속력 제한이 만드는 허용 영역에 투영한다."""
    if len(preferred) == 2:
        return _project_velocity_2d(preferred, normals, offsets, max_speed)
    length = np.linalg.norm(preferred)
    result = preferred * min(1.0, max_speed / max(length, EPS))
    for k, (normal, offset) in enumerate(zip(normals, offsets)):
        if normal @ result >= offset - 1e-10:
            continue
        discriminant = max_speed**2 - offset**2
        if discriminant < -1e-10:
            return None
        point = offset * normal
        tangent = _perpendicular(normal)
        basis = np.column_stack((tangent, np.cross(normal, tangent)))
        projected_normals = normals[:k] @ basis
        projected_offsets = offsets[:k] - normals[:k] @ point
        lengths = np.linalg.norm(projected_normals, axis=1)
        active = lengths > EPS
        if np.any(projected_offsets[~active] > 1e-10):
            return None
        reduced = _project_velocity_2d(
            basis.T @ (preferred - point),
            projected_normals[active] / lengths[active, None],
            projected_offsets[active] / lengths[active],
            np.sqrt(max(0.0, discriminant)))
        if reduced is None:
            return None
        result = point + basis @ reduced
    return result


def _solve(preferred, normals, offsets, speed):
    """제약을 만족하는 속도를 구하고 해가 없으면 제약을 완화한다."""
    candidate = _project_velocity(preferred, normals, offsets, speed)
    if candidate is not None:
        return candidate, 0.0
    low, high = 0.0, max(0.0, float(np.max(offsets))) + 1e-8
    candidate = _project_velocity(preferred, normals, offsets - high, speed)
    for _ in range(40):
        middle = 0.5 * (low + high)
        trial = _project_velocity(preferred, normals, offsets - middle, speed)
        if trial is None:
            low = middle
        else:
            high, candidate = middle, trial
    return candidate, high


def compute_orca_velocities(positions, velocities, preferred_velocities,
                            radii=0.3, max_speed=1.0, time_horizon=2.0, dt=0.1,
                            safety_margin=0.02, return_info=False):
    """ORCA 제약을 이용해 각 에이전트의 다음 속도를 계산한다."""
    p, v, pref, r, speeds, tau, dt, margin = validate_state(
        positions, velocities, preferred_velocities, radii, max_speed,
        time_horizon, dt, safety_margin)
    out = np.empty_like(p)
    relaxation = np.zeros(len(p), dtype=np.float64)
    for i in range(len(p)):
        constraints = [
            _pair_constraint(p[j] - p[i], v[i] - v[j], v[i],
                             r[i] + r[j] + margin, tau, dt, i, j)
            for j in range(len(p)) if i != j
        ]
        normals = np.array([c[0] for c in constraints], dtype=np.float64).reshape(-1, p.shape[1])
        offsets = np.array([c[1] for c in constraints], dtype=np.float64)
        out[i], relaxation[i] = _solve(pref[i], normals, offsets, speeds[i])
    info = {"feasible": relaxation == 0.0, "relaxation": relaxation}
    return (out, info) if return_info else out
