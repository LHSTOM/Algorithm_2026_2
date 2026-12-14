import numpy as np

from dynamics import _time_step, _vectors

EPS = 1e-10


def agent_values(value, n, name, *, positive=False):
    """입력값을 에이전트별 배열로 변환하고 검사한다."""
    raw = np.asarray(value)
    if raw.dtype.kind not in "iuf":
        raise ValueError(f"{name} must contain real numbers.")
    values = np.asarray(value, dtype=np.float64)
    if values.ndim == 0:
        values = np.full(n, float(values))
    if values.shape != (n,) or not np.isfinite(values).all():
        raise ValueError(f"{name} must be a finite scalar or shape (N,).")
    if np.any(values <= 0 if positive else values < 0):
        raise ValueError(f"{name} must be {'positive' if positive else 'non-negative'}.")
    return values


def validate_state(positions, velocities, preferred, radii, max_speed,
                   time_horizon, dt, safety_margin):
    """회피 계산에 필요한 상태 배열과 설정값을 검사한다."""
    p = _vectors(positions, "positions")
    v = _vectors(velocities, "velocities")
    pref = _vectors(preferred, "preferred_velocities")
    if p.shape != v.shape or p.shape != pref.shape:
        raise ValueError("positions, velocities, preferred_velocities must match (N, D), D=2 or 3.")
    radii = agent_values(radii, len(p), "radii", positive=True)
    speeds = agent_values(max_speed, len(p), "max_speed", positive=True)
    dt, horizon = _time_step(dt), _time_step(time_horizon)
    if horizon < dt:
        raise ValueError("time_horizon must be at least dt.")
    margin = agent_values(safety_margin, 1, "safety_margin")[0]
    return p, v, pref, radii, speeds, horizon, dt, margin


def limit_speed(velocities, max_speed):
    """각 속도 벡터의 크기를 최대 속력 이하로 줄입니다."""
    v = _vectors(velocities, "velocities")
    speeds = agent_values(max_speed, len(v), "max_speed")
    lengths = np.linalg.norm(v, axis=1)
    scale = np.minimum(1.0, speeds / np.maximum(lengths, EPS))
    return v * scale[:, None]


def preferred_velocities(positions, goals, preferred_speed, dt):
    """한 스텝에 목표를 지나치지 않는 목표 방향 속도를 계산한다."""
    p, g = _vectors(positions, "positions"), _vectors(goals, "goals")
    if p.shape != g.shape:
        raise ValueError("positions and goals must have matching shapes.")
    return limit_speed((g - p) / _time_step(dt), preferred_speed)
