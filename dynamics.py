import numpy as np


def _vectors(value, name):
    """2D 또는 3D 벡터 배열을 검사한다."""
    array = np.asarray(value)
    if array.dtype.kind not in "iuf":
        raise ValueError(f"{name} must contain real numbers.")
    array = np.asarray(array, dtype=np.float64)
    if array.ndim != 2 or array.shape[1] not in (2, 3) or len(array) == 0:
        raise ValueError(f"{name} must have shape (N, 2) or (N, 3), with N >= 1.")
    if not np.isfinite(array).all():
        raise ValueError(f"{name} must contain only finite values.")
    return array


def _time_step(dt):
    """시간 간격이 유한한 양수인지 검사한다."""
    array = np.asarray(dt)
    if array.ndim != 0 or array.dtype.kind not in "iuf":
        raise ValueError("dt must be a positive real scalar in seconds.")
    value = float(array)
    if not np.isfinite(value) or value <= 0:
        raise ValueError("dt must be finite and greater than zero.")
    return value


def advance_positions(positions, velocities, dt):
    """현재 위치에 속도와 시간 간격을 곱한 이동량을 더한다."""
    positions = _vectors(positions, "positions")
    velocities = _vectors(velocities, "velocities")
    if positions.shape != velocities.shape:
        raise ValueError("positions and velocities must have the same shape.")
    dt = _time_step(dt)
    with np.errstate(over="raise", invalid="raise"):
        return positions + velocities * dt
