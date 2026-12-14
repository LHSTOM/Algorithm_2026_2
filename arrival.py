import numpy as np

from dynamics import _vectors


class GoalTracker:
    def __init__(self, goals, tolerance=0.05):
        """목표 위치와 도착 허용 거리를 설정한다."""
        self.goals = _vectors(goals, "goals").copy()
        value = np.asarray(tolerance)
        if value.ndim != 0 or value.dtype.kind not in "iuf" or not np.isfinite(value) or value <= 0:
            raise ValueError("goal_tolerance must be a finite positive scalar.")
        self.tolerance = float(value)
        self.first_arrival_times = np.full(len(self.goals), np.nan, dtype=np.float64)
        self.all_arrival_time = None
        self.at_goal = np.zeros(len(self.goals), dtype=bool)
        self._last_time = -np.inf

    def update(self, positions, time):
        """현재 도착 여부와 개별·동시 최초 도착 시각을 기록한다."""
        positions = _vectors(positions, "positions")
        if positions.shape != self.goals.shape:
            raise ValueError("positions and goals must have matching shapes.")
        raw_time = np.asarray(time)
        if raw_time.ndim != 0 or raw_time.dtype.kind not in "iuf":
            raise ValueError("time must be a finite non-negative scalar.")
        time = float(raw_time)
        if not np.isfinite(time) or time < 0 or time < self._last_time:
            raise ValueError("time must be finite, non-negative, and non-decreasing.")
        self._last_time = time
        self.at_goal = np.linalg.norm(positions - self.goals, axis=1) <= self.tolerance
        first = self.at_goal & np.isnan(self.first_arrival_times)
        self.first_arrival_times[first] = time
        if self.all_arrival_time is None and self.at_goal.all():
            self.all_arrival_time = time
        return self.at_goal.copy()
