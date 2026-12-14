from dataclasses import dataclass
from pathlib import Path

import numpy as np

from dynamics import _time_step, _vectors, advance_positions


@dataclass
class SimulationResult:
    times: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray

    def save(self, path, **extra_arrays):
        """궤적과 추가 데이터를 NPZ 파일에 저장한다."""
        path = Path(path)
        if path.suffix.lower() != ".npz":
            raise ValueError("The result path must end with .npz.")
        if {"times", "positions", "velocities"}.intersection(extra_arrays):
            raise ValueError("extra_arrays must not replace the trajectory fields.")
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            path, times=self.times, positions=self.positions,
            velocities=self.velocities, **extra_arrays,
        )


class Simulation:
    def __init__(self, initial_positions, dt=0.1):
        """초기 위치와 시간 간격으로 시뮬레이션을 설정한다."""
        self._positions = _vectors(initial_positions, "initial_positions").copy()
        self._dt = _time_step(dt)
        self._position_history = [self._positions.copy()]
        self._velocity_history = []

    @property
    def positions(self):
        """현재 위치의 복사본을 반환한다."""
        return self._positions.copy()

    @property
    def dt(self):
        """한 단계의 시간 간격을 반환한다."""
        return self._dt

    @property
    def time(self):
        """현재까지 진행된 시간을 반환한다."""
        return len(self._velocity_history) * self._dt

    def step(self, velocities):
        """입력 속도로 모든 에이전트를 한 단계 이동한다."""
        velocities = _vectors(velocities, "velocities").copy()
        next_positions = advance_positions(self._positions, velocities, self._dt)
        self._positions = next_positions
        self._velocity_history.append(velocities)
        self._position_history.append(next_positions.copy())
        return self.positions

    def result(self):
        """초기 상태부터 현재까지의 궤적을 반환한다."""
        steps = len(self._velocity_history)
        n_agents = len(self._positions)
        velocities = (
            np.stack(self._velocity_history)
            if steps else np.empty((0, n_agents, self._positions.shape[1]), dtype=np.float64)
        )
        return SimulationResult(
            times=np.arange(steps + 1, dtype=np.float64) * self._dt,
            positions=np.stack(self._position_history),
            velocities=velocities,
        )
