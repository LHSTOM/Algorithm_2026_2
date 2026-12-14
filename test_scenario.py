import unittest

import numpy as np

from arrival import GoalTracker
from main import run_simulation
from scenario import generate_scenario


class ScenarioTests(unittest.TestCase):
    def test_seed_reproducibility_and_random_state_isolation(self):
        """시드에 따른 시나리오 재현성과 전역 난수 상태 보존을 확인한다."""
        before = np.random.get_state()
        original = generate_scenario(42, 10)
        after = np.random.get_state()
        self.assertEqual(before[0], after[0])
        np.testing.assert_array_equal(before[1], after[1])
        self.assertEqual(before[2:], after[2:])
        repeated = generate_scenario(42, 10)
        changed = generate_scenario(43, 10)
        for first, second, other in zip(original, repeated, changed):
            np.testing.assert_array_equal(first, second)
            self.assertEqual(first.shape, (10, 3))
            self.assertEqual(first.dtype, np.float64)
            self.assertFalse(np.array_equal(first, other))
        repeated[0][:] = 99
        self.assertFalse(np.any(original[0] == 99))

    def test_generated_geometry_and_speed(self):
        """생성한 위치와 목표의 거리, 배치 범위, 초기 속력을 확인한다."""
        p, v, goals = generate_scenario(8, 30, radius=.2, clearance=.1,
                                        max_initial_speed=.7, min_goal_distance=3.)
        self.assertTrue(np.all(np.linalg.norm(v, axis=1) <= .7))
        self.assertTrue(np.all(np.linalg.norm(goals-p, axis=1) >= 3.))
        for points in (p, goals):
            self.assertTrue(np.all((points >= -4.8) & (points <= 4.8)))
            distances = np.linalg.norm(points[:, None] - points[None, :], axis=2)
            np.fill_diagonal(distances, np.inf)
            self.assertGreaterEqual(distances.min(), .5)

    def test_algorithms_receive_same_unchanged_scenario(self):
        """두 알고리즘이 같은 초기 조건을 사용하고 입력을 보존하는지 확인한다."""
        arrays = generate_scenario(42, 5)
        backup = tuple(x.copy() for x in arrays)
        for algorithm in ("vo", "orca"):
            result, _ = run_simulation(algorithm, positions=arrays[0],
                                        velocities=arrays[1], goals=arrays[2], steps=5)
            np.testing.assert_array_equal(result.positions[0], backup[0])
            for current, original in zip(arrays, backup):
                np.testing.assert_array_equal(current, original)
        for current, original in zip(generate_scenario(42, 5), backup):
            np.testing.assert_array_equal(current, original)

    def test_invalid_or_crowded_inputs_fail_explicitly(self):
        """잘못된 입력이나 배치 공간 부족 시 오류가 발생하는지 확인한다."""
        for seed, count in ((-1, 3), (0, 0), (True, 3), (2.5, 3)):
            with self.assertRaises(ValueError):
                generate_scenario(seed, count)
        with self.assertRaises(ValueError):
            generate_scenario(0, 10, dimensions=2, bounds=(0, 1, 0, 1), radius=.4,
                              min_goal_distance=0, max_attempts=20)
        self.assertEqual(generate_scenario(0, 1)[0].shape, (1, 3))
        self.assertEqual(generate_scenario(0, 1, dimensions=2)[0].shape, (1, 2))


class ArrivalTests(unittest.TestCase):
    def test_first_visits_are_not_simultaneous_completion(self):
        """개별 최초 도착 시각과 모두가 목표에 있는 시각을 확인한다."""
        tracker = GoalTracker([[0., 0.], [2., 0.]])
        tracker.update([[0., 0.], [3., 0.]], 1.)
        tracker.update([[1., 0.], [2., 0.]], 2.)
        np.testing.assert_array_equal(tracker.first_arrival_times, [1., 2.])
        self.assertIsNone(tracker.all_arrival_time)
        tracker.update([[0., 0.], [2., 0.]], 3.)
        self.assertEqual(tracker.all_arrival_time, 3.)
        np.testing.assert_array_equal(tracker.first_arrival_times, [1., 2.])

    def test_time_zero_arrival_and_early_stop(self):
        """시작 시점 도착과 목표 도착 후 조기 종료를 확인한다."""
        result, info = run_simulation("orca", positions=[[0., 0.]],
                                      velocities=[[0., 0.]], goals=[[0., 0.]], steps=20)
        self.assertEqual(len(result.times), 1)
        self.assertEqual(info["all_arrival_time"], 0.)
        result, info = run_simulation("constant", positions=[[0., 0.]],
                                      velocities=[[1., 0.]], goals=[[1., 0.]], dt=.25, steps=20)
        self.assertEqual(info["all_arrival_time"], 1.)
        self.assertEqual(result.times[-1], 1.)
        self.assertEqual(info["first_arrival_times"][0], 1.)

    def test_timeout_and_keep_running(self):
        """시간 초과와 목표에 도착한 뒤에도 계속 실행하는 옵션을 확인한다."""
        result, info = run_simulation("constant", positions=[[0., 0.]],
                                      velocities=[[0., 0.]], goals=[[1., 0.]], dt=.25, steps=20)
        self.assertIsNone(info["all_arrival_time"])
        self.assertTrue(np.isnan(info["first_arrival_times"][0]))
        self.assertEqual(result.times[-1], 5.)
        result, info = run_simulation("constant", positions=[[0., 0.]],
                                      velocities=[[1., 0.]], goals=[[1., 0.]], dt=.25,
                                      steps=20, stop_on_all_arrived=False)
        self.assertEqual(info["all_arrival_time"], 1.)
        self.assertFalse(info["at_goal"][0])
        self.assertEqual(result.times[-1], 5.)


if __name__ == "__main__":
    unittest.main()
