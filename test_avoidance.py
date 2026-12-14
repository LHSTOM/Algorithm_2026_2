import unittest

import numpy as np

from main import run_simulation
from metrics import minimum_clearance
from orca import _project_velocity, compute_orca_velocities
from simulation import Simulation
from vo import compute_vo_velocities


class AvoidanceTests(unittest.TestCase):
    def test_one_agent_speed_limit_and_input_unchanged(self):
        """단일 에이전트의 속력 제한과 입력값 보존을 확인한다."""
        p, v, preferred = np.array([[1., 2.]]), np.zeros((1, 2)), np.array([[3., 4.]])
        for algorithm in (compute_vo_velocities, compute_orca_velocities):
            out = algorithm(p, v, preferred, max_speed=2.)
            np.testing.assert_allclose(out, [[1.2, 1.6]])
            self.assertEqual(out.dtype, np.float64)
            np.testing.assert_array_equal(p, [[1., 2.]])
            np.testing.assert_array_equal(v, [[0., 0.]])
            np.testing.assert_array_equal(preferred, [[3., 4.]])

    def test_vo_rejects_collision_course_against_fixed_obstacle_velocity(self):
        """VO가 고정 속도 장애물과의 충돌 경로를 피하는지 확인한다."""
        p = np.array([[-2., 0.], [0., 0.]])
        v = np.zeros((2, 2))
        pref = np.array([[1., 0.], [0., 0.]])
        out, info = compute_vo_velocities(p, v, pref, radii=.3,
                                          time_horizon=3., return_info=True)
        self.assertTrue(info["feasible"][0])
        self.assertGreater(np.linalg.norm(out[0] - pref[0]), .01)
        delta = p[1] - p[0]
        relative = out[0] - v[1]
        t = np.clip(delta @ relative / max(relative @ relative, 1e-15), 0, 3.)
        self.assertGreaterEqual(np.linalg.norm(delta - t*relative), .62 - 1e-8)

    def test_orca_joint_predictions_are_safe_for_random_pairs(self):
        """무작위 2D 쌍에 적용한 ORCA 속력 제한과 안전 거리를 확인한다."""
        rng = np.random.default_rng(42)
        checked = 0
        for _ in range(200):
            angle = rng.uniform(0, 2*np.pi)
            distance = rng.uniform(.8, 5.)
            p = np.array([[0., 0.], [np.cos(angle), np.sin(angle)]])
            p[1] *= distance
            v = rng.uniform(-.6, .6, (2, 2))
            pref = rng.uniform(-1., 1., (2, 2))
            out, info = compute_orca_velocities(p, v, pref, radii=[.2, .35],
                                               return_info=True)
            self.assertTrue(np.all(np.linalg.norm(out, axis=1) <= 1 + 1e-8))
            if np.all(info["feasible"]):
                delta, relative = p[1] - p[0], out[0] - out[1]
                t = np.clip(delta @ relative / max(relative @ relative, 1e-15), 0, 2.)
                self.assertGreaterEqual(np.linalg.norm(delta - t*relative), .57 - 1e-8)
                checked += 1
        self.assertGreater(checked, 100)

    def test_projection_known_solution_and_infeasible_case(self):
        """2D 속도 투영의 해와 제약을 만족할 수 없는 경우를 확인한다."""
        normals = np.eye(2)
        np.testing.assert_allclose(_project_velocity(np.zeros(2), normals, [.4, .3], 1.), [.4, .3])
        self.assertIsNone(_project_velocity(np.zeros(2), normals, [1., 1.], 1.))

    def test_overlap_fallback_is_reported_and_finite(self):
        """2D 위치가 겹쳤을 때 대체 속도와 제약 충족 여부를 확인한다."""
        p, v = np.zeros((2, 2)), np.zeros((2, 2))
        for algorithm in (compute_vo_velocities, compute_orca_velocities):
            out, info = algorithm(p, v, v, return_info=True)
            self.assertFalse(np.all(info["feasible"]))
            self.assertTrue(np.isfinite(out).all())
            self.assertTrue(np.all(np.linalg.norm(out, axis=1) <= 1 + 1e-8))

    def test_swept_metric_detects_between_frame_collision(self):
        """최소 간격 계산이 두 프레임 사이의 충돌을 감지하는지 확인한다."""
        sim = Simulation([[-1., 0.], [1., 0.]], dt=1.)
        sim.step([[2., 0.], [-2., 0.]])
        self.assertAlmostEqual(minimum_clearance(sim.result(), .3), -.6)

    def test_default_crossing_reaches_goals_without_overlap(self):
        """2D 교차 시나리오에서 충돌 없이 목표에 도착하는지 확인한다."""
        positions = np.array([[-4., -1.1], [-1.2, 4.], [4.2, 1.], [1., -3.8]])
        velocities = np.array([[.8, .2], [.2, -.8], [-.8, -.2], [-.2, .8]])
        goals = -positions
        for algorithm in ("vo", "orca"):
            result, info = run_simulation(algorithm, positions=positions, velocities=velocities, goals=goals)
            self.assertTrue(np.all(np.linalg.norm(result.positions[-1] - goals, axis=1) <= .05))
            self.assertGreaterEqual(minimum_clearance(result, .3), -1e-8)
            np.testing.assert_allclose(np.diff(result.positions, axis=0), .1*result.velocities, atol=1e-12)
            if algorithm == "orca":
                self.assertEqual(info["infeasible_agent_steps"], 0)

    def test_bad_input_is_rejected(self):
        """잘못된 예측 시간과 반지름 입력을 거부하는지 확인한다."""
        for algorithm in (compute_vo_velocities, compute_orca_velocities):
            with self.assertRaises(ValueError):
                algorithm([[0., 0.]], [[0., 0.]], [[1., 0.]], time_horizon=.05, dt=.1)
            with self.assertRaises(ValueError):
                algorithm([[0., 0.]], [[0., 0.]], [[1., 0.]], radii=-.1)


if __name__ == "__main__":
    unittest.main()
