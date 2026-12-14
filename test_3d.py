import unittest

import numpy as np

from arrival import GoalTracker
from dynamics import advance_positions
from main import run_simulation
from metrics import minimum_clearance
from orca import _pair_constraint, _project_velocity, compute_orca_velocities
from scenario import generate_scenario
from simulation import Simulation
from vo import compute_vo_velocities


class ThreeDimensionalTests(unittest.TestCase):
    def test_xyz_integration_and_empty_history(self):
        """3D 위치 갱신과 초기 이력의 배열 형태를 확인한다."""
        p, v = np.array([[1., 2., 3.]]), np.array([[4., -2., 6.]])
        np.testing.assert_allclose(advance_positions(p, v, .25), [[2., 1.5, 4.5]])
        sim = Simulation(p)
        self.assertEqual(sim.result().velocities.shape, (0, 1, 3))
        for bad in (np.zeros((1, 2)), np.zeros((1, 4))):
            with self.assertRaises(ValueError):
                sim.step(bad)
        np.testing.assert_array_equal(sim.positions, p)

    def test_single_agent_3d_speed_limit(self):
        """3D에서 단일 에이전트의 최대 속력을 확인한다."""
        for algorithm in (compute_vo_velocities, compute_orca_velocities):
            result = algorithm([[0., 0., 0.]], [[0., 0., 0.]], [[2., 3., 6.]], max_speed=1.)
            np.testing.assert_allclose(result, np.array([[2., 3., 6.]])/7)

    def test_z_separation_is_not_an_xy_collision(self):
        """높이 차이로 충돌 위험이 없을 때 기존 속도가 유지되는지 확인한다."""
        p = np.array([[0., 0., -1.], [0., 0., 1.]])
        v = np.tile([1., 0., 0.], (2, 1))
        for algorithm in (compute_vo_velocities, compute_orca_velocities):
            np.testing.assert_allclose(algorithm(p, v, v), v)

    def test_vo_avoids_vertical_fixed_velocity_obstacle(self):
        """VO가 수직 경로의 장애물을 회피하는지 확인한다."""
        p = np.array([[0., 0., -2.], [0., 0., 0.]])
        v = np.zeros((2, 3))
        out, info = compute_vo_velocities(p, v, [[0., 0., 1.], [0., 0., 0.]],
                                          time_horizon=3., return_info=True)
        delta, relative = p[1]-p[0], out[0]-v[1]
        t = np.clip(delta @ relative / max(relative @ relative, 1e-15), 0, 3.)
        self.assertTrue(info["feasible"][0])
        self.assertGreaterEqual(np.linalg.norm(delta-t*relative), .62-1e-8)
        self.assertGreater(np.linalg.norm(out[0, :2]), .01)

    def test_orca_vertical_head_on_reciprocity(self):
        """ORCA가 수직으로 마주 오는 두 에이전트에 대칭 회피 속도를 주는지 확인한다."""
        p = np.array([[0., 0., -1.], [0., 0., 1.]])
        v = np.array([[0., 0., 1.], [0., 0., -1.]])
        out, info = compute_orca_velocities(p, v, v, return_info=True)
        self.assertTrue(info["feasible"].all())
        np.testing.assert_allclose(out[0], -out[1])
        self.assertGreater(np.linalg.norm(out[0, :2]), .01)
        sim = Simulation(p, dt=2.)
        sim.step(out)
        self.assertGreaterEqual(minimum_clearance(sim.result(), .3), .02-1e-8)

    def test_orca_random_pairs_joint_prediction(self):
        """무작위 3D 쌍에 적용한 ORCA 제약과 안전 거리를 확인한다."""
        rng = np.random.default_rng(711)
        checked = 0
        for _ in range(300):
            direction = rng.normal(size=3)
            p = np.array([np.zeros(3), direction/np.linalg.norm(direction)*rng.uniform(.7, 5.)])
            v = rng.uniform(-.8, .8, (2, 3))
            pref = rng.uniform(-1., 1., (2, 3))
            out, info = compute_orca_velocities(p, v, pref, radii=[.2, .35], return_info=True)
            self.assertLessEqual(np.linalg.norm(out, axis=1).max(), 1+1e-8)
            n0, _ = _pair_constraint(p[1]-p[0], v[0]-v[1], v[0], .57, 2., .1, 0, 1)
            n1, _ = _pair_constraint(p[0]-p[1], v[1]-v[0], v[1], .57, 2., .1, 1, 0)
            np.testing.assert_allclose(n0, -n1, atol=1e-10)
            if info["feasible"].all():
                delta, relative = p[1]-p[0], out[0]-out[1]
                t = np.clip(delta @ relative / max(relative @ relative, 1e-15), 0, 2.)
                self.assertGreaterEqual(np.linalg.norm(delta-t*relative), .57-1e-8)
                checked += 1
        self.assertGreater(checked, 200)

    def test_projection_known_solution_and_rotated_constraints(self):
        """3D 속도 투영의 해와 회전된 제약을 확인한다."""
        normal = np.eye(3)
        offset = np.array([.2, .3, .4])
        np.testing.assert_allclose(_project_velocity(np.zeros(3), normal, offset, 1.), offset)
        np.testing.assert_allclose(_project_velocity(np.array([0., 2., 0.]), normal[:1],
                                                     np.array([.6]), 1.), [.6, .8, 0.], atol=1e-10)
        self.assertIsNone(_project_velocity(np.zeros(3), normal, np.ones(3), 1.))
        rotation, _ = np.linalg.qr(np.random.default_rng(12).normal(size=(3, 3)))
        actual = _project_velocity(np.zeros(3), normal @ rotation.T, offset, 1.)
        np.testing.assert_allclose(actual, rotation @ offset, atol=1e-10)
        self.assertIsNone(_project_velocity(np.zeros(3), np.array([[1.,0.,0.],[-1.,0.,0.]]),
                                            np.array([.6, .6]), 1.))

    def test_overlap_fallback_and_speed_ball(self):
        """3D 위치가 겹쳤을 때 대체 속도가 유한하고 속력 제한 이내인지 확인한다."""
        for algorithm in (compute_vo_velocities, compute_orca_velocities):
            out, info = algorithm(np.zeros((2, 3)), np.zeros((2, 3)), np.zeros((2, 3)),
                                   return_info=True)
            self.assertFalse(info["feasible"].all())
            self.assertTrue(np.isfinite(out).all())
            self.assertLessEqual(np.linalg.norm(out, axis=1).max(), 1+1e-8)

    def test_z_arrival_and_swept_collision(self):
        """3D 도착 판정과 시간 단계 사이의 충돌 감지를 확인한다."""
        tracker = GoalTracker([[1., 2., 3.]])
        tracker.update([[1., 2., 0.]], 0.)
        self.assertIsNone(tracker.all_arrival_time)
        tracker.update([[1., 2., 3.]], 1.)
        self.assertEqual(tracker.all_arrival_time, 1.)
        sim = Simulation([[0., 0., -1.], [0., 0., 1.]], dt=1.)
        sim.step([[0., 0., 2.], [0., 0., -2.]])
        self.assertAlmostEqual(minimum_clearance(sim.result(), .3), -.6)

    def test_seeded_3d_run_reaches_goals(self):
        """고정 시드의 3D 시나리오에서 두 알고리즘의 도착과 최소 간격을 확인한다."""
        p, v, goals = generate_scenario(42, 10, max_initial_speed=.8)
        for algorithm in ("vo", "orca"):
            result, info = run_simulation(algorithm, positions=p, velocities=v, goals=goals)
            self.assertEqual(result.positions.shape[-1], 3)
            self.assertTrue(info["at_goal"].all())
            self.assertIsNotNone(info["all_arrival_time"])
            self.assertGreaterEqual(minimum_clearance(result, .3), -1e-8)
            np.testing.assert_allclose(np.diff(result.positions, axis=0), .1*result.velocities, atol=1e-12)

    def test_scenario_asymmetric_bounds_and_dimensions(self):
        """비대칭 3D 공간의 배치 범위와 차원 입력 검사를 확인한다."""
        p, v, goals = generate_scenario(7, 8, bounds=(-2, 3, 1, 7, 8, 12), max_initial_speed=.7)
        for points in (p, goals):
            self.assertTrue(np.all(points >= np.array([-1.7, 1.3, 8.3])))
            self.assertTrue(np.all(points <= np.array([2.7, 6.7, 11.7])))
        self.assertTrue(np.all(np.linalg.norm(v, axis=1) <= .7))
        self.assertGreater(np.std(v[:, 2]), 0)
        for dimensions in (1, 4, True, 3.0):
            with self.assertRaises(ValueError):
                generate_scenario(0, 1, dimensions=dimensions)
        with self.assertRaises(ValueError):
            generate_scenario(0, 1, dimensions=3, bounds=(-5, 5, -5, 5))


if __name__ == "__main__":
    unittest.main()
