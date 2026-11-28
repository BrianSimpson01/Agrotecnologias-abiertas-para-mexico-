import math
import unittest
from control_core import Controller, Settings, calculate_plan, wheel_to_shaft


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.cfg = Settings(max_wheel_deg=5.0)

    def test_expanded_range_stays_inside_measured_endpoints(self):
        cfg = Settings()
        self.assertEqual(cfg.max_wheel_deg, 8.0)
        for error in (-80, -20, 0, 20, 80):
            goal = (5 * math.cos(math.radians(error)), 5 * math.sin(math.radians(error)))
            p = calculate_plan((0, 0, 0), goal, cfg)
            self.assertLessEqual(abs(math.degrees(p.wheel_rad)), 8.000001)
            self.assertTrue(cfg.left_shaft_rad <= p.shaft_rad <= cfg.right_shaft_rad)
            self.assertLess(abs(p.shaft_rad), cfg.learned_limit_rad)
        with self.assertRaises(ValueError):
            Settings(max_wheel_deg=9.0)  # No extrapolar el lado medido hasta 8.68°.
        with self.assertRaises(ValueError):
            Settings(max_wheel_deg=float('inf'))

    def ready(self, live=False):
        c = Controller(Settings(track_actuator=live))
        c.set_pose(0, 0, 0, 10.0)
        c.set_state(0.055, False, False, 10.0)
        c.set_quality(4, 10.0)
        return c

    def test_compass_cardinal_goals_and_physical_sign(self):
        # Este: yaw=0, meta noreste requiere izquierda -> eje negativo respecto al centro.
        left = calculate_plan((0, 0, 0), (5, 1), self.cfg)
        right = calculate_plan((0, 0, 0), (5, -1), self.cfg)
        self.assertLess(left.shaft_rad, self.cfg.center_rad)
        self.assertGreater(right.shaft_rad, self.cfg.center_rad)
        # Norte: yaw=pi/2, girar hacia noreste requiere derecha -> eje positivo.
        north_to_east = calculate_plan((0, 0, math.pi/2), (1, 5), self.cfg)
        self.assertGreater(north_to_east.shaft_rad, self.cfg.center_rad)

    def test_straight_center_and_bicycle_relation(self):
        p = calculate_plan((0, 0, 0), (5, 0), self.cfg)
        self.assertEqual(p.shaft_rad, 0.055)
        self.assertEqual(p.wheel_rad, 0.0)
        p = calculate_plan((0, 0, 0), (5, 0.01), self.cfg)
        self.assertAlmostEqual(p.yaw_rate_reference,
            p.speed_reference * math.tan(p.wheel_rad) / self.cfg.wheelbase_m)

    def test_only_interpolate_in_measured_region(self):
        for degrees in range(-180, 181):
            shaft = wheel_to_shaft(math.radians(degrees), self.cfg)
            self.assertTrue(-2.3 <= shaft <= 2.3)
            self.assertLess(abs(shaft), 7.556389)
        self.assertAlmostEqual(wheel_to_shaft(math.radians(5), self.cfg), -0.9133388157894737)
        self.assertAlmostEqual(wheel_to_shaft(math.radians(-5), self.cfg), 1.3482027649769586)

    def test_new_goal_required_and_float_rejected(self):
        c = self.ready()
        self.assertIsNone(c.tick(10).target)
        c.set_quality(5, 10)
        c.set_goal(5, 0)
        self.assertIsNone(c.tick(10).target)
        self.assertIsNone(c.goal)
        c.set_quality(4, 10)
        self.assertIsNone(c.tick(10).target)  # No reanudación automática.

    def test_loss_of_quality_requests_hold_then_waits(self):
        c = self.ready(live=True)
        c.set_goal(5, 1)
        self.assertIsNotNone(c.tick(10).target)
        c.set_quality(0, 10.1)
        d = c.tick(10.1)
        self.assertTrue(d.hold)
        self.assertEqual(d.target, 0.055)
        self.assertIsNone(c.tick(10.2).target)

    def test_old_or_faulty_state_cannot_be_used_for_hold(self):
        for error, received in [(True, 10.1), (False, 9.0)]:
            c = self.ready(live=True)
            c.set_goal(5, 1)
            c.tick(10)
            c.set_state(0.055, error, False, received)
            self.assertIsNone(c.tick(10.1).target)

    def test_stale_odometry_but_fresh_state_requests_hold(self):
        c = self.ready(live=True)
        c.set_goal(5, 1)
        c.tick(10)
        c.set_state(0.055, False, False, 12)
        c.set_quality(4, 12)
        self.assertTrue(c.tick(12).hold)

    def test_ramp_and_real_tracking(self):
        c = self.ready(live=True)
        c.set_goal(5, -1)
        first = c.tick(10)
        self.assertLessEqual(abs(first.target - 0.055), 0.100001)
        c.set_pose(0, 0, 0, 15)
        c.set_quality(4, 15)
        c.set_state(0.055, False, False, 15)
        second = c.tick(15)
        self.assertLessEqual(abs(second.target - first.target), 0.100001)
        c.last_target = 0.5
        self.assertTrue(c.tick(15.1).hold)

    def test_preview_does_not_expect_motor_to_move(self):
        c = self.ready()
        c.set_goal(5, -1)
        for i in range(50):
            now = 10+i*0.2
            c.set_pose(0, 0, 0, now)
            c.set_state(0.055, False, False, now)
            c.set_quality(4, now)
            d = c.tick(now)
            self.assertIsNotNone(d.plan)

    def test_invalid_goal_cancels_previous_and_requests_hold(self):
        c = self.ready(live=True)
        c.set_goal(5, 1)
        c.tick(10)
        self.assertFalse(c.set_goal(float('nan'), 0))
        self.assertTrue(c.tick(10.1).hold)

    def test_arrival_behind_and_full_lock_do_not_start_movement(self):
        for goal in [(0.1, 0.1), (-5, 0)]:
            c = self.ready(live=True)
            c.set_goal(*goal)
            self.assertIsNone(c.tick(10).target)
        c = self.ready(live=True)
        c.set_state(7.0, False, False, 10)
        c.set_goal(5, 1)
        self.assertIsNone(c.tick(10).target)


if __name__ == '__main__':
    unittest.main()
