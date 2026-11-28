import math
import unittest
from control_core import Controller, Settings, MotionSupervisor, calculate_path_plan


class MotionTests(unittest.TestCase):
    def ready(self):
        c = Controller(Settings(track_actuator=True, path_guidance=True))
        c.set_pose(0, 0, 0, 2)
        c.set_state(.055, False, False, 2)
        c.set_quality(4, 2)
        m = MotionSupervisor()
        for t in [0, 1, 2]:
            m.observe_pose(0, 0, t)
        return c, m

    def test_first_goal_requires_stationary_alignment_and_short_distance(self):
        for goal in [(10, 0), (1, 0), (4, 1), (-4, 0)]:
            c, m = self.ready()
            c.set_goal(*goal)
            self.assertIsNotNone(m.evaluate(c, 2))
        c, m = self.ready()
        c.set_goal(4, 0)
        self.assertIsNone(m.evaluate(c, 2))
        self.assertEqual(c.path_start, (0, 0))

    def test_speed_estimation_and_excess_speed_notice(self):
        c, m = self.ready()
        c.set_goal(4, 0)
        m.samples.clear()
        m.observe_pose(0, 0, 0)
        m.observe_pose(.8, 0, 2)
        self.assertAlmostEqual(m.speed(2), .4)
        self.assertIn('velocidad', m.evaluate(c, 2))
        self.assertIsNone(m.speed(4))

    def test_cross_track_reverse_and_passed_goal_notices(self):
        for pose, expected in [((1, .6, 0), 'lateral'),
                               ((-.2, 0, 0), 'retroceso'),
                               ((4.3, 0, 0), 'perpendicular')]:
            c, m = self.ready()
            c.set_goal(4, 0)
            self.assertIsNone(m.evaluate(c, 2))
            c.set_pose(*pose, 2)
            self.assertIn(expected, m.evaluate(c, 2))

    def test_pure_pursuit_corrects_toward_segment_and_stays_bounded(self):
        cfg = Settings(path_guidance=True)
        for y in [-.2, .2]:
            p = calculate_path_plan((1, y, 0), (5, 0), (0, 0), cfg)
            self.assertLess(p.wheel_rad * y, 0)
            self.assertLessEqual(abs(math.degrees(p.wheel_rad)), 8.000001)
        self.assertEqual(calculate_path_plan((0, 0, 0), (4, 0), (0, 0), cfg).shaft_rad, .055)

    def test_short_routes_with_one_hz_gps_and_ideal_actuator(self):
        # Modelo ideal: datos GPS a 1 Hz, control a 5 Hz, velocidad manual ideal.
        # No representa una validación física de frenado o calibración.
        for goal in [(4, 0), (5, .2), (5, .4), (3, .2), (5.8, -.4)]:
            c, m = self.ready()
            x = y = yaw = 0.0
            shaft = cmd = .055
            c.set_goal(*goal)
            arrival = False
            for i in range(1, 1000):
                t = 2+i*.2
                if i % 5 == 0:
                    c.set_pose(x, y, yaw, t)
                    m.observe_pose(x, y, t)
                c.set_quality(4, t)
                c.set_state(shaft, False, False, t)
                reason = m.evaluate(c, t)
                self.assertIsNone(reason, (goal, t, reason))
                d = c.tick(t)
                if c.goal is None:
                    self.assertIn('META ALCANZADA', d.status)
                    arrival = True
                    self.assertLessEqual(math.hypot(goal[0]-x, goal[1]-y), .30)
                    break
                if d.target is not None:
                    cmd = d.target
                # Actuador ideal a 1 rad/s, bajo el techo teórico nuevo de 1.047.
                shaft += max(-.20, min(.20, cmd-shaft))
                cfg = c.cfg
                if shaft < cfg.center_rad:
                    delta = math.radians((cfg.center_rad-shaft)*cfg.left_wheel_deg/
                                         (cfg.center_rad-cfg.left_shaft_rad))
                else:
                    delta = -math.radians((shaft-cfg.center_rad)*cfg.right_wheel_deg/
                                          (cfg.right_shaft_rad-cfg.center_rad))
                # Esperar 12 s iniciales a que se prepare la dirección.
                v = 0 if t < 14 else (.1 if math.hypot(goal[0]-x, goal[1]-y)<1 else .2)
                x += v*math.cos(yaw)*.2
                y += v*math.sin(yaw)*.2
                yaw += v/cfg.wheelbase_m*math.tan(delta)*.2
            self.assertTrue(arrival, goal)


if __name__ == '__main__':
    unittest.main()
