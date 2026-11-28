import math
import unittest
from control_core import (Controller, Settings, MotionSupervisor, calculate_path_plan,
                          wheel_bounds, wheel_to_shaft, shaft_to_wheel)


class MapTests(unittest.TestCase):
    def cfg(self):
        return Settings(use_learned_range=True, path_guidance=True,
                        track_actuator=True, lookahead_m=4.0)

    def test_full_range_removes_eight_degree_cap_without_crossing_homing(self):
        cfg = self.cfg()
        edge = cfg.learned_limit_rad-cfg.edge_guard_rad
        lower, upper = wheel_bounds(cfg)
        self.assertLess(math.degrees(lower), -8)
        self.assertGreater(math.degrees(upper), 8)
        self.assertAlmostEqual(wheel_to_shaft(lower, cfg), edge)
        self.assertAlmostEqual(wheel_to_shaft(upper, cfg), -edge)
        for degree in range(-180, 181):
            target = wheel_to_shaft(math.radians(degree), cfg)
            self.assertLessEqual(abs(target), edge+1e-10)
            self.assertLess(abs(target), cfg.learned_limit_rad)
        for shaft in [-edge, -4, -2.3, .055, 2.3, 4, edge]:
            self.assertAlmostEqual(wheel_to_shaft(shaft_to_wheel(shaft,cfg),cfg), shaft)

    def test_planner_can_request_over_eight_degrees(self):
        cfg = self.cfg()
        for sign in [-1, 1]:
            goal = 10*math.cos(math.radians(15)), sign*10*math.sin(math.radians(15))
            p = calculate_path_plan((0,0,0), goal, (0,0), cfg)
            self.assertGreater(abs(math.degrees(p.wheel_rad)), 8)
            self.assertLessEqual(abs(p.shaft_rad), cfg.learned_limit_rad-cfg.edge_guard_rad)
            self.assertLess((p.shaft_rad-cfg.center_rad)*sign, 0)

    def test_controller_accepts_positions_outside_old_test_window(self):
        c = Controller(self.cfg())
        c.set_state(3.0,False,False,10)
        c.set_quality(4,10)
        c.set_pose(0,0,0,10)
        c.set_goal(10,0)
        self.assertIsNotNone(c.tick(10).plan)
        c.set_quality(5,10.2)
        self.assertTrue(c.tick(10.2).hold)

    def test_map_goal_envelope_and_speed_guard(self):
        for distance, angle, accepted in [(10,14,True),(20,-14,True),(31,0,False),
                                          (10,20,True),(4,10,True),(4,0,True),
                                          (10,60,True),(10,-60,True)]:
            c = Controller(self.cfg())
            c.set_pose(0,0,0,2)
            c.set_state(.055,False,False,2)
            c.set_quality(4,2)
            m = MotionSupervisor(map_mode=True)
            for t in [0,1,2]:m.observe_pose(0,0,t)
            c.set_goal(distance*math.cos(math.radians(angle)),distance*math.sin(math.radians(angle)))
            self.assertEqual(m.evaluate(c,2) is None,accepted)
        m.samples.clear()
        m.observe_pose(0,0,0)
        m.observe_pose(.64,0,2)
        self.assertIn('velocidad',m.evaluate(c,2))

    def test_forward_goals_above_old_angular_guards_reach_the_planner(self):
        for angle in [-60,-30,30,60]:
            c=Controller(self.cfg())
            m=MotionSupervisor(map_mode=True)
            for t in [0,1,2]:m.observe_pose(0,0,t)
            c.set_pose(0,0,0,2)
            c.set_state(.055,False,False,2)
            c.set_quality(4,2)
            c.set_goal(10*math.cos(math.radians(angle)),10*math.sin(math.radians(angle)))
            self.assertIsNone(m.evaluate(c,2))
            decision=c.tick(2)
            self.assertIsNotNone(decision.plan)
            self.assertLessEqual(abs(decision.plan.shaft_rad),c.cfg.learned_limit_rad-c.cfg.edge_guard_rad)
            c.set_pose(.1,0,0,2.1)
            self.assertIsNone(m.evaluate(c,2.1))  # No corte oculto por superar 20°.

    def test_rear_target_still_needs_a_maneuver_planner(self):
        c=Controller(self.cfg())
        m=MotionSupervisor(map_mode=True)
        for t in [0,1,2]:m.observe_pose(0,0,t)
        c.set_pose(0,0,0,2)
        c.set_state(.055,False,False,2)
        c.set_quality(4,2)
        c.set_goal(-10,1)
        self.assertIsNone(m.evaluate(c,2))
        decision=c.tick(2)
        self.assertIsNone(decision.plan)
        self.assertIn('detrás',decision.status)

    def test_map_routes_both_sides_with_one_hz_gps(self):
        for goal in [(10,2),(10,-2),(15,3),(15,-3),(20,0)]:
            c = Controller(self.cfg())
            m = MotionSupervisor(map_mode=True)
            for t in [0,1,2]:m.observe_pose(0,0,t)
            c.set_pose(0,0,0,2)
            c.set_quality(4,2)
            c.set_state(.055,False,False,2)
            c.set_goal(*goal)
            x=y=yaw=0.0
            shaft=command=.055
            started=False
            arrived=False
            for i in range(1,2000):
                t=2+i*.2
                if i%5==0:
                    c.set_pose(x,y,yaw,t)
                    m.observe_pose(x,y,t)
                c.set_state(shaft,False,False,t)
                c.set_quality(4,t)
                reason=m.evaluate(c,t)
                self.assertIsNone(reason,(goal,t,reason))
                d=c.tick(t)
                if c.goal is None:
                    self.assertIn('META ALCANZADA',d.status)
                    arrived=True
                    break
                if d.target is not None:command=d.target
                # Actuador ideal a 1 rad/s; no modela inercia ni holgura.
                shaft+=max(-.20,min(.20,command-shaft))
                if abs(shaft-d.plan.shaft_rad)<.03 and t>5:started=True
                distance=math.hypot(goal[0]-x,goal[1]-y)
                v=0 if not started else (.1 if distance<1 else .2)
                delta=shaft_to_wheel(shaft,c.cfg)
                x+=v*math.cos(yaw)*.2
                y+=v*math.sin(yaw)*.2
                yaw+=v/c.cfg.wheelbase_m*math.tan(delta)*.2
            self.assertTrue(arrived,goal)


if __name__=='__main__':unittest.main()
