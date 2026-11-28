"""Centro/sentido observados el 24/11 y regresión de la ruta que falló.

La planta de simulación es una hipótesis cinemática ideal con las pendientes
anteriores, no una nueva medición de llantas ni una prueba de campo.
"""
import math
import tempfile
import unittest
from pathlib import Path

from control_core import (Settings, Controller, MotionSupervisor, calculate_plan,
                          shaft_to_wheel, wheel_to_shaft, wheel_bounds)
from curved_navigation import Fence, Planner, Navigator, wrap
import test_node_curved as node_tests


class SteeringCalibrationTests(unittest.TestCase):
    def test_observed_center_and_left_right_relative_to_center(self):
        cfg = Settings.for_steering()
        self.assertEqual(wheel_to_shaft(0, cfg), -.2)
        # No confundir signo absoluto con giro: -.1 sigue siendo negativo,
        # pero está por encima del centro -.2 y representa izquierda.
        self.assertGreater(shaft_to_wheel(-.1, cfg), 0)
        self.assertLess(shaft_to_wheel(-.5, cfg), 0)
        self.assertGreater(wheel_to_shaft(math.radians(5), cfg), -.2)
        self.assertLess(wheel_to_shaft(math.radians(-5), cfg), -.2)

    def test_old_slopes_are_preserved_without_claiming_new_measured_points(self):
        cfg = Settings.for_steering()
        self.assertAlmostEqual(cfg.right_shaft_rad, -2.445)
        self.assertAlmostEqual(cfg.left_shaft_rad, 2.155)
        self.assertAlmostEqual(wheel_to_shaft(math.radians(-5), cfg)-cfg.center_rad,
                               -5*2.245/8.68)
        self.assertAlmostEqual(wheel_to_shaft(math.radians(5), cfg)-cfg.center_rad,
                               5*2.355/12.16)

    def test_legacy_reference_can_be_selected_explicitly(self):
        self.assertEqual(Settings.for_steering(center_rad=.055, positive_shaft_is_right=True),
                         Settings())

    def test_full_range_and_controller_admission_work_with_either_direction(self):
        for positive_right in (False, True):
            cfg = Settings.for_steering(positive_shaft_is_right=positive_right,
                                       use_learned_range=True)
            edge = cfg.learned_limit_rad-cfg.edge_guard_rad
            lo, hi = wheel_bounds(cfg)
            self.assertLess(lo, 0)
            self.assertGreater(hi, 0)
            for shaft in (-edge, -4, -.5, -.2, -.1, 4, edge):
                self.assertAlmostEqual(wheel_to_shaft(shaft_to_wheel(shaft,cfg),cfg), shaft)
            for degrees in range(-180,181):
                self.assertLessEqual(abs(wheel_to_shaft(math.radians(degrees),cfg)),edge+1e-10)
            c = Controller(cfg)
            c.set_state(-.2,False,False,10)
            c.set_quality(4,10)
            c.set_pose(0,0,0,10)
            c.set_goal(5,-1)
            self.assertIsNotNone(c.tick(10).plan)

    def test_cardinal_goals_with_observed_direction(self):
        cfg = Settings.for_steering()
        self.assertGreater(calculate_plan((0,0,0),(5,1),cfg).shaft_rad,-.2)
        self.assertLess(calculate_plan((0,0,0),(5,-1),cfg).shaft_rad,-.2)
        self.assertLess(calculate_plan((0,0,math.pi/2),(1,5),cfg).shaft_rad,-.2)

    def test_bad_calibration_inputs_are_rejected(self):
        for value in (True, float('nan'), float('inf'), '0.2'):
            with self.assertRaises(ValueError):Settings.for_steering(center_rad=value)
        for value in (1, -1, None, 'false'):
            with self.assertRaises(ValueError):Settings.for_steering(positive_shaft_is_right=value)
        with self.assertRaises(ValueError):Settings.for_steering(center_rad=-7)

    def test_node_defaults_overrides_and_preview_topic(self):
        with tempfile.TemporaryDirectory() as tmp:
            node = node_tests.NodeTests().make({},tmp)
            self.assertEqual(node.topic,'/tractor/steering/preview')
            self.assertEqual(node.cfg.center_rad,-.2)
            self.assertLess(node.cfg.right_shaft_rad,node.cfg.center_rad)
            self.assertTrue(any('aumentar target_pos gira a izquierda' in s for s in node.log.messages))
            override = node_tests.NodeTests().make(dict(center_rad=.1,positive_shaft_is_right=True),tmp)
            self.assertEqual(override.cfg.center_rad,.1)
            self.assertGreater(override.cfg.right_shaft_rad,.1)
            with self.assertRaises(ValueError):
                node_tests.NodeTests().make(dict(positive_shaft_is_right='false'),tmp)

    def test_field_failure_route_with_independent_ideal_plant(self):
        start=(-25.5348,-4.2404,math.radians(141.995))
        goal=(-27.248544504158374,5.64073101850554)
        field=Fence.load(Path(__file__).with_name('terreno_ibero.json'))
        planner=Planner(field,12,3)
        route=planner.plan(start,goal)
        # Se usa un inicio redondeado del registro; puede variar la búsqueda.
        self.assertGreater(route.length,80)
        for corrected in (False,True):
            kwargs=dict(use_learned_range=True,curved_guidance=True,path_guidance=True,
                        track_actuator=True,lookahead_m=3,learned_limit_rad=7.664790)
            cfg=Settings.for_steering(**kwargs) if corrected else Settings(**kwargs)
            c=Controller(cfg)
            nav=Navigator(planner)
            c.navigator=nav
            supervisor=MotionSupervisor(map_mode=True)
            x,y,yaw=start
            shaft=command=-.2
            started=arrived=False
            stop=None
            max_cross=max_wheel=0.0
            try:
                for t in (0,1,2):supervisor.observe_pose(x,y,t)
                c.set_goal(*goal)
                nav.route=route
                for i in range(1,6000):
                    t=2+i*.2
                    if i%5==0 or i==1:
                        c.set_pose(x,y,yaw,t)
                        supervisor.observe_pose(x,y,t)
                    c.set_state(shaft,False,False,t)
                    c.set_quality(4,t)
                    stop=supervisor.evaluate(c,t)
                    if stop:break
                    d=c.tick(t)
                    if c.goal is None:
                        arrived='META ALCANZADA' in d.status
                        stop=d.status
                        break
                    max_cross=max(max_cross,abs(d.plan.cross_track_m))
                    max_wheel=max(max_wheel,abs(math.degrees(d.plan.wheel_rad)))
                    if d.target is not None:command=d.target
                    shaft+=max(-.2,min(.2,command-shaft))
                    if abs(shaft-d.plan.shaft_rad)<.03 and t>5:started=True
                    v=0 if not started else (.1 if d.plan.remaining_m<1 else .16)
                    # Planta independiente: eje creciente = llantas a izquierda.
                    offset=shaft+.2
                    delta=math.radians(offset*12.16/2.355 if offset>=0 else offset*8.68/2.245)
                    x+=v*math.cos(yaw)*.2
                    y+=v*math.sin(yaw)*.2
                    yaw=wrap(yaw+v/1.56*math.tan(delta)*.2)
                    self.assertGreaterEqual(field.clearance((x,y)),3.75)
                if corrected:
                    self.assertTrue(arrived,stop)
                    self.assertLess(max_cross,.2)
                    self.assertLess(max_wheel,10)
                else:
                    self.assertFalse(arrived)
                    self.assertIsNotNone(stop)
            finally:nav.close()


if __name__=='__main__':unittest.main()
