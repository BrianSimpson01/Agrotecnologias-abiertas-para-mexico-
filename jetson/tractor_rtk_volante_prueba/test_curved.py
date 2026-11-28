import math
import unittest
from pathlib import Path
from control_core import Controller, Settings, MotionSupervisor, shaft_to_wheel
from curved_navigation import Fence, Planner, Navigator, Route, tangent_candidates, project_wgs84


class CurvedTests(unittest.TestCase):
    def field(self):
        return Fence.load(Path(__file__).with_name('terreno_ibero.json'))

    def test_projection_matches_bridge_origin_and_polygon_has_no_image_shift(self):
        self.assertEqual(project_wgs84(19.02890284, -98.24260935, 19.02890284, -98.24260935), (0, 0))
        f = self.field()
        self.assertEqual(len(f.vertices), 39)  # Duplicados consecutivos eliminados.
        p = project_wgs84(19.02893109, -98.24263772, 19.02890284, -98.24260935)
        self.assertEqual(f.vertices[0], p)
        self.assertGreater(f.clearance((-40, -5)), 15)
        self.assertLess(f.clearance((10, 0)), 0)

    def test_fence_concave_and_whole_envelope(self):
        with self.assertRaises(ValueError):
            Fence([(0,0),(10,10),(0,10),(10,0)])
        f = Fence([(0,0),(10,0),(10,3),(3,3),(3,10),(0,10)])
        self.assertGreater(f.clearance((1,5)), 0)
        self.assertLess(f.clearance((5,5)), 0)
        planner = Planner(Fence([(0,0),(20,0),(20,20),(0,20)]), 3, 3)
        self.assertFalse(planner.safe((1,10)))  # Marcador dentro, vehículo fuera.
        self.assertTrue(planner.safe((10,10)))
        with self.assertRaises(ValueError):
            planner.plan((10,10,0),(1,10))

    def test_tangent_routes_all_bearings_have_correct_end_and_bounded_curvature(self):
        start=(0,0,.37)
        for bearing in range(-180,180,15):
            angle=math.radians(bearing)
            goal=(15*math.cos(angle),15*math.sin(angle))
            routes=tangent_candidates(start,goal,5)
            self.assertTrue(routes,bearing)
            for r in routes:
                self.assertLess(math.dist(r.poses[-1][:2],goal),1e-5)
                for a,b in zip(r.poses,r.poses[1:]):
                    dyaw=math.atan2(math.sin(b[2]-a[2]),math.cos(b[2]-a[2]))
                    ds=math.dist(a[:2],b[:2])
                    self.assertLessEqual(abs(dyaw)/ds,1/5+1e-4)

    def test_real_field_hybrid_route_and_full_swept_circle_clearance(self):
        p=Planner(self.field(),12,3)
        route=p.plan((-40,-5,0),(-50,-20))  # Meta detrás; requiere rodeo dentro.
        self.assertLess(math.dist(route.poses[-1][:2],(-50,-20)),1e-5)
        self.assertGreater(route.length,math.hypot(10,15))
        for i in range(math.ceil(route.length/.05)+1):
            q=route.at(min(route.length,i*.05))
            self.assertGreaterEqual(p.fence.clearance(q),3+.75+.5)

    def test_projection_uses_curve_not_initial_line(self):
        p=Planner(self.field(),12,3)
        route=p.plan((-45,-5,0),(-30,10))
        nav=Navigator(p)
        try:
            nav.route=route
            for s in range(int(route.length)):
                q=route.at(s)
                nav.progress=max(0,s-.2)
                nav.max_progress=nav.progress
                self.assertIsNone(nav.supervise(q,.15))
            nav.progress=nav.max_progress=6
            q=route.at(6)
            q=(q[0]-math.sin(q[2])*.65,q[1]+math.cos(q[2])*.65,q[2])
            self.assertIn('RUTA CURVA',nav.supervise(q,.15))
        finally:
            nav.close()

    def test_planning_does_not_publish_and_new_goal_discards_route(self):
        cfg=Settings(curved_guidance=True,path_guidance=True,track_actuator=True,
                     use_learned_range=True,learned_limit_rad=7.921988)
        c=Controller(cfg)
        nav=Navigator(Planner(self.field(),12,3))
        c.navigator=nav
        try:
            c.set_goal(-30,10)
            c.set_pose(-45,-5,0,2)
            c.set_state(.055,False,False,2)
            c.set_quality(4,2)
            d=c.tick(2)
            if d.plan is None:
                self.assertIsNone(d.target)
            nav.future.result(timeout=15)
            c.tick(2)
            self.assertIsNotNone(nav.route)
            c.set_goal(-40,10)
            self.assertIsNone(nav.route)
            c.set_quality(0,2)
            d=c.tick(2)
            self.assertIsNone(c.goal)
            self.assertIsNone(nav.route)
        finally:
            nav.close()

    def test_curve_following_with_one_hz_gps_and_rate_limited_steering(self):
        # Modelo bicicleta IDEAL y calibración exacta; no prueba física.
        for start,goal in [((-45,-5,0),(-30,10)),
                           ((-40,-5,0),(-30,-10)),
                           ((-40,-5,0),(-50,-20)),
                           ((-50,0,0),(-42.23829331672528,-14.25372966499676))]:
            cfg=Settings(curved_guidance=True,path_guidance=True,track_actuator=True,
                         use_learned_range=True,learned_limit_rad=7.921988,lookahead_m=3)
            c=Controller(cfg)
            field=self.field()
            nav=Navigator(Planner(field,12,3))
            c.navigator=nav
            m=MotionSupervisor(map_mode=True)
            x,y,yaw=start
            shaft=cmd=.055
            started=arrived=False
            try:
                for t in (0,1,2):m.observe_pose(x,y,t)
                c.set_goal(*goal)
                c.set_pose(x,y,yaw,2)
                c.set_state(shaft,False,False,2)
                c.set_quality(4,2)
                self.assertIsNone(m.evaluate(c,2))
                c.tick(2)
                nav.future.result(timeout=15)
                max_cross=0.0
                for i in range(1,4500):
                    t=2+i*.2
                    if i%5==0:
                        c.set_pose(x,y,yaw,t)
                        m.observe_pose(x,y,t)
                    c.set_state(shaft,False,False,t)
                    c.set_quality(4,t)
                    reason=m.evaluate(c,t)
                    self.assertIsNone(reason,(start,goal,t,reason,x,y))
                    d=c.tick(t)
                    if c.goal is None:
                        self.assertIn('META ALCANZADA',d.status)
                        arrived=True
                        break
                    self.assertIsNotNone(d.plan,d.status)
                    max_cross=max(max_cross,abs(d.plan.cross_track_m))
                    if d.target is not None:cmd=d.target
                    shaft+=max(-.2,min(.2,cmd-shaft))
                    if abs(shaft-d.plan.shaft_rad)<.03 and t>5:started=True
                    v=0 if not started else (.1 if d.plan.remaining_m<1 else .2)
                    wheel=shaft_to_wheel(shaft,cfg)
                    x+=v*math.cos(yaw)*.2
                    y+=v*math.sin(yaw)*.2
                    yaw+=v/cfg.wheelbase_m*math.tan(wheel)*.2
                    self.assertGreaterEqual(field.clearance((x,y)),3+.75)
                self.assertTrue(arrived,(start,goal,max_cross))
            finally:
                nav.close()


if __name__=='__main__':
    unittest.main()
