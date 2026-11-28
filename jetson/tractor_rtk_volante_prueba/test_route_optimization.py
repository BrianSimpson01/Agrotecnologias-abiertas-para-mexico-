import math
from pathlib import Path
import random
import tempfile
import threading
import unittest
from control_core import Controller,Settings,MotionSupervisor
from curved_navigation import Fence,Planner,Navigator,advance,wrap
from dubins_geometry import dubins_paths
import test_node_curved as node_tests


class RouteOptimizationTests(unittest.TestCase):
    def field(self):return Fence.load(Path(__file__).with_name('terreno_ibero.json'))

    def test_all_generated_families_end_at_requested_pose(self):
        rng=random.Random(17)
        seen=set()
        for _ in range(60):
            a=(rng.uniform(-10,10),rng.uniform(-10,10),rng.uniform(-math.pi,math.pi))
            b=(rng.uniform(-10,10),rng.uniform(-10,10),rng.uniform(-math.pi,math.pi))
            radius=rng.uniform(.5,12)
            paths=dubins_paths(a,b,radius)
            self.assertTrue(paths)
            for length,segments,family in paths:
                seen.add(family)
                q=a
                self.assertAlmostEqual(sum(ds for ds,_ in segments),length)
                self.assertGreaterEqual(length,math.dist(a[:2],b[:2])-1e-7)
                for ds,k in segments:
                    self.assertGreater(ds,0)
                    self.assertLessEqual(abs(k),1/radius+1e-10)
                    q=advance(q,ds,k)
                self.assertLess(math.dist(q[:2],b[:2]),1e-6)
                self.assertLess(abs(wrap(q[2]-b[2])),1e-7)
        self.assertEqual(seen,{'LSL','RSR','LSR','RSL','RLR','LRL'})

    def test_exact_field_case_improves_and_does_not_secretly_reduce_radius(self):
        a=(-21.873095572768467,11.589139973270491,3.1102779561505116)
        b=(-31.484041686694994,4.003462347882959)
        for radius,max_length in ((10,66),(9.5,13.5),(8,13.2)):
            planner=Planner(self.field(),radius,3,budget_s=.4)
            route=planner.plan(a,b)
            self.assertLess(route.length,max_length)
            self.assertLess(route.length,76.83897983770389)
            self.assertLess(math.dist(route.poses[-1][:2],b),1e-5)
            for p,q in zip(route.poses,route.poses[1:]):
                ds=math.dist(p[:2],q[:2])
                self.assertLessEqual(abs(wrap(q[2]-p[2]))/ds,1/radius+1e-4)
            for i in range(math.ceil(route.length/.05)+1):
                self.assertGreaterEqual(planner.fence.clearance(route.at(min(route.length,i*.05))),4.25)
            self.assertFalse(route.search_info['global_optimum_proven'])

    def test_straight_optimum_and_cancelled_request(self):
        planner=Planner(Fence([(-100,-100),(100,-100),(100,100),(-100,100)]),10,3)
        route=planner.plan((0,0,0),(12,0))
        self.assertAlmostEqual(route.length,12)
        event=threading.Event();event.set()
        with self.assertRaisesRegex(ValueError,'CANCELADA'):
            planner.plan((0,0,0),(10,4),event)

    def test_exact_field_routes_track_with_observed_sign_and_one_hz_gps(self):
        start=(-21.873095572768467,11.589139973270491,3.1102779561505116)
        goal=(-31.484041686694994,4.003462347882959)
        for radius in (10,9.5):
            field=self.field();planner=Planner(field,radius,3,budget_s=.4)
            route=planner.plan(start,goal)
            cfg=Settings.for_steering(curved_guidance=True,path_guidance=True,
                                     use_learned_range=True,track_actuator=True,lookahead_m=3)
            c=Controller(cfg);nav=Navigator(planner);c.navigator=nav
            m=MotionSupervisor(map_mode=True)
            x,y,yaw=start;shaft=command=-.2;started=arrived=False
            try:
                for t in (0,1,2):m.observe_pose(x,y,t)
                c.set_goal(*goal);nav.route=route
                for i in range(1,4500):
                    t=2+i*.2
                    if i%5==0 or i==1:
                        c.set_pose(x,y,yaw,t);m.observe_pose(x,y,t)
                    c.set_state(shaft,False,False,t);c.set_quality(4,t)
                    self.assertIsNone(m.evaluate(c,t),(radius,t,x,y))
                    d=c.tick(t)
                    if c.goal is None:
                        self.assertIn('META ALCANZADA',d.status);arrived=True;break
                    if d.target is not None:command=d.target
                    shaft+=max(-.2,min(.2,command-shaft))
                    if abs(shaft-d.plan.shaft_rad)<.03 and t>5:started=True
                    v=0 if not started else (.1 if d.plan.remaining_m<1 else .15)
                    offset=shaft+.2
                    wheel=math.radians(offset*12.16/2.355 if offset>=0 else offset*8.68/2.245)
                    x+=v*math.cos(yaw)*.2;y+=v*math.sin(yaw)*.2
                    yaw=wrap(yaw+v/1.56*math.tan(wheel)*.2)
                    self.assertGreaterEqual(field.clearance((x,y)),3.75)
                self.assertTrue(arrived,radius)
            finally:nav.close()

    def test_navigator_reset_cancels_work_before_new_goal(self):
        class SlowPlanner:
            def __init__(self):self.started=threading.Event()
            def plan(self,start,goal,cancel):
                self.started.set()
                if not cancel.wait(timeout=2):raise RuntimeError('No se canceló la búsqueda')
                raise ValueError('cancelada')
        planner=SlowPlanner();navigator=Navigator(planner)
        try:
            self.assertIsNone(navigator.ensure((0,0,0),(5,0)))
            self.assertTrue(planner.started.wait(timeout=1))
            event=navigator.cancel_event
            future=navigator.future
            navigator.reset()
            self.assertTrue(event.is_set())
            with self.assertRaisesRegex(ValueError,'cancelada'):future.result(timeout=1)
        finally:navigator.close()

    def test_fault_reasons_keep_same_stop_and_hold_policy(self):
        c=Controller(Settings.for_steering(track_actuator=True))
        self.assertIn('ausente',c.state_problem(10))
        c.set_state(-.2,True,False,10)
        self.assertIn('hardware_error=true',c.state_problem(10.1))
        c.set_state(-.2,False,False,10)
        self.assertIsNone(c.state_problem(10.5))
        self.assertIn('desactualizado',c.state_problem(10.501))
        c.set_state(20,False,False,10)
        self.assertIn('límite configurado',c.state_problem(10.1))
        c.set_state(-.2,False,False,10)
        c.set_pose(0,0,0,10);c.set_quality(4,10);c.set_goal(5,-1);c.tick(10)
        c.set_state(-.2,True,False,10.1)
        stop=c.tick(10.1)
        self.assertIn('hardware_error=true',stop.status)
        self.assertIsNone(stop.target)  # No mantener usando encoder con fallo.
        self.assertIsNone(c.goal)
        c.set_state(-.2,False,False,10.2)
        self.assertIsNone(c.tick(10.2).target)  # No reanudar solo.

    def test_node_records_actual_flags_and_last_command_at_fault(self):
        import json,time
        with tempfile.TemporaryDirectory() as tmp:
            node=node_tests.NodeTests().make({'actuate':True},tmp)
            c=node.controller;t=time.monotonic()
            c.set_state(-.2,False,False,t);c.set_pose(0,0,0,t);c.set_quality(4,t);c.set_goal(5,-1)
            node.control()
            previous=c.last_sent
            c.set_state(-.2,True,False,time.monotonic())
            node.control()
            report=json.loads((Path(tmp)/'control_diagnostics/diagnostico_ultimo_bloqueo.json').read_text())
            self.assertTrue(report['state']['hardware_error'])
            self.assertEqual(report['previous_command_rad'],previous)
            self.assertIn('hardware_error=true',report['reason'])


if __name__=='__main__':unittest.main()
