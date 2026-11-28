"""Ejecuta la clase del nodo con adaptadores ROS de prueba; ROS real no instalado."""
import ast
import json
import math
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from control_core import Controller, MotionSupervisor, Settings, wheel_bounds
from curved_navigation import Fence, Planner, Navigator
from trial_logging import TrialCsv


class Log:
    def __init__(self): self.messages=[]
    def info(self,s): self.messages.append(s)
    warning=info


class Pub:
    def __init__(self,topic): self.topic,self.messages=topic,[]
    def publish(self,msg): self.messages.append(msg)


class FakeNode:
    parameters={}
    def __init__(self,*a): self.log=Log()
    def declare_parameter(self,name,default): return SimpleNamespace(value=self.parameters.get(name,default))
    def create_publisher(self,type_,topic,depth): return Pub(topic)
    def create_subscription(self,*a): pass
    def create_timer(self,*a): pass
    def get_logger(self): return self.log
    def count_publishers(self,*a): return 1


class NodeTests(unittest.TestCase):
    def make(self,parameters,tmp):
        source=Path(__file__).with_name('rtk_volante_prueba.py')
        tree=ast.parse(source.read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        def test_path(p):
            path=Path(p)
            if str(path).startswith('/ws/mapa/'):
                return Path(tmp)/path.relative_to('/ws/mapa')
            if str(path).startswith('/ws/tractor_rtk_volante_prueba/'):
                return Path(tmp)/'control_diagnostics'/path.relative_to('/ws/tractor_rtk_volante_prueba')
            return path
        FakeNode.parameters={'record_csv':False, **parameters}
        env=dict(Node=FakeNode,math=math,json=json,time=time,Path=test_path,__file__=str(source),
                 Controller=Controller,MotionSupervisor=MotionSupervisor,Settings=Settings,TrialCsv=TrialCsv,
                 wheel_bounds=wheel_bounds,Fence=Fence,Planner=Planner,Navigator=Navigator,
                 ActuatorCommand=SimpleNamespace,ActuatorState=object,Odometry=object,
                 Point=object,UInt8=object,QoSProfile=lambda **k:None)
        exec(compile(ast.Module(body=[cls],type_ignores=[]),str(source),'exec'),env)
        return env['RtkVolante']()

    def test_preview_never_targets_real_topic_and_exports_review(self):
        with tempfile.TemporaryDirectory() as tmp:
            node=self.make(dict(curved_mode=True,map_mode=True,supervised_motion=True,
                                use_learned_range=True,actuate=False),tmp)
            try:
                self.assertEqual(node.topic,'/tractor/steering/preview')
                self.assertEqual(node.cfg.learned_limit_rad,7.921988)
                c=node.controller
                now=time.monotonic()
                for t in (now-2,now-1,now):node.motion.observe_pose(-45,-5,t)
                c.set_pose(-45,-5,0,now)
                c.set_state(.055,False,False,now)
                c.set_quality(4,now)
                c.set_goal(-30,10)
                node.control()
                node.navigator.future.result(timeout=15)
                now=time.monotonic()
                c.set_pose(-45,-5,0,now)
                c.set_state(.055,False,False,now)
                c.set_quality(4,now)
                node.control()
                data=json.loads((Path(tmp)/'static/ruta_curva.json').read_text())
                self.assertFalse(data['actuate'])
                self.assertEqual(data['vehicle_radius_m'],3.0)
                self.assertTrue((Path(tmp)/'static/ruta_curva.html').exists())
                self.assertTrue(node.command_pub.messages)
                self.assertTrue(any('RUTA CALCULADA' in s for s in node.log.messages))
                node.on_goal(SimpleNamespace(x=-40,y=10))
                self.assertIsNone(c.navigator.route)
                self.assertIsNone(c.last_sent)  # Reinicia rampa después de mantener posición.
            finally:
                node.navigator.close()

    def test_legacy_mode_and_bad_curve_configurations(self):
        with tempfile.TemporaryDirectory() as tmp:
            n=self.make(dict(actuate=True,map_mode=True,supervised_motion=True,use_learned_range=True),tmp)
            self.assertIsNone(n.navigator)
            self.assertEqual(n.topic,'/tractor/steering/cmd')
            for params in [dict(curved_mode=True),
                           dict(curved_mode=True,map_mode=True,supervised_motion=True,
                                use_learned_range=True,planning_radius_m=1.0)]:
                with self.assertRaises(ValueError):self.make(params,tmp)


if __name__=='__main__': unittest.main()
