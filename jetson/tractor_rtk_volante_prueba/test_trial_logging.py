import csv
import math
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace as NS
import unittest

from analizar_csv import analyze
from diagnosticar_rumbo_csv import diagnose
from trial_logging import TrialCsv
import test_node_curved as node_tests


def pose(stamp=10, x=-45, y=-5, yaw=0):
    return NS(header=NS(frame_id='rtk_map',stamp=NS(sec=stamp,nanosec=0)),
        child_frame_id='gps_link',pose=NS(pose=NS(position=NS(x=x,y=y),
        orientation=NS(x=0,y=0,z=math.sin(yaw/2),w=math.cos(yaw/2)))))


class LoggingTests(unittest.TestCase):
    def test_distinct_source_stamps_only_and_all_phases_retained(self):
        with tempfile.TemporaryDirectory() as tmp:
            log=TrialCsv(tmp,{'lookahead_m':2})
            try:
                self.assertTrue(log.record((1,2),dict(phase='inactive',status='ESPERANDO')))
                self.assertFalse(log.record((1,2),dict(phase='tracking',lateral_m=0)))
                self.assertTrue(log.record((2,2),dict(phase='tracking',lateral_m=-.2)))
                self.assertFalse(log.record((1,2),dict(phase='tracking',lateral_m=.3)))
                with log.path.open() as file:rows=list(csv.DictReader(file))
                self.assertEqual(len(rows),2)
                self.assertEqual(rows[0]['phase'],'inactive')
                self.assertEqual(rows[1]['lateral_m'],'-0.2')
                self.assertTrue(log.path.with_suffix('.json').exists())
            finally:log.close()

    def test_goal_route_copies_do_not_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            log=TrialCsv(tmp,{})
            try:
                a=log.save_route({'poses':[[0,0,0]]},1)
                b=log.save_route({'poses':[[1,0,0]]},1)
                self.assertNotEqual(a,b)
                self.assertIn('0, 0, 0',a.read_text())
            finally:log.close()

    def test_default_lookahead_unchanged_and_override_applied(self):
        with tempfile.TemporaryDirectory() as tmp:
            params=dict(curved_mode=True,map_mode=True,supervised_motion=True,use_learned_range=True)
            a=node_tests.NodeTests().make(params,tmp)
            b=node_tests.NodeTests().make(dict(params,lookahead_m=2.0),tmp)
            try:
                self.assertEqual(a.cfg.lookahead_m,3)
                self.assertEqual(b.cfg.lookahead_m,2)
                self.assertEqual(b.topic,'/tractor/steering/preview')
                self.assertEqual(b.cfg.center_rad,-.2)
            finally:a.navigator.close();b.navigator.close()
            for bad in (False,'2',0,.49,6.01,float('nan')):
                with self.assertRaises(ValueError):node_tests.NodeTests().make(dict(params,lookahead_m=bad),tmp)

    def test_node_only_records_after_valid_pose_and_includes_sensor_point(self):
        with tempfile.TemporaryDirectory() as tmp:
            node=node_tests.NodeTests().make(dict(record_csv=True),tmp)
            try:
                path=node.csv_log.path
                node.control()
                node.on_pose(pose())
                node.control();node.control()
                node.on_pose(pose(stamp=11))
                node.control()
                with path.open() as file:rows=list(csv.DictReader(file))
                self.assertEqual(len(rows),2)
                self.assertEqual(rows[0]['child_frame_id'],'gps_link')
                self.assertEqual(rows[0]['mode'],'preview')
                self.assertEqual(rows[0]['lateral_m'],'')
                bad=pose(stamp=12);bad.header.frame_id='wrong'
                node.on_pose(bad);node.control()
                with path.open() as file:self.assertEqual(len(list(csv.DictReader(file))),2)
                self.assertFalse(node.command_pub.messages)
            finally:node.close_recording()

    def test_logger_disk_error_disables_recording_without_steering_commands(self):
        with tempfile.TemporaryDirectory() as tmp:
            node=node_tests.NodeTests().make(dict(record_csv=True),tmp)
            try:
                node.on_pose(pose())
                def broken(*a):raise OSError('disk full')
                node.csv_log.record=broken
                node.control()
                self.assertIsNone(node.csv_log)
                self.assertFalse(node.command_pub.messages)
                self.assertTrue(any('REGISTRO CSV INTERRUMPIDO' in x for x in node.log.messages))
            finally:node.close_recording()

    def test_analyzer_keeps_bias_and_large_errors_and_separates_goals(self):
        with tempfile.TemporaryDirectory() as tmp:
            log=TrialCsv(tmp,{})
            try:
                for i,(goal,e,speed,mode) in enumerate([
                    (1,-.1,.1,'actuation'),(1,-.2,.1,'actuation'),
                    (1,0,0,'actuation'),(2,.4,.1,'actuation'),(3,0,.1,'preview')]):
                    log.record((i,0),dict(mode=mode,phase='tracking',goal_id=goal,route_id=goal,
                        GGA=4,hardware_error=False,received_monotonic_s=i,
                        speed_GPS_est_m_s=speed,lateral_m=e))
                report=analyze(log.path)
                self.assertEqual(len(report['goals']),2)
                one,two=report['goals']
                self.assertEqual(one['n'],2)
                self.assertAlmostEqual(one['RMSE_cm'],math.sqrt(.025)*100)
                self.assertAlmostEqual(one['P95_cm'],19.5)
                self.assertEqual(two['maximo_absoluto_cm'],40)
            finally:log.close()

    def test_manual_heading_diagnostic_detects_bias_and_rejects_navigation(self):
        with tempfile.TemporaryDirectory() as tmp:
            log=TrialCsv(tmp,{})
            try:
                for i in range(101):
                    log.record((i,0),dict(mode='preview',goal_id=0,GGA=4,pose_age_s=0,
                        quality_age_s=0,speed_GPS_est_m_s=.1,x_m=.1*i,y_m=0,
                        yaw_ENU_rad=math.radians(3)))
                d=diagnose(log.path)
                self.assertAlmostEqual(d['reported_yaw_minus_course_deg'],3)
                self.assertAlmostEqual(d['distance_m'],10)
                log.record((102,0),dict(mode='actuation',goal_id=1))
                with self.assertRaisesRegex(ValueError,'SIN metas'):diagnose(log.path)
            finally:log.close()

    def test_active_tracking_and_fault_are_recorded_without_masking_fault(self):
        with tempfile.TemporaryDirectory() as tmp:
            node=node_tests.NodeTests().make(dict(record_csv=True,actuate=True),tmp)
            try:
                path=node.csv_log.path
                node.on_pose(pose(stamp=10,x=0,y=0))
                now=time.monotonic()
                node.controller.set_state(-.2,False,False,now)
                node.controller.set_quality(4,now)
                node.on_goal(NS(x=5,y=1))
                node.control()
                self.assertTrue(node.command_pub.messages)
                node.on_pose(pose(stamp=11,x=0,y=0))
                node.controller.set_state(-.2,True,False,time.monotonic())
                count=len(node.command_pub.messages)
                node.control()
                self.assertEqual(len(node.command_pub.messages),count)
                self.assertIsNone(node.controller.goal)
                with path.open() as file:rows=list(csv.DictReader(file))
                self.assertEqual(rows[0]['phase'],'tracking')
                self.assertEqual(rows[1]['phase'],'inactive')
                self.assertEqual(rows[1]['hardware_error'],'True')
                self.assertIn('hardware_error=true',rows[1]['status'])
            finally:node.close_recording()


if __name__=='__main__':unittest.main()
