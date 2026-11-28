#!/usr/bin/env python3
"""Publica una meta de prueba a 2–6 m al frente usando una pose RTK reciente.

Uso: python3 meta_adelante.py 4.0. Se ejecuta con el tractor detenido.
"""
import math
import sys
import time
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8


def main():
    distance = float(sys.argv[1]) if len(sys.argv) == 2 else 4.0
    if not math.isfinite(distance) or not 2.0 <= distance <= 6.0:
        raise SystemExit('Indica una distancia entre 2 y 6 metros.')
    rclpy.init(args=[])
    node = rclpy.create_node('meta_frente_tractor')
    pub = node.create_publisher(Point, '/rtk/goal_pose', 10)
    pose = quality = None

    def receive_pose(msg):
        nonlocal pose
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        n2 = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        if (msg.header.frame_id != 'rtk_map' or not
                all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w))
                or not .9 <= n2 <= 1.1):
            pose = None
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y)/n2, 1-2*(q.y*q.y+q.z*q.z)/n2)
        pose = p.x, p.y, yaw, time.monotonic()

    def receive_quality(msg):
        nonlocal quality
        quality = msg.data, time.monotonic()

    node.create_subscription(Odometry, '/rtk/odom', receive_pose, 1)
    node.create_subscription(UInt8, '/rtk/gga_quality', receive_quality, 1)
    try:
        deadline = time.monotonic()+8
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if (pose and quality and quality[0]==4 and now-pose[3]<1.5
                    and now-quality[1]<1.5 and pub.get_subscription_count()>0):
                x, y, yaw, _ = pose
                goal = Point(x=x+distance*math.cos(yaw), y=y+distance*math.sin(yaw))
                pub.publish(goal)
                node.get_logger().info(
                    f'Meta de prueba a {distance:.2f} m al frente: '
                    f'X={goal.x:.3f} m, Y={goal.y:.3f} m. No se ordena avance.')
                deadline_ack = time.monotonic()+1
                while rclpy.ok() and time.monotonic()<deadline_ack:
                    rclpy.spin_once(node, timeout_sec=.1)
                return
        raise SystemExit('No se envió meta: falta RTK fijo reciente o un suscriptor de metas.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
