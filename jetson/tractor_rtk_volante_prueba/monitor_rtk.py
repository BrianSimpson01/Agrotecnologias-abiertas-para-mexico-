#!/usr/bin/env python3
"""Monitor de solo lectura basado en la guía rtkros.docx del equipo."""
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from std_msgs.msg import Float64, UInt8


class Monitor(Node):
    def __init__(self):
        super().__init__('monitor_posicion_meta')
        self.position=self.goal=self.heading=self.quality=None
        self.create_subscription(Odometry,'/rtk/odom',self.position_cb,10)
        self.create_subscription(Point,'/rtk/goal_pose',self.goal_cb,10)
        self.create_subscription(Float64,'/rtk/heading_deg',self.heading_cb,10)
        self.create_subscription(UInt8,'/rtk/gga_quality',self.quality_cb,10)
        self.create_timer(1.0,self.show)

    def position_cb(self,msg):
        p=msg.pose.pose.position
        self.position=p.x,p.y,time.monotonic()

    def goal_cb(self,msg):
        self.goal=msg.x,msg.y

    def heading_cb(self,msg):
        self.heading=msg.data,time.monotonic()

    def quality_cb(self,msg):
        self.quality=msg.data

    def show(self):
        now=time.monotonic()
        print(f'\nCALIDAD GGA: {self.quality}',flush=True)
        if self.position:
            x,y,t=self.position
            print(f'ACTUAL: X={x:.3f} m, Y={y:.3f} m | edad={now-t:.1f} s',flush=True)
        else:
            print('ACTUAL: esperando RTK fijo y rumbo',flush=True)
        if self.goal:
            print(f'META: X={self.goal[0]:.3f} m, Y={self.goal[1]:.3f} m',flush=True)
        else:
            print('META: envía una meta nueva desde el mapa',flush=True)
        if self.heading:
            print(f'RUMBO CORREGIDO: {self.heading[0]:.2f}° | edad={now-self.heading[1]:.1f} s',flush=True)
        else:
            print('RUMBO: esperando lectura',flush=True)


def main():
    rclpy.init()
    node=Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':main()
