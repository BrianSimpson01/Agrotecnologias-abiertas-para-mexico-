#!/usr/bin/env python3
"""RTK -> dirección: prueba estacionaria o navegación con avance manual.

Por defecto publica SOLO en /tractor/steering/preview.
Para accionar únicamente el volante: --ros-args -p actuate:=true
Para la primera navegación supervisada añadir: -p supervised_motion:=true
No publica en /cmd_vel y no controla avance, embrague, acelerador ni freno.
"""
import math
import json
import signal
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt8
from tractor_interfaces.msg import ActuatorCommand, ActuatorState

from control_core import Controller, MotionSupervisor, Settings, wheel_bounds
from curved_navigation import Fence, Planner, Navigator
from trial_logging import TrialCsv


class RtkVolante(Node):
    def __init__(self):
        super().__init__('rtk_volante_prueba')
        self.actuate = self.declare_parameter('actuate', False).value
        if not isinstance(self.actuate, bool):
            raise ValueError('actuate debe ser true o false.')
        max_wheel = self.declare_parameter('max_wheel_deg', 8.0).value
        max_shaft_rate = self.declare_parameter('max_shaft_rate', 0.50).value
        learned_limit = self.declare_parameter('learned_limit_rad', 7.921988).value
        center_rad = self.declare_parameter('center_rad', -0.2).value
        positive_shaft_is_right = self.declare_parameter('positive_shaft_is_right', False).value
        self.curved_mode = self.declare_parameter('curved_mode', False).value
        if not isinstance(self.curved_mode, bool):
            raise ValueError('curved_mode debe ser true o false.')
        self.use_learned_range = self.declare_parameter('use_learned_range', False).value
        self.map_mode = self.declare_parameter('map_mode', False).value
        self.supervised_motion = self.declare_parameter('supervised_motion', False).value
        if not isinstance(self.supervised_motion, bool):
            raise ValueError('supervised_motion debe ser true o false.')
        if not isinstance(self.map_mode, bool) or not isinstance(self.use_learned_range, bool):
            raise ValueError('map_mode y use_learned_range deben ser true o false.')
        if self.map_mode and not self.supervised_motion:
            raise ValueError('map_mode necesita supervised_motion:=true.')
        if self.curved_mode and not (self.map_mode and self.supervised_motion and self.use_learned_range):
            raise ValueError('curved_mode requiere map_mode, supervised_motion y use_learned_range.')
        if self.supervised_motion and not self.actuate and not self.curved_mode:
            raise ValueError('Para navegación supervisada utiliza también actuate:=true.')
        default_lookahead = 3.0 if self.curved_mode else (4.0 if self.map_mode else 2.0)
        lookahead = self.declare_parameter('lookahead_m', default_lookahead).value
        if (isinstance(lookahead, bool) or not isinstance(lookahead, (int, float))
                or not math.isfinite(lookahead) or not 0.5 <= lookahead <= 6.0):
            raise ValueError('lookahead_m debe estar entre 0.5 y 6.0 m.')
        self.cfg = Settings.for_steering(center_rad=center_rad,
                            positive_shaft_is_right=positive_shaft_is_right,
                            max_wheel_deg=max_wheel, max_shaft_rate=max_shaft_rate,
                            learned_limit_rad=learned_limit, curved_guidance=self.curved_mode,
                            track_actuator=self.actuate,
                            path_guidance=self.supervised_motion,
                            use_learned_range=self.use_learned_range,
                            lookahead_m=float(lookahead))
        self.motion = MotionSupervisor(map_mode=self.map_mode)
        self.stop_notice = None
        self.controller = Controller(self.cfg)
        self.navigator = None
        self.saved_route = None
        self.diagnostic_file=self.declare_parameter('diagnostic_file',
            '/ws/tractor_rtk_volante_prueba/diagnostico_ultimo_bloqueo.json').value
        if not isinstance(self.diagnostic_file,str) or not self.diagnostic_file.strip():
            raise ValueError('diagnostic_file debe ser una ruta de texto no vacía.')
        if self.curved_mode:
            fence_file = self.declare_parameter('fence_file', str(Path(__file__).with_name('terreno_ibero.json'))).value
            radius = self.declare_parameter('planning_radius_m', 12.0).value
            envelope = self.declare_parameter('vehicle_radius_m', 3.0).value
            planning_budget = self.declare_parameter('planning_budget_s', 8.0).value
            low, high = wheel_bounds(self.cfg)
            model_min_radius = self.cfg.wheelbase_m/math.tan(min(-low, high))
            if radius < model_min_radius:
                raise ValueError(f'planning_radius_m menor que el permitido por el modelo: {model_min_radius:.2f} m.')
            self.navigator = Navigator(Planner(Fence.load(fence_file), radius, envelope,
                                               budget_s=planning_budget))
            self.controller.navigator = self.navigator
            self.get_logger().info(
                f'RUTAS CURVAS dentro de geocerca Ibero: radio de diseño {radius:g} m; '
                f'envolvente {envelope:g} m; margen 0.75 m y reserva lateral 0.50 m. '
                'Radio de diseño provisional; la geometría real debe verificarse en campo.')
        self.topic = '/tractor/steering/cmd' if self.actuate else '/tractor/steering/preview'
        self.command_pub = self.create_publisher(ActuatorCommand, self.topic, 1)
        self.last_pose_meta = None
        self.goal_id = 0
        self.route_id = 0
        self.csv_log = None
        record_csv = self.declare_parameter('record_csv', True).value
        if not isinstance(record_csv, bool):
            raise ValueError('record_csv debe ser true o false.')
        log_directory = self.declare_parameter('log_directory',
            '/ws/tractor_rtk_volante_prueba/registros').value
        if not isinstance(log_directory, str) or not log_directory.strip():
            raise ValueError('log_directory debe ser una ruta de texto.')
        if record_csv:
            try:
                self.csv_log = TrialCsv(Path(log_directory), dict(
                    self.cfg.__dict__, actuate=self.actuate, map_mode=self.map_mode,
                    planning_radius_m=self.navigator.planner.radius if self.navigator else None))
                self.get_logger().info(f'REGISTRO CSV: {self.csv_log.path}')
            except OSError as error:
                self.get_logger().warning(f'No se pudo iniciar el registro CSV: {error}')
        self.get_logger().info(f'Anticipación de seguimiento: {self.cfg.lookahead_m:.2f} m. '
                               'Ajuste experimental; precisión física pendiente de medir.')
        qos = QoSProfile(depth=1)  # Reliable / volatile: compatible con el paquete recibido.
        self.create_subscription(Odometry, '/rtk/odom', self.on_pose, qos)
        self.create_subscription(Point, '/rtk/goal_pose', self.on_goal, qos)
        self.create_subscription(UInt8, '/rtk/gga_quality', self.on_quality, qos)
        self.create_subscription(ActuatorState, '/tractor/steering/state', self.on_state, qos)
        self.create_timer(0.2, self.control)
        self.last_log = -math.inf
        self.last_status = ''
        mode = 'REAL: ACCIONA SOLO VOLANTE' if self.actuate else 'CÁLCULO: SIN ACCIONAR VOLANTE'
        if self.supervised_motion:
            mode = ('NAVEGACIÓN SUPERVISADA' if self.actuate else 'PREVISUALIZACIÓN SIN ACCIONAR') + ': AVANCE Y FRENO MANUALES'
            instructions = ('Selecciona una meta con el tractor detenido y homing completado. '
                            + ('Mapa: ruta curva dentro del polígono; sin marcha atrás. '
                               if self.curved_mode else
                               'Mapa: metas de 2 a 30 m; SIN RECHAZO POR ANGULO DE RUMBO. '
                               'Seguimiento hacia delante; sin maniobras de retroceso. '
                             if self.map_mode else 'Meta entre 2 y 6 m, a menos de 5 grados del frente. ')
                            +
                            'El conductor debe frenar ante ALTO MANUAL o META ALCANZADA.')
        else:
            instructions = 'Prueba con tractor inmovilizado, motor del tractor apagado y homing completado.'
        self.get_logger().info(f'VERSION 7.2-rutas-diagnostico | {mode}. Salida {self.topic}. {instructions}')
        self.get_logger().info(
            f'Rampa ROS del volante: {self.cfg.max_shaft_rate:.3f} rad/s; '
            'firmware revisado hasta 400 pulsos/s con rampa propia. '
            f'Margen de seguimiento conservado: {self.cfg.max_tracking_error_rad:.2f} rad. '
            f'Consigna recta ROS {self.cfg.center_rad:+.3f} rad en la referencia absoluta del encoder.')
        direction = 'derecha' if positive_shaft_is_right else 'izquierda'
        self.get_logger().info(
            f'CALIBRACIÓN ROS: centro {self.cfg.center_rad:+.3f} rad; aumentar target_pos gira a {direction}. '
            'Pendientes angulares heredadas de V7: estimación provisional, falta volver a medir llantas. '
            'No se cambia el cero del encoder ni el firmware; tras el home verificar el centro físico.')
        if self.use_learned_range:
            edge = self.cfg.learned_limit_rad-self.cfg.edge_guard_rad
            self.get_logger().info(
                f'SIN TOPE DE PRUEBA DE 8 GRADOS | consigna de eje entre {-edge:+.6f} y {edge:+.6f} rad. '
                f'Centro ROS {self.cfg.center_rad:+.3f} rad; eje creciente gira a {direction}. '
                'Ángulos estimados con el modelo angular heredado; no medidos de nuevo.')
        else:
            self.get_logger().info(
                f'Centro ROS {self.cfg.center_rad:+.3f} rad; eje creciente gira a {direction}; '
                f'límite configurado ±{self.cfg.learned_limit_rad:.6f} rad; '
                f'tope de prueba ajustable ±{self.cfg.max_wheel_deg:g}° de rueda calculada; '
                'modelo angular heredado por lado; pendiente volver a medir.')

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if (msg.header.frame_id != 'rtk_map' or not all(math.isfinite(v) for v in values)
                or not 0.9 <= norm2 <= 1.1):
            self.controller.pose = None
            self.last_pose_meta = None
            return
        norm = math.sqrt(norm2)
        x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
        yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
        # El quaternion recibido YA incluye -92.58° y conversión brújula -> ENU.
        self.controller.set_pose(p.x, p.y, yaw, time.monotonic())
        self.motion.observe_pose(p.x, p.y, time.monotonic())
        stamp = getattr(msg.header, 'stamp', None)
        self.last_pose_meta = None if stamp is None else {
            'stamp': (int(stamp.sec), int(stamp.nanosec)),
            'received_monotonic_s': self.controller.pose[3],
            'frame_id': msg.header.frame_id,
            'child_frame_id': getattr(msg, 'child_frame_id', ''),
        }


    def on_goal(self, msg):
        self.goal_id += 1
        self.motion.reset_goal()
        self.stop_notice = None
        if self.curved_mode and self.controller.last_sent is not None:
            # Sustituir una consigna anterior mientras se prepara la ruta nueva.
            hold = self.controller.block('CAMBIO DE META', time.monotonic())
            if hold.target is not None and self.count_publishers('/tractor/steering/cmd') <= 1:
                self.publish_target(hold.target)
        if not self.controller.set_goal(msg.x, msg.y):
            self.get_logger().warning('Meta inválida: se cancela la anterior.')
        else:
            self.get_logger().info(f'Meta recibida: este={msg.x:.3f} m, norte={msg.y:.3f} m')

    def on_quality(self, msg):
        self.controller.set_quality(msg.data, time.monotonic())

    def on_state(self, msg):
        self.controller.set_state(msg.current_pos, msg.hardware_error,
                                  msg.limit_switch_hit, time.monotonic())

    def publish_target(self, target):
        cmd = ActuatorCommand()
        cmd.target_pos = float(target)
        # El firmware revisado ignora estos dos campos. No representan avance.
        cmd.velocity = 0.0
        cmd.acceleration = 0.0
        self.command_pub.publish(cmd)

    def control(self):
        now = time.monotonic()
        previous_goal=self.controller.goal
        previous_command=self.controller.last_sent
        if self.actuate and self.count_publishers('/tractor/steering/cmd') > 1:
            decision = self.controller.block('BLOQUEADO: hay otro publicador de dirección', now)
            # No competir publicando una parada contra otro controlador.
            decision.target = None
        else:
            reason = self.motion.evaluate(self.controller, now) if self.supervised_motion else None
            decision = self.controller.block(reason, now) if reason else self.controller.tick(now)
        if previous_goal is not None and self.controller.goal is None and 'META ALCANZADA' not in decision.status:
            c=self.controller
            report={'captured_monotonic_s':now,'reason':decision.status,
                    'goal_xy':previous_goal,'previous_command_rad':previous_command,
                    'state':None if c.state is None else {
                        'current_pos':c.state[0],'hardware_error':c.state[1],
                        'limit_switch_hit':c.state[2],'age_s':now-c.state[3]},
                    'pose':None if c.pose is None else {
                        'x':c.pose[0],'y':c.pose[1],'yaw_ENU_rad':c.pose[2],
                        'age_s':now-c.pose[3]},
                    'gga':None if c.quality is None else {
                        'quality':c.quality[0],'age_s':now-c.quality[1]},
                    'speed_GPS_est_m_s':self.motion.speed(now),
                    'center_rad':c.cfg.center_rad,'learned_limit_rad':c.cfg.learned_limit_rad}
            try:
                output=Path(self.diagnostic_file)
                output.parent.mkdir(parents=True,exist_ok=True)
                temporary=output.with_suffix('.tmp')
                temporary.write_text(json.dumps(report,indent=2),encoding='utf-8')
                temporary.replace(output)
            except OSError as error:
                self.get_logger().warning(f'No se pudo guardar diagnóstico del bloqueo: {error}')
        if self.navigator is not None and self.navigator.route is not None and self.saved_route is not self.navigator.route:
            route = self.navigator.route
            self.saved_route = route
            self.route_id += 1
            direct=math.hypot(route.poses[-1][0]-route.poses[0][0],route.poses[-1][1]-route.poses[0][1])
            self.get_logger().info(f'RUTA CALCULADA: {route.kind}; longitud {route.length:.2f} m; '
                                  f'distancia directa {direct:.2f} m; mejor alternativa comparada; '
                                  'no se garantiza el óptimo global continuo.')
            try:
                output = Path('/ws/mapa/static/ruta_curva.json')
                output.parent.mkdir(parents=True, exist_ok=True)
                snapshot = {
                    'frame_id': 'rtk_map', 'type': route.kind, 'length_m': route.length,
                    'poses_xy_yaw': route.poses,
                    'fence_xy': self.navigator.planner.fence.vertices,
                    'vehicle_radius_m': self.navigator.planner.envelope,
                    'margin_m': self.navigator.planner.margin,
                    'tracking_reserve_m': self.navigator.planner.tracking,
                    'planning_radius_m': self.navigator.planner.radius,
                    'actuate': self.actuate, 'provisional_kinematic_model': True,
                    'search_info':route.search_info,
                    'steering_center_rad':self.cfg.center_rad,
                    'positive_shaft_is_right':self.cfg.right_shaft_rad>self.cfg.center_rad,
                    'lookahead_m':self.cfg.lookahead_m
                }
                output.with_suffix('.tmp').write_text(json.dumps(snapshot), encoding='utf-8')
                output.with_suffix('.tmp').replace(output)
                output.with_name('ruta_curva.html').write_text(
                    Path(__file__).with_name('ruta_curva.html').read_text(encoding='utf-8'), encoding='utf-8')
                if self.csv_log is not None:
                    self.csv_log.save_route(snapshot, self.goal_id)
            except OSError as error:
                self.get_logger().warning(f'No se pudo guardar la ruta para revisión: {error}')
        if self.supervised_motion:
            if decision.plan is not None:
                remaining = decision.plan.remaining_m if decision.plan.remaining_m is not None else decision.plan.distance_m
                if remaining <= 1.0:
                    decision.status = 'APROXIMACIÓN: REDUCE AVANCE MANUAL; prepárate a frenar'
                elif abs(self.controller.state[0]-decision.plan.shaft_rad) <= 0.05:
                    decision.status = 'DIRECCIÓN PREPARADA: avance manual muy lento hacia la meta'
                else:
                    decision.status = 'AJUSTANDO DIRECCIÓN: espera detenido si aún no iniciaste el avance'
            elif self.controller.goal is None and decision.status != 'ESPERANDO una meta nueva del mapa':
                self.stop_notice = 'ALTO MANUAL / FRENA EL CONDUCTOR | ' + decision.status
            if self.stop_notice is not None and self.controller.goal is None:
                decision.status = self.stop_notice
        if decision.target is not None:
            self.publish_target(decision.target)
        self.record_sample(decision, now, previous_goal)
        if decision.status != self.last_status or now - self.last_log >= 1.0:
            self.last_log, self.last_status = now, decision.status
            c = self.controller
            quality = c.quality[0] if c.quality else '-'
            state = f'{c.state[0]:+.4f}' if c.state else '-'
            text = f'{decision.status} | GGA={quality} | actual_eje={state} rad'
            if c.state is not None:
                text+=(f' | estado_edad={now-c.state[3]:.3f} s'
                       f' | hw_error={str(c.state[1]).lower()}'
                       f' | limite_activo={str(c.state[2]).lower()}')
            if decision.plan is not None:
                p = decision.plan
                text += (f' | distancia={p.distance_m:.2f} m'
                         f' | error_rumbo={math.degrees(p.heading_error_rad):+.2f}°'
                         f' | rueda_calc={math.degrees(p.wheel_rad):+.2f}°'
                         f' | objetivo_eje={p.shaft_rad:+.4f} rad'
                         f' | rampa_eje={c.last_target:+.4f} rad'
                         f' | v_REF={p.speed_reference:.3f} m/s (NO MEDIDA NI ENVIADA)')
                if self.supervised_motion:
                    text += f' | lateral={p.cross_track_m:+.3f} m'
                if p.remaining_m is not None:
                    text += f' | recorrido_pendiente={p.remaining_m:.2f} m'
                lower_ref, upper_ref = sorted((self.cfg.left_shaft_rad, self.cfg.right_shaft_rad))
                if not lower_ref <= p.shaft_rad <= upper_ref:
                    text += ' | ANGULO_RUEDA_EXTRAPOLADO: falta medición en este rango'
            if self.supervised_motion:
                speed = self.motion.speed(now)
                text += f' | v_GPS_est={speed:.3f} m/s' if speed is not None else ' | v_GPS_est=esperando'
            if decision.hold:
                text += ' | se solicita mantener la posición medida'
            self.get_logger().info(text)

    def record_sample(self, decision, now, goal):
        c = self.controller
        meta = self.last_pose_meta
        if self.csv_log is None or meta is None or c.pose is None:
            return
        plan = decision.plan
        row = dict(received_monotonic_s=meta['received_monotonic_s'],
            control_monotonic_s=now, mode='actuation' if self.actuate else 'preview',
            goal_id=self.goal_id, route_id=self.route_id,
            frame_id=meta['frame_id'], child_frame_id=meta['child_frame_id'],
            x_m=c.pose[0], y_m=c.pose[1], yaw_ENU_rad=c.pose[2], pose_age_s=now-c.pose[3],
            GGA=c.quality[0] if c.quality else '', quality_age_s=now-c.quality[1] if c.quality else '',
            speed_GPS_est_m_s=self.motion.speed(now),
            current_shaft_rad=c.state[0] if c.state else '',
            state_age_s=now-c.state[3] if c.state else '',
            hardware_error=c.state[1] if c.state else '',
            limit_switch_hit=c.state[2] if c.state else '',
            goal_x_m=goal[0] if goal else '', goal_y_m=goal[1] if goal else '',
            phase='tracking' if plan is not None else 'inactive', status=decision.status,
            lateral_m=plan.cross_track_m if plan is not None else '',
            remaining_m=plan.remaining_m if plan is not None else '',
            distance_goal_m=plan.distance_m if plan is not None else '',
            wheel_est_rad=plan.wheel_rad if plan is not None else '',
            shaft_desired_rad=plan.shaft_rad if plan is not None else '',
            shaft_command_rad=c.last_sent, lookahead_m=self.cfg.lookahead_m)
        try:
            self.csv_log.record(meta['stamp'], row)
        except OSError as error:
            self.get_logger().warning(f'REGISTRO CSV INTERRUMPIDO: {error}. Se desactiva el registro.')
            self.close_recording()

    def close_recording(self):
        if self.csv_log is not None:
            try:
                self.csv_log.close()
            except OSError as error:
                self.get_logger().warning(f'No se pudo cerrar el CSV: {error}')
            self.csv_log = None

    def request_hold(self):
        decision = self.controller.block('CIERRE DEL NODO', time.monotonic())
        if decision.target is not None and self.count_publishers('/tractor/steering/cmd') <= 1:
            self.publish_target(decision.target)
            # Mejor esfuerzo: no sustituye P ni una parada física.
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    # Permite intentar una consigna de mantenimiento antes de cerrar por Ctrl+C.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stopping = False

    def stop_requested(_signum, _frame):
        nonlocal stopping
        stopping = True

    previous = signal.signal(signal.SIGTERM, stop_requested)
    try:
        node = RtkVolante()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.request_hold()
            if node.navigator is not None:
                node.navigator.close()
            node.close_recording()
            node.destroy_node()
        signal.signal(signal.SIGTERM, previous)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
