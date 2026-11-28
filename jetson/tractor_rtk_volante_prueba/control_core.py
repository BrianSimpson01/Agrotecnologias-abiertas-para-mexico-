"""Cálculo y supervisión de pruebas de dirección y avance manual.

No controla la tracción ni mide ángulo de rueda. V7.1 transporta el modelo
angular anterior al centro/sentido observado; requiere nueva medición física.
"""
import math
from collections import deque
from dataclasses import dataclass


# Techo teórico del firmware revisado: 400 pulsos/s, driver 800, reducción 3:1.
# No equivale a una velocidad garantizada: hay rampa y tiempo de ejecución.
FIRMWARE_MAX_SHAFT_RATE = 400.0 * 2.0 * math.pi / (800.0 * 3.0)


@dataclass(frozen=True)
class Settings:
    wheelbase_m: float = 1.56
    center_rad: float = 0.055
    learned_limit_rad: float = 7.921988
    right_shaft_rad: float = 2.3
    right_wheel_deg: float = 8.68
    left_shaft_rad: float = -2.3
    left_wheel_deg: float = 12.16
    max_wheel_deg: float = 8.0
    max_shaft_rate: float = 0.50
    max_age_s: float = 1.5
    state_age_s: float = 0.5
    max_tracking_error_rad: float = 0.30
    command_deadband_rad: float = 0.02
    arrival_m: float = 0.25
    kp_linear: float = 0.5
    kp_angular: float = 1.2
    max_reference_speed: float = 0.20
    track_actuator: bool = False
    path_guidance: bool = False
    lookahead_m: float = 2.0
    use_learned_range: bool = False
    edge_guard_rad: float = 0.02
    curved_guidance: bool = False

    @classmethod
    def for_steering(cls, center_rad=-0.2, positive_shaft_is_right=False, **kwargs):
        """Transporta las pendientes antiguas al centro/sentido observados.

        Los ángulos de 8.68/12.16 grados NO son nuevas mediciones. Se conservan
        sus pendientes respecto al antiguo centro +0.055; los nuevos puntos
        de eje son referencias del modelo provisional, no puntos medidos.
        Settings() mantiene la referencia V7 para regresión y comparación.
        """
        if (isinstance(center_rad, bool) or not isinstance(center_rad, (int, float))
                or not math.isfinite(center_rad)):
            raise ValueError('center_rad debe ser un número finito de radianes absolutos.')
        if not isinstance(positive_shaft_is_right, bool):
            raise ValueError('positive_shaft_is_right debe ser true o false.')
        reference = cls()
        direction = 1.0 if positive_shaft_is_right else -1.0
        right_span = reference.right_shaft_rad-reference.center_rad
        left_span = reference.center_rad-reference.left_shaft_rad
        return cls(center_rad=float(center_rad),
                   right_shaft_rad=center_rad+direction*right_span,
                   left_shaft_rad=center_rad-direction*left_span, **kwargs)

    def __post_init__(self):
        if (isinstance(self.max_shaft_rate, bool)
                or not isinstance(self.max_shaft_rate, (int, float))
                or not 0 < self.max_shaft_rate <= FIRMWARE_MAX_SHAFT_RATE):
            raise ValueError('max_shaft_rate debe ser positivo y no superar '
                             f'{FIRMWARE_MAX_SHAFT_RATE:.6f} rad/s de volante '
                             '(techo teórico del firmware revisado).')
        values = [v for v in self.__dict__.values() if not isinstance(v, bool)]
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Los parámetros deben ser finitos.')
        if not (0 < self.max_wheel_deg <= min(self.right_wheel_deg, self.left_wheel_deg)):
            raise ValueError('El giro debe quedar dentro de las mediciones por lado.')
        if not 0 < self.edge_guard_rad < self.learned_limit_rad-max(
                abs(self.left_shaft_rad), abs(self.right_shaft_rad)):
            raise ValueError('Revisa el resguardo del recorrido aprendido.')
        if not (min(self.left_shaft_rad, self.right_shaft_rad) < self.center_rad
                < max(self.left_shaft_rad, self.right_shaft_rad)):
            raise ValueError('Revisa el centro y los puntos de calibración.')
        if max(abs(self.left_shaft_rad), abs(self.right_shaft_rad)) >= self.learned_limit_rad:
            raise ValueError('La calibración supera el límite aprendido.')
        for name in ('wheelbase_m', 'max_shaft_rate', 'max_age_s', 'state_age_s',
                     'max_tracking_error_rad', 'command_deadband_rad', 'arrival_m',
                     'kp_linear', 'kp_angular', 'max_reference_speed', 'lookahead_m'):
            if getattr(self, name) <= 0:
                raise ValueError(f'{name} debe ser positivo.')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def shaft_to_wheel(shaft_rad, cfg):
    """Estimación inversa por lado según las referencias del modelo provisional."""
    offset = shaft_rad-cfg.center_rad
    right_span = cfg.right_shaft_rad-cfg.center_rad
    if offset*right_span >= 0:
        return -math.radians(offset/right_span*cfg.right_wheel_deg)
    return math.radians(offset/(cfg.left_shaft_rad-cfg.center_rad)*cfg.left_wheel_deg)


def wheel_bounds(cfg):
    if cfg.use_learned_range:
        edge = cfg.learned_limit_rad-cfg.edge_guard_rad
        return tuple(sorted((shaft_to_wheel(edge, cfg), shaft_to_wheel(-edge, cfg))))
    return -math.radians(cfg.max_wheel_deg), math.radians(cfg.max_wheel_deg)


def bound_wheel(wheel_rad, cfg):
    lower, upper = wheel_bounds(cfg)
    return max(lower, min(upper, wheel_rad))


def wheel_to_shaft(wheel_rad, cfg):
    """Rueda positiva = izquierda ROS; sentido de eje según las referencias."""
    if not math.isfinite(wheel_rad):
        raise ValueError('Ángulo inválido.')
    degrees = math.degrees(bound_wheel(wheel_rad, cfg))
    if degrees >= 0:
        target = cfg.center_rad + degrees / cfg.left_wheel_deg * (
            cfg.left_shaft_rad - cfg.center_rad)
    else:
        target = cfg.center_rad + (-degrees) / cfg.right_wheel_deg * (
            cfg.right_shaft_rad - cfg.center_rad)
    edge = cfg.learned_limit_rad-(cfg.edge_guard_rad if cfg.use_learned_range else 0.0)
    return max(-edge, min(edge, target))


@dataclass(frozen=True)
class Plan:
    distance_m: float
    heading_error_rad: float
    speed_reference: float
    yaw_rate_reference: float
    wheel_rad: float
    shaft_rad: float
    cross_track_m: float = 0.0
    remaining_m: object = None


def calculate_plan(pose, goal, cfg):
    """Conserva el control P de goto_point y limita la curvatura de la prueba."""
    x, y, yaw = pose
    gx, gy = goal
    if not all(math.isfinite(v) for v in (*pose, *goal)):
        raise ValueError('Posición, orientación o meta inválidas.')
    dx, dy = gx - x, gy - y
    distance = math.hypot(dx, dy)
    if not math.isfinite(distance):
        raise ValueError('Distancia inválida.')
    error = wrap(math.atan2(dy, dx) - yaw)
    if distance <= cfg.arrival_m:
        return Plan(distance, error, 0.0, 0.0, 0.0, cfg.center_rad)
    # Un tractor no gira sobre su propio eje. Esta prueba requiere meta al frente.
    if abs(error) >= math.pi / 2:
        raise ValueError('META DETRÁS: selecciona una meta al frente del tractor.')
    speed_factor = max(0.2, math.cos(error))
    speed = min(cfg.max_reference_speed, cfg.kp_linear * distance * speed_factor)
    wheel = bound_wheel(math.atan(cfg.wheelbase_m*cfg.kp_angular*error/speed), cfg)
    omega = speed*math.tan(wheel)/cfg.wheelbase_m
    return Plan(distance, error, speed, omega, wheel, wheel_to_shaft(wheel, cfg))


def calculate_path_plan(pose, goal, start, cfg):
    """Pure pursuit sobre el segmento inicio-meta; giro positivo a la izquierda."""
    if not all(math.isfinite(v) for v in (*pose, *goal, *start)):
        raise ValueError('Posición, orientación o meta inválidas.')
    x, y, yaw = pose
    dx, dy = goal[0] - x, goal[1] - y
    distance = math.hypot(dx, dy)
    length = math.hypot(goal[0] - start[0], goal[1] - start[1])
    error = wrap(math.atan2(dy, dx) - yaw)
    if distance <= cfg.arrival_m:
        return Plan(distance, error, 0.0, 0.0, 0.0, cfg.center_rad)
    if length < 1e-6 or not math.isfinite(length + distance):
        raise ValueError('Segmento de trayectoria inválido.')
    ux, uy = (goal[0]-start[0])/length, (goal[1]-start[1])/length
    rx, ry = x-start[0], y-start[1]
    along, cross = rx*ux+ry*uy, ux*ry-uy*rx
    aim_s = min(length, max(0.0, along) + cfg.lookahead_m)
    ax, ay = start[0]+aim_s*ux-x, start[1]+aim_s*uy-y
    forward = math.cos(yaw)*ax + math.sin(yaw)*ay
    lateral = -math.sin(yaw)*ax + math.cos(yaw)*ay
    if forward <= 0:
        raise ValueError('Punto de anticipación detrás del tractor.')
    wheel = math.atan2(2.0*cfg.wheelbase_m*lateral, ax*ax+ay*ay)
    wheel = bound_wheel(wheel, cfg)
    speed = min(cfg.max_reference_speed, cfg.kp_linear*distance)
    omega = speed*math.tan(wheel)/cfg.wheelbase_m
    return Plan(distance, error, speed, omega, wheel, wheel_to_shaft(wheel, cfg), cross)


class MotionSupervisor:
    """Avisos para conductor y límites de la primera prueba con avance manual.

    Los bloqueos solo cancelan la dirección automática; NO accionan el freno.
    La velocidad es una estimación por diferencias de posición, con latencia.
    """
    def __init__(self, map_mode=False):
        self.samples = deque(maxlen=100)
        self.start = None
        self.validated = False
        self.map_mode = bool(map_mode)

    def reset_goal(self):
        self.start = None
        self.validated = False

    def observe_pose(self, x, y, now):
        self.samples.append((x, y, now))
        while self.samples and now-self.samples[0][2] > 3.0:
            self.samples.popleft()

    def speed(self, now):
        if len(self.samples) < 2 or now-self.samples[-1][2] > 1.5:
            return None
        oldest, newest = self.samples[0], self.samples[-1]
        dt = newest[2]-oldest[2]
        if dt < 1.5:
            return None
        return math.hypot(newest[0]-oldest[0], newest[1]-oldest[1])/dt

    def evaluate(self, controller, now):
        if controller.goal is None or controller.pose is None:
            return None
        # La comprobación de frescura de pose, calidad y volante está en Controller.
        speed = self.speed(now)
        if speed is None:
            return 'ESPERA DETENIDO: faltan muestras RTK para estimar velocidad'
        if speed > 0.30:
            return 'ALTO MANUAL: velocidad GPS estimada mayor que 0.30 m/s'
        x, y, yaw = controller.pose[:3]
        gx, gy = controller.goal
        if controller.cfg.curved_guidance:
            if controller.navigator is None:
                return 'BLOQUEADO: falta configurar el planificador de curvas'
            if not self.validated:
                if speed > .05:
                    return 'ALTO MANUAL: selecciona la meta con el tractor detenido'
                self.start = (x, y)
                self.validated = True
            return controller.navigator.supervise((x, y, yaw), speed)
        distance = math.hypot(gx-x, gy-y)
        if distance <= controller.cfg.arrival_m:
            return None  # Controller anunciará llegada y cancelará la meta.
        error = wrap(math.atan2(gy-y, gx-x)-yaw)
        if not self.validated:
            if speed > 0.05:
                return 'ALTO MANUAL: selecciona la meta con el tractor detenido'
            maximum = 30.0 if self.map_mode else 6.0
            if not 2.0 <= distance <= maximum:
                return f'META RECHAZADA: elige entre 2 y {maximum:g} m'
            if not self.map_mode and abs(error) > math.radians(5.0):
                return 'META RECHAZADA: alinea el tractor a menos de 5 grados de la meta'
            self.start = (x, y)
            controller.path_start = self.start
            self.validated = True
        sx, sy = self.start
        length = math.hypot(gx-sx, gy-sy)
        ux, uy = (gx-sx)/length, (gy-sy)/length
        cross = ux*(y-sy)-uy*(x-sx)
        along = ux*(x-sx)+uy*(y-sy)
        if along < -0.15:
            return 'ALTO MANUAL: se detecta retroceso respecto al inicio de la trayectoria'
        if abs(cross) > 0.50:
            return 'ALTO MANUAL: desviación lateral mayor que 0.50 m'
        if along > length:
            return 'ALTO MANUAL: se pasó la perpendicular de la meta sin entrar en tolerancia'
        if not self.map_mode and distance > 1.0 and abs(error) > math.radians(20.0):
            return 'ALTO MANUAL: orientación demasiado desviada del objetivo'
        return None


@dataclass
class Decision:
    status: str
    target: object = None
    plan: object = None
    hold: bool = False


class Controller:
    """Supervisa datos, limita consignas y cancela la meta ante una interrupción."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.pose = self.state = self.quality = self.goal = None
        self.path_start = None
        self.last_target = self.last_sent = self.last_tick = None
        self.last_publish = -math.inf
        self.navigator = None

    def set_pose(self, x, y, yaw, now):
        self.pose = (x, y, yaw, now) if all(
            math.isfinite(v) for v in (x, y, yaw)) else None

    def set_state(self, pos, error, limit, now):
        self.state = (pos, bool(error), bool(limit), now) if math.isfinite(pos) else None

    def set_quality(self, quality, now):
        self.quality = (quality, now)

    def set_goal(self, x, y):
        if self.navigator is not None:
            self.navigator.reset()
        # Un mensaje inválido cancela la meta anterior; no conservarla en silencio.
        if not all(math.isfinite(v) for v in (x, y)):
            self.goal = None
            return False
        self.goal = (x, y)
        self.path_start = None
        return True

    def state_usable(self, now):
        return self.state_problem(now) is None

    def state_problem(self, now):
        """Explicar la causa; conservar los mismos límites de seguridad."""
        if self.state is None:
            return 'estado del volante ausente o current_pos no finito'
        pos,error,_,received=self.state
        age=now-received
        if error:
            return f'Pico reporta hardware_error=true; edad de muestra={age:.3f} s'
        if not 0<=age<=self.cfg.state_age_s:
            return (f'estado del volante desactualizado: edad={age:.3f} s; '
                    f'máximo={self.cfg.state_age_s:.3f} s')
        if abs(pos)>self.cfg.learned_limit_rad+.01:
            return (f'current_pos={pos:+.6f} fuera del límite configurado '
                    f'±{self.cfg.learned_limit_rad:.6f} rad; comprobar homing/configuración')
        return None

    def block(self, reason, now):
        had_command = self.last_sent is not None
        self.goal = None
        self.path_start = None
        if self.navigator is not None:
            self.navigator.reset()
        self.last_target = self.last_sent = self.last_tick = None
        # Sustituir el objetivo pendiente por la posición medida solo si sigue fiable.
        hold = self.state[0] if had_command and self.state_usable(now) else None
        if hold is not None:
            hold = max(-self.cfg.learned_limit_rad, min(self.cfg.learned_limit_rad, hold))
        return Decision(reason + ' | envía una meta nueva para continuar', hold, hold=hold is not None)

    def tick(self, now):
        if self.goal is None:
            if self.last_sent is not None:
                return self.block('META CANCELADA', now)
            return Decision('ESPERANDO una meta nueva del mapa')
        state_problem=self.state_problem(now)
        if state_problem is not None:
            return self.block('BLOQUEADO: '+state_problem, now)
        if self.state[2]:
            return self.block('BLOQUEADO: límite virtual del volante activo', now)
        if self.quality is None or self.quality[0] != 4 or not (
                0 <= now - self.quality[1] <= self.cfg.max_age_s):
            return self.block('BLOQUEADO: falta calidad GGA 4 reciente', now)
        if self.pose is None or not 0 <= now - self.pose[3] <= self.cfg.max_age_s:
            return self.block('BLOQUEADO: falta odometría RTK reciente', now)
        right_wheel, left_wheel = wheel_bounds(self.cfg)
        lower, upper = sorted((wheel_to_shaft(left_wheel, self.cfg),
                               wheel_to_shaft(right_wheel, self.cfg)))
        if not lower - 0.05 <= self.state[0] <= upper + 0.05:
            return self.block('BLOQUEADO: posición fuera del rango configurado para esta prueba', now)
        try:
            if self.cfg.curved_guidance:
                if self.navigator is None:
                    raise ValueError('Falta configurar el planificador de curvas.')
                pose = self.pose[:3]
                direct = math.hypot(self.goal[0]-pose[0], self.goal[1]-pose[1])
                if self.navigator.route is None and direct <= self.cfg.arrival_m:
                    return self.block('META ALCANZADA: este nodo NO frena el tractor', now)
                route = self.navigator.ensure(pose, self.goal)
                if route is None:
                    return Decision('PLANIFICANDO RUTA CURVA: espera detenido')
                s, cross, _ = route.project(pose, self.navigator.progress)
                remaining = route.length-s
                if direct <= self.cfg.arrival_m and remaining <= 1.0:
                    return self.block('META ALCANZADA: este nodo NO frena el tractor', now)
                # Extensión tangente virtual al final: evita pedir giros enormes
                # cuando la distancia al punto final se hace casi cero.
                aim = route.at(s+self.cfg.lookahead_m)
                ax, ay = aim[0]-pose[0], aim[1]-pose[1]
                forward = math.cos(pose[2])*ax+math.sin(pose[2])*ay
                lateral = -math.sin(pose[2])*ax+math.cos(pose[2])*ay
                if forward <= 0:
                    raise ValueError('ALTO MANUAL: anticipación de ruta curva detrás del tractor.')
                wheel = bound_wheel(math.atan2(2*self.cfg.wheelbase_m*lateral, ax*ax+ay*ay), self.cfg)
                speed = min(self.cfg.max_reference_speed, self.cfg.kp_linear*remaining)
                plan = Plan(direct, wrap(math.atan2(self.goal[1]-pose[1], self.goal[0]-pose[0])-pose[2]),
                            speed, speed*math.tan(wheel)/self.cfg.wheelbase_m,
                            wheel, wheel_to_shaft(wheel, self.cfg), cross, remaining)
            elif self.cfg.path_guidance:
                if self.path_start is None:
                    self.path_start = self.pose[:2]
                plan = calculate_path_plan(self.pose[:3], self.goal, self.path_start, self.cfg)
            else:
                plan = calculate_plan(self.pose[:3], self.goal, self.cfg)
        except ValueError as error:
            return self.block(str(error), now)
        if not self.cfg.curved_guidance and plan.distance_m <= self.cfg.arrival_m:
            return self.block('META ALCANZADA: este nodo NO frena el tractor', now)
        if self.last_target is None:
            self.last_target = self.state[0]
        if self.cfg.track_actuator and abs(self.last_target - self.state[0]) > self.cfg.max_tracking_error_rad:
            return self.block('BLOQUEADO: el volante no sigue la consigna', now)
        dt = 0.2 if self.last_tick is None else min(0.2, max(0.0, now - self.last_tick))
        self.last_tick = now
        change = self.cfg.max_shaft_rate * dt
        self.last_target += max(-change, min(change, plan.shaft_rad - self.last_target))
        target = round(self.last_target, 6)
        publish = (self.last_sent is None
                   or abs(target - self.last_sent) >= self.cfg.command_deadband_rad
                   or now - self.last_publish >= 1.0)
        if publish:
            self.last_sent, self.last_publish = target, now
        return Decision('CALCULANDO DIRECCIÓN', target if publish else None, plan)
