"""Rutas hacia delante dentro de un polígono; modelo cinemático provisional.

Compara conexiones arco-recta y Dubins CSC/CCC con orientación final libre
muestreada. Mejora la mejor candidata con búsqueda híbrida acotada. No modela
obstáculos internos, retroceso, terreno ni frenado. La discretización y el
presupuesto NO constituyen prueba de óptimo global continuo ni completitud.
"""
import heapq
import json
import math
import time
from bisect import bisect_right
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from threading import Event

from dubins_geometry import point_connections


def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def project_wgs84(lat, lon, origin_lat, origin_lon):
    """Misma proyección ECEF->ENU, altura cero, que tractor_rtk_bridge."""
    def ecef(lat, lon):
        lat, lon = math.radians(lat), math.radians(lon)
        s = math.sin(lat)
        n = 6378137.0/math.sqrt(1-0.00669437999014*s*s)
        return n*math.cos(lat)*math.cos(lon), n*math.cos(lat)*math.sin(lon), n*(1-0.00669437999014)*s
    d = tuple(a-b for a, b in zip(ecef(lat, lon), ecef(origin_lat, origin_lon)))
    phi, lam = math.radians(origin_lat), math.radians(origin_lon)
    return (-math.sin(lam)*d[0]+math.cos(lam)*d[1],
            -math.sin(phi)*(math.cos(lam)*d[0]+math.sin(lam)*d[1])+math.cos(phi)*d[2])


def point_segment(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length2 = dx*dx+dy*dy
    t = max(0.0, min(1.0, ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length2)) if length2 else 0.0
    q = a[0]+t*dx, a[1]+t*dy
    return distance(p, q), t, q


class Fence:
    def __init__(self, vertices):
        clean = []
        for p in vertices:
            p = tuple(map(float, p))
            if len(p) != 2 or not all(math.isfinite(v) for v in p):
                raise ValueError('Vértice de geocerca inválido.')
            if not clean or distance(p, clean[-1]) > 1e-6:
                clean.append(p)
        if len(clean) > 1 and distance(clean[0], clean[-1]) <= 1e-6:
            clean.pop()
        if len(clean) < 3:
            raise ValueError('La geocerca necesita al menos tres vértices distintos.')
        self.vertices = tuple(clean)
        self.edges = tuple(zip(clean, clean[1:]+clean[:1]))
        if abs(sum(a[0]*b[1]-a[1]*b[0] for a,b in self.edges)) < 1e-6:
            raise ValueError('Geocerca sin área válida.')
        def orientation(a,b,c):
            return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
        for i,(a,b) in enumerate(self.edges):
            for j in range(i+1,len(self.edges)):
                if j == i+1 or (i == 0 and j == len(self.edges)-1):
                    continue
                c,d = self.edges[j]
                crossing = orientation(a,b,c)*orientation(a,b,d) < 0 and orientation(c,d,a)*orientation(c,d,b) < 0
                touching = min(point_segment(a,c,d)[0], point_segment(b,c,d)[0],
                               point_segment(c,a,b)[0], point_segment(d,a,b)[0]) < 1e-8
                if crossing or touching:
                    raise ValueError('Geocerca con cruces o contactos entre bordes no adyacentes.')

    @classmethod
    def load(cls, filename):
        data = json.loads(Path(filename).read_text(encoding='utf-8'))
        if data.get('frame_id') != 'rtk_map':
            raise ValueError('La geocerca debe usar rtk_map.')
        return cls([project_wgs84(lat, lon, data['origin_latitude'], data['origin_longitude'])
                    for lat, lon in data['vertices_lat_lon']])

    def clearance(self, p):
        inside = False
        for (ax, ay), (bx, by) in self.edges:
            if (ay > p[1]) != (by > p[1]):
                if p[0] < ax+(bx-ax)*(p[1]-ay)/(by-ay):
                    inside = not inside
        border = min(point_segment(p, a, b)[0] for a, b in self.edges)
        return border if inside else -border


def advance(pose, length, curvature):
    x, y, yaw = pose
    if abs(curvature) < 1e-12:
        return x+length*math.cos(yaw), y+length*math.sin(yaw), yaw
    new_yaw = yaw+curvature*length
    return (x+(math.sin(new_yaw)-math.sin(yaw))/curvature,
            y+(math.cos(yaw)-math.cos(new_yaw))/curvature, wrap(new_yaw))


def primitive(start, length, curvature, spacing=.15):
    n = max(1, math.ceil(length/spacing))
    return [advance(start, length*i/n, curvature) for i in range(1, n+1)]


@dataclass
class Route:
    poses: list
    kind: str = 'curva'
    search_info: object = None

    def __post_init__(self):
        self.s = [0.0]
        for a, b in zip(self.poses, self.poses[1:]):
            self.s.append(self.s[-1]+distance(a, b))
        if self.s[-1] < 1e-6:
            raise ValueError('Ruta sin longitud.')
        self.length = self.s[-1]

    def at(self, s):
        if s >= self.length:
            p = self.poses[-1]
            return advance(p, s-self.length, 0.0)
        s = max(0.0, s)
        i = min(len(self.poses)-2, bisect_right(self.s, s)-1)
        a, b = self.poses[i], self.poses[i+1]
        t = (s-self.s[i])/(self.s[i+1]-self.s[i])
        return a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]), wrap(a[2]+t*wrap(b[2]-a[2]))

    def project(self, pose, hint=0.0):
        # Ventana local para no saltar al final de una ruta que vuelve cerca del inicio.
        lo = max(0.0, hint-.60)
        hi = min(self.length, hint+3.0)
        first = max(0, bisect_right(self.s, lo)-1)
        last = min(len(self.poses)-1, bisect_right(self.s, hi))
        best = None
        for i in range(first, last):
            a, b = self.poses[i], self.poses[i+1]
            d, t, q = point_segment(pose, a, b)
            s = self.s[i]+t*(self.s[i+1]-self.s[i])
            yaw = a[2]+t*wrap(b[2]-a[2])
            cross = -math.sin(yaw)*(pose[0]-q[0])+math.cos(yaw)*(pose[1]-q[1])
            candidate = d, abs(s-hint), s, cross
            if best is None or candidate[:2] < best[:2]:
                best = candidate
        return best[2], best[3], best[0]


def tangent_candidates(start, goal, radius, max_length=300.0):
    """Candidatas arco-recta con orientación final libre, solo hacia delante."""
    dx, dy = goal[0]-start[0], goal[1]-start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    gx, gy = c*dx+s*dy, -s*dx+c*dy
    candidates = []
    if 0 < gx <= max_length and abs(gy) < 1e-7:
        candidates.append(Route([start]+primitive(start, gx, 0), 'recta'))
    for sign in (-1, 1):
        cy = sign*radius
        vx, vy = gx, gy-cy
        d = math.hypot(vx, vy)
        if d < radius-1e-8:
            continue
        phi = math.atan2(vy, vx)
        alpha = math.acos(min(1.0, radius/d))
        for theta in (phi-alpha, phi+alpha):
            tx, ty = radius*math.cos(theta), cy+radius*math.sin(theta)
            hx, hy = sign*(-math.sin(theta)), sign*math.cos(theta)
            line = (gx-tx)*hx+(gy-ty)*hy
            if line < -1e-7:
                continue
            angle = (sign*(theta+sign*math.pi/2)) % (2*math.pi)
            if angle > 2*math.pi-1e-8:
                angle = 0.0
            if angle*radius+max(0.0,line) > max_length:
                continue  # No materializar bucles enormes fuera del presupuesto.
            arc = primitive(start, angle*radius, sign/radius) if angle > 1e-8 else []
            poses = [start]+arc
            if line > 1e-8:
                poses += primitive(poses[-1], line, 0.0)
            if len(poses) > 1 and distance(poses[-1], goal) < 1e-5:
                candidates.append(Route(poses, 'arco-derecha-recta' if sign < 0 else 'arco-izquierda-recta'))
    return sorted(candidates, key=lambda p: p.length)


class Planner:
    def __init__(self, fence, radius_m, envelope_m, margin_m=.75,
                 tracking_m=.50, budget_s=8.0):
        if not all(math.isfinite(v) for v in (radius_m, envelope_m, margin_m, tracking_m, budget_s)):
            raise ValueError('Configuración geométrica no finita.')
        if radius_m <= 0 or envelope_m < 0 or margin_m <= 0 or tracking_m <= 0 or budget_s <= 0:
            raise ValueError('Revisa radio, envolvente, margen y tiempo del planificador.')
        self.fence, self.radius, self.envelope = fence, radius_m, envelope_m
        self.margin, self.tracking, self.budget = margin_m, tracking_m, budget_s
        self.clearance = envelope_m+margin_m+tracking_m+.08  # Muestreo <=0.15 m.
        self.cache = {}

    def safe(self, p):
        # Celda conservadora: reserva adicional por cuantización de 0.20 m.
        key = round(p[0]/.2), round(p[1]/.2)
        if key not in self.cache:
            q = key[0]*.2, key[1]*.2
            self.cache[key] = self.fence.clearance(q) >= self.clearance+math.sqrt(2)*.1
        return self.cache[key]

    def route_safe(self, route):
        return all(self.safe(p) for p in route.poses)

    def _materialize(self, start, segments, kind):
        # Primero descartar rápidamente conexiones que salen del terreno.
        coarse=[start]
        for length,curvature in segments:
            piece=primitive(coarse[-1],length,curvature,spacing=.75)
            if not all(self.safe(p) for p in piece):
                return None
            coarse+=piece
        poses=[start]
        for length,curvature in segments:
            poses+=primitive(poses[-1],length,curvature)
        route=Route(poses,kind)
        return route if self.route_safe(route) else None

    def _connection(self, start, goal, bound, checkpoint, heading_step=5.0, wider=False):
        """Menor conexión válida entre las candidatas comparadas, no la primera generada."""
        bank=[]
        for factor in ((1.0,1.5,2.0) if wider else (1.0,)):
            for route in tangent_candidates(start,goal,self.radius*factor,max_length=min(300.0,bound)):
                bank.append((route.length,route.kind,route,None))
        for length,segments,kind in point_connections(start,goal,self.radius,
                                                    heading_step_deg=heading_step,
                                                    max_length=min(300.0,bound)):
            bank.append((length,kind,None,segments))
        bank.sort(key=lambda item:item[0])
        free_min=bank[0][0] if bank else math.inf
        checked=0
        for length,kind,route,segments in bank:
            if not checkpoint():break
            if length >= bound:break
            checked+=1
            if route is not None:
                if self.route_safe(route):return route,free_min,checked
            else:
                route=self._materialize(start,segments,kind)
                if route is not None:return route,free_min,checked
        return None,free_min,checked

    def plan(self, start, goal, cancel_event=None):
        if not all(math.isfinite(v) for v in (*start, *goal)):
            raise ValueError('Pose o meta no finita.')
        if not self.safe(start) or not self.safe(goal):
            raise ValueError('INICIO O META SIN ESPACIO: la envolvente y su margen no caben dentro del terreno.')
        if distance(start, goal) < .01:
            raise ValueError('La meta ya coincide con la posición.')
        started = time.monotonic()
        deadline=started+self.budget
        def checkpoint():
            if cancel_event is not None and cancel_event.is_set():
                raise ValueError('PLANIFICACIÓN CANCELADA: se descartó la meta anterior.')
            return time.monotonic()<deadline

        best,free_min,checked=self._connection(start,goal,300.0,checkpoint,wider=True)
        best_cost=best.length if best is not None else math.inf
        expanded=0
        def finish(reason):
            best.search_info={'elapsed_s':time.monotonic()-started,'expanded_nodes':expanded,
                              'connections_checked':checked,'termination':reason,
                              'direct_distance_m':distance(start,goal),
                              'global_optimum_proven':False}
            return best
        # Si la menor conexión sin restricciones de la biblioteca ya cabe,
        # conservarla. Solo se afirma mínimo de las candidatas, no continuo.
        if best is not None and best_cost<=free_min+.002:
            return finish('menor_conexion_comparada')
        # Búsqueda híbrida con orientación continua y clave discretizada.
        def key(p):
            return round(p[0]/.5), round(p[1]/.5), round((p[2] % (2*math.pi))/math.radians(5)) % 72
        nodes = [(start, -1, [])]
        costs = {key(start): 0.0}
        queue = [(distance(start, goal), 0.0, 0)]
        termination='cola_agotada'
        while queue and expanded < 50000:
            if not checkpoint():
                termination='presupuesto_agotado_mejor_encontrada'
                break
            estimate, cost, index = heapq.heappop(queue)
            if estimate>=best_cost-.002:
                termination='sin_mejora_en_la_cola_discretizada'
                break
            pose = nodes[index][0]
            if cost > costs.get(key(pose), math.inf)+1e-9:
                continue
            expanded += 1
            if expanded % 12 == 1 and distance(pose, goal) <= 2.5*self.radius:
                tail,_,n_checked=self._connection(pose,goal,best_cost-cost,checkpoint,heading_step=45.0)
                checked+=n_checked
                if tail is not None and cost+tail.length<best_cost-.002:
                        pieces = []
                        cur = index
                        while nodes[cur][1] != -1:
                            pieces.append(nodes[cur][2])
                            cur = nodes[cur][1]
                        poses = [start]
                        for piece in reversed(pieces):
                            poses += piece
                        candidate=Route(poses+tail.poses[1:], 'busqueda-curva-mejorada')
                        if candidate.length<best_cost:
                            best,best_cost=candidate,candidate.length
            for curvature in (0.0, -1/self.radius, 1/self.radius,
                              -.5/self.radius,.5/self.radius):
                piece = primitive(pose, 1.0, curvature)
                if not all(self.safe(p) for p in piece):
                    continue
                end = piece[-1]
                new_cost = cost+1.0  # Objetivo: longitud; sin penalización oculta de giro.
                if new_cost+distance(end,goal)>=best_cost-.002:
                    continue
                k = key(end)
                if new_cost >= costs.get(k, math.inf)-1e-9:
                    continue
                costs[k] = new_cost
                child = len(nodes)
                nodes.append((end, index, piece))
                heapq.heappush(queue, (new_cost+distance(end, goal), new_cost, child))
        if expanded>=50000:termination='limite_nodos_mejor_encontrada'
        if best is not None:
            return finish(termination)
        raise ValueError('SIN RUTA ENCONTRADA dentro del terreno con este radio y envolvente; no garantiza que no exista otra maniobra.')


class Navigator:
    """Planificación en un hilo para que ROS siga atendiendo el encoder."""
    def __init__(self, planner):
        self.planner = planner
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.cancel_event = None
        self.route = None
        self.origin = self.goal = None
        self.progress = self.max_progress = 0.0

    def reset(self):
        if self.cancel_event is not None:
            self.cancel_event.set()
        if self.future:
            self.future.cancel()
        self.future = self.route = self.origin = self.goal = None
        self.progress = self.max_progress = 0.0
        self.cancel_event = None

    def close(self):
        self.reset()
        self.worker.shutdown(wait=False, cancel_futures=True)

    def ensure(self, pose, goal):
        if self.goal is not None and self.goal != goal:
            self.reset()
        if self.route is not None:
            return self.route
        if self.future is None:
            self.origin, self.goal = pose, goal
            self.cancel_event=Event()
            self.future = self.worker.submit(self.planner.plan, pose, goal,self.cancel_event)
        if distance(pose, self.origin) > .20 or abs(wrap(pose[2]-self.origin[2])) > math.radians(5):
            raise ValueError('ALTO MANUAL: el tractor cambió de posición mientras se calculaba la ruta.')
        if not self.future.done():
            return None
        self.route = self.future.result()
        return self.route

    def supervise(self, pose, speed):
        if self.planner.fence.clearance(pose) < self.planner.envelope+self.planner.margin:
            return 'ALTO MANUAL: envolvente demasiado cerca o fuera de la geocerca'
        if self.route is None:
            return 'ALTO MANUAL: espera detenido mientras se calcula la ruta' if speed > .05 else None
        s, cross, error = self.route.project(pose, self.progress)
        if error > self.planner.tracking:
            return 'ALTO MANUAL: desviación mayor que 0.50 m respecto a la RUTA CURVA'
        if s < self.max_progress-.15:
            return 'ALTO MANUAL: retroceso respecto al progreso de la ruta curva'
        self.progress = s
        self.max_progress = max(self.max_progress, s)
        end = self.route.poses[-1]
        beyond = (pose[0]-end[0])*math.cos(end[2])+(pose[1]-end[1])*math.sin(end[2])
        if s >= self.route.length-.1 and beyond > .25:
            return 'ALTO MANUAL: se pasó el final de la ruta sin entrar en tolerancia'
        return None
