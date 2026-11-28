"""Registro de evaluación: una fila por marca temporal distinta de odometría.

No publica órdenes. Las marcas ROS identifican mensajes; no garantizan muestras
GNSS físicamente independientes. Todas las fases se conservan, sin filtrar errores.
"""
import csv
import json
import os
import time
import uuid
from collections import deque
from pathlib import Path


FIELDS = (
    'source_sec','source_nanosec','received_monotonic_s','control_monotonic_s',
    'system_unix_s','mode','goal_id','route_id','frame_id','child_frame_id',
    'x_m','y_m','yaw_ENU_rad','pose_age_s','GGA','quality_age_s',
    'speed_GPS_est_m_s','current_shaft_rad','state_age_s','hardware_error',
    'limit_switch_hit','goal_x_m','goal_y_m','phase','status','lateral_m',
    'remaining_m','distance_goal_m','wheel_est_rad','shaft_desired_rad',
    'shaft_command_rad','lookahead_m',
)


class TrialCsv:
    def __init__(self, directory, configuration):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        # La fecha de la Jetson puede no ser válida; UUID evita colisiones.
        self.path = directory / ('prueba_' + time.strftime('%Y%m%d_%H%M%S')
                                 + '_' + uuid.uuid4().hex[:8] + '.csv')
        self.file = self.path.open('x', encoding='utf-8', newline='')
        self.writer = csv.DictWriter(self.file, fieldnames=FIELDS)
        self.writer.writeheader()
        self.file.flush()
        self.seen = set()
        self.order = deque()
        try:
            self.path.with_suffix('.json').write_text(json.dumps({
                'version':'7.3-seguimiento',
                'configuration':configuration,
                'reference_point':'Pose publicada en /rtk/odom; no se aplica compensación de antena.',
                'sampling':'Una fila por timestamp ROS distinto, con todas las fases.',
                'warning':'Reloj del sistema no necesariamente válido. No es ensayo ISO ni referencia independiente.',
            }, indent=2, ensure_ascii=False), encoding='utf-8')
        except OSError:
            self.file.close()
            raise

    def record(self, stamp, row):
        key = tuple(stamp)
        if key in self.seen:
            return False
        item = dict(row, source_sec=key[0], source_nanosec=key[1],
                    system_unix_s=time.time())
        self.writer.writerow(item)
        self.file.flush()
        self.seen.add(key)
        self.order.append(key)
        if len(self.order) > 4096:
            self.seen.remove(self.order.popleft())
        return True

    def save_route(self, snapshot, goal_id):
        path = self.path.with_name(self.path.stem + f'_meta_{goal_id:03d}_ruta.json')
        # Permite varios registros de rutas por meta sin sobrescribir versiones.
        if path.exists():
            path = self.path.with_name(path.stem + '_' + uuid.uuid4().hex[:8] + '.json')
        path.write_text(json.dumps(snapshot, ensure_ascii=False), encoding='utf-8')
        return path

    def close(self):
        if not self.file.closed:
            self.file.close()
