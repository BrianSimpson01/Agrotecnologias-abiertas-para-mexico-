#!/usr/bin/env python3
from pathlib import Path
import hashlib, math
from control_core import Settings, wheel_bounds, wheel_to_shaft
from curved_navigation import Fence
ROOT=Path(__file__).resolve().parent
EXPECTED={'rtk_volante_prueba.py': 'bedd0c113e332ea4db6487595f557d1a7e5e0c52132d9de319202d52a058c150', 'control_core.py': '205f3003992e708591a8fec51c847b024d73cad49b9f5e1d7328645569169ba8', 'curved_navigation.py': '1c200f271db6514c6c17bb7562a8898697bd6e8d1c78b4907646c3ad1f88b578', 'dubins_geometry.py': '24a8179d7e7f45fa89d093407f97c7909e126bcd5321c9248363feaed9d07793', 'comparar_rutas.py': '6464816ad2dc0b00ef8d87ad19c9f592fe4100789545758b6b3ff830a58933f8', 'terreno_ibero.json': 'b739ed48fb6609bbc1f95ea4b39d526f1048a260f81880eaf562dd769de04d07', 'ruta_curva.html': '3f30b4edc06277cd3e2d78e98a821a81efa9c78e69cb86b3a1b6e739e3ef3a1c', 'meta_adelante.py': '0f9b2e295d77671bf8b19dac648f87aac8e2f1f76afc7309970b3d7a9a8ed60a', 'monitor_rtk.py': 'a3fd1f353fed4aa6beb1de2a982702d193402853d3095aaf5f1642bb0edc635b', 'fixtures/caso_2026_11_24.json': '20f35e4e1fdfccbe31acafd1683476bcf8b6a56a85f5497f30e5b8e078e30f21', 'trial_logging.py': '1f6913b6027918a3eceb847fa5f412b9415c56f2641e30829591b84d6e3321b2', 'analizar_csv.py': '5a8244be5f6b8e9ffa0ef823bf90e0fed1db03d49b5681a5fde3c8d8c23cf41b', 'diagnosticar_rumbo_csv.py': 'f4e937d2b78417621f64ecf23e8df559f7dfad476ac0d03be5ac642a243b0880'}
for name,expected in EXPECTED.items():
    path=ROOT/name
    if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
        raise SystemExit('VERSION INCORRECTA O ARCHIVOS MEZCLADOS: '+str(path))
cfg=Settings.for_steering(use_learned_range=True)
lo,hi=wheel_bounds(cfg)
if not (lo < -math.radians(8) and hi > math.radians(8)):
    raise SystemExit('NUCLEO INCORRECTO: no está disponible el recorrido aprendido')
if cfg.max_shaft_rate != 0.50 or cfg.center_rad != -0.2 or cfg.learned_limit_rad != 7.921988:
    raise SystemExit('CONFIGURACION INCORRECTA: revisar rampa, centro y limite del volante')
if not (wheel_to_shaft(math.radians(-5),cfg) < cfg.center_rad
        < wheel_to_shaft(math.radians(5),cfg)):
    raise SystemExit('SENTIDO INCORRECTO: menor target_pos debe corresponder a derecha')
if (ROOT/'VERSION.txt').read_text().strip() != '7.3-seguimiento':
    raise SystemExit('VERSION INCORRECTA: revisar VERSION.txt')
fence=Fence.load(ROOT/'terreno_ibero.json')
if len(fence.vertices)!=39:
    raise SystemExit('GEOCERCA INCORRECTA: revisar vertices del terreno')
print('VERSION 7.3-seguimiento VERIFICADA: archivos completos; geocerca 39 vertices; centro ROS -0.200 rad; eje creciente=izquierda.',flush=True)
print('Rampa predeterminada 0.50 rad/s. Modelo angular heredado y provisional; pendiente nueva medicion fisica.',flush=True)
print('Esta verificacion NO lee el limite de la Pico. Configura learned_limit_rad con el homing de hoy.',flush=True)
print('Anticipacion ajustable con lookahead_m; 3.0 m por defecto, comparar 2.0 m. Registro CSV por timestamp ROS.',flush=True)
print('Carpeta: '+str(ROOT),flush=True)
