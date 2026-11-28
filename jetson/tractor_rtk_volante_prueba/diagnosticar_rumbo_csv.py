#!/usr/bin/env python3
"""Compara rumbo reportado y desplazamiento en una pasada MANUAL recta.

Usar un CSV grabado con actuate=false, sin enviar metas, en terreno nivelado.
No publica órdenes ni cambia offsets. Repetir en ambos sentidos. La comparación
no es una medida independiente de precisión absoluta ni detecta toda deriva lateral.
"""
import argparse
import csv
import json
import math
from pathlib import Path


def wrap(a):return math.atan2(math.sin(a),math.cos(a))


def diagnose(path,min_distance=5.0):
    with Path(path).open(encoding='utf-8-sig',newline='') as file:
        rows=list(csv.DictReader(file))
    if any(r['mode']!='preview' or r['goal_id']!='0' for r in rows):
        raise ValueError('Requiere una sesión nueva de previsualización SIN metas, con avance manual recto.')
    points=[];seen=set()
    for r in rows:
        key=(r['source_sec'],r['source_nanosec'])
        if key in seen:continue
        seen.add(key)
        try:
            speed=float(r['speed_GPS_est_m_s'])
            data=tuple(float(r[name]) for name in ('x_m','y_m','yaw_ENU_rad'))
            fresh=float(r['pose_age_s'])<=1.5 and float(r['quality_age_s'])<=1.5
        except (ValueError,TypeError):continue
        if r['GGA']=='4' and fresh and speed>=.02 and all(math.isfinite(x) for x in data):
            points.append(data)
    if len(points)<5:raise ValueError('Faltan muestras válidas durante el avance manual.')
    ax,ay,_=points[0];bx,by,_=points[-1]
    distance=math.hypot(bx-ax,by-ay)
    if distance<min_distance:raise ValueError(f'Recorrido insuficiente: {distance:.2f} m; mínimo {min_distance:g} m.')
    course=math.atan2(by-ay,bx-ax)
    mean_s=sum(math.sin(p[2]) for p in points)/len(points)
    mean_c=sum(math.cos(p[2]) for p in points)/len(points)
    resultant=math.hypot(mean_s,mean_c)
    mean_yaw=math.atan2(mean_s,mean_c)
    spread=math.degrees(math.sqrt(max(0,-2*math.log(max(1e-15,min(1,resultant))))))
    cross=[-(p[0]-ax)*math.sin(course)+(p[1]-ay)*math.cos(course) for p in points]
    max_cross=max(abs(x) for x in cross)
    if spread>2 or max_cross>.15:
        raise ValueError(f'Pasada poco recta: dispersión rumbo {spread:.2f}°, desviación máxima {max_cross:.2f} m. Repetir.')
    bias=math.degrees(wrap(mean_yaw-course))
    if abs(bias)>15:
        raise ValueError('Diferencia mayor de 15°: comprobar avance hacia delante, referencia y rectitud; no usar como ajuste fino.')
    return dict(samples=len(points),distance_m=distance,
        course_ENU_deg=math.degrees(course),mean_reported_yaw_ENU_deg=math.degrees(mean_yaw),
        reported_yaw_minus_course_deg=bias,
        heading_spread_deg=spread,max_departure_from_endpoint_line_m=max_cross,
        warning='Diferencia diagnóstica: no aplica ni prescribe una corrección. Repetir ida/vuelta; comprobar deriva y referencia de antena.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv',type=Path,nargs='?')
    parser.add_argument('--latest',action='store_true',help='Usa el CSV más reciente en registros/')
    args=parser.parse_args()
    if args.latest:
        if args.csv:parser.error('Usa una ruta o --latest, no ambas opciones.')
        files=list(Path(__file__).with_name('registros').glob('*.csv'))
        if not files:parser.error('No hay CSV en registros/.')
        args.csv=max(files,key=lambda p:p.stat().st_mtime_ns)
    if args.csv is None:parser.error('Indica un archivo CSV o --latest.')
    print('CSV:',args.csv)
    try:print(json.dumps(diagnose(args.csv),indent=2,ensure_ascii=False))
    except ValueError as error:raise SystemExit(str(error))
