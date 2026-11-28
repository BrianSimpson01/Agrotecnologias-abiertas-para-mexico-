#!/usr/bin/env python3
"""Estadística descriptiva por meta/ruta; usa solo la biblioteca estándar.

Incluye TODAS las filas de seguimiento con avance >=0.02 m/s, GGA 4 y
actuación. No filtra por magnitud del error ni elimina la media del RMSE.
"""
import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path


def percentile(values, fraction):
    ordered=sorted(values)
    position=(len(ordered)-1)*fraction
    lo=math.floor(position);hi=math.ceil(position)
    return ordered[lo]+(ordered[hi]-ordered[lo])*(position-lo)


def analyze(path):
    groups=defaultdict(list)
    with Path(path).open(encoding='utf-8-sig',newline='') as file:
        rows=list(csv.DictReader(file))
    seen=set()
    duplicate_count=0
    for row in rows:
        key=(row['source_sec'],row['source_nanosec'])
        if key in seen:
            duplicate_count+=1
            continue
        seen.add(key)
        if (row['mode']!='actuation' or row['phase']!='tracking'
                or row['GGA']!='4' or row['hardware_error'].lower()!='false'):
            continue
        try:
            speed=float(row['speed_GPS_est_m_s'])
            error=float(row['lateral_m'])
            timestamp=float(row['received_monotonic_s'])
        except (ValueError,TypeError):
            continue
        if not all(math.isfinite(x) for x in (speed,error,timestamp)) or speed<.02:
            continue
        groups[row['goal_id'],row['route_id']].append((error,timestamp,speed))
    results=[]
    for (goal_id,route_id),data in sorted(groups.items()):
        errors=[x[0] for x in data]
        n=len(errors)
        results.append(dict(goal_id=goal_id,route_id=route_id,n=n,
            P95_cm=100*percentile([abs(x) for x in errors],.95),
            RMSE_cm=100*math.sqrt(sum(x*x for x in errors)/n),
            media_firmada_cm=100*sum(errors)/n,
            maximo_absoluto_cm=100*max(abs(x) for x in errors),
            porcentaje_dentro_10cm=100*sum(abs(x)<=.1 for x in errors)/n,
            duracion_entre_muestras_s=max(x[1] for x in data)-min(x[1] for x in data)))
    return dict(source=str(path),rows_total=len(rows),duplicates_skipped=duplicate_count,
        selection='Actuación, seguimiento, GGA=4, sin hardware_error, velocidad estimada >=0.02 m/s.',
        goals=results,
        warning='Evaluación interna, no referencia independiente ni certificación ISO. No mezcla metas.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv',type=Path,nargs='?')
    parser.add_argument('--latest',action='store_true',help='Usa el CSV más reciente en registros/')
    parser.add_argument('--json',type=Path)
    args=parser.parse_args()
    if args.latest:
        if args.csv:parser.error('Usa una ruta o --latest, no ambas opciones.')
        files=list(Path(__file__).with_name('registros').glob('*.csv'))
        if not files:parser.error('No hay CSV en registros/.')
        args.csv=max(files,key=lambda p:p.stat().st_mtime_ns)
    if args.csv is None:parser.error('Indica un archivo CSV o --latest.')
    result=analyze(args.csv)
    content=json.dumps(result,indent=2,ensure_ascii=False)
    print(content)
    if args.json:args.json.write_text(content+'\n',encoding='utf-8')
