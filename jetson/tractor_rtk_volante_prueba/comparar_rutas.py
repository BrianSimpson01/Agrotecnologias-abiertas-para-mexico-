#!/usr/bin/env python3
"""Compara geometría desde una instantánea, sin ROS ni órdenes al tractor."""
import argparse
import json
import math
from pathlib import Path
from curved_navigation import Fence,Planner


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot',type=Path,default=Path('/ws/mapa/static/ruta_curva.json'))
    parser.add_argument('--radios',type=float,nargs='+',default=[10.0,9.5,8.0])
    parser.add_argument('--budget',type=float,default=2.0)
    args=parser.parse_args()
    data=json.loads(args.snapshot.read_text())
    start=tuple(data['poses_xy_yaw'][0])
    goal=tuple(data['poses_xy_yaw'][-1][:2])
    fence=Fence(data['fence_xy'])
    print('SOLO GEOMETRÍA GUARDADA: no es la posición en vivo; no publica ni acciona.')
    print('INICIO:',start,'META:',goal)
    print(f'Distancia directa: {math.dist(start[:2],goal):.3f} m')
    print(f'Ruta anterior: {data["length_m"]:.3f} m; radio anterior: {data["planning_radius_m"]:g} m')
    for radius in args.radios:
        planner=Planner(fence,radius,data['vehicle_radius_m'],
                        margin_m=data['margin_m'],tracking_m=data['tracking_reserve_m'],
                        budget_s=args.budget)
        try:
            route=planner.plan(start,goal)
            print(f'RADIO {radius:g} m -> {route.length:.3f} m; {route.kind}; '
                  f'{route.search_info["termination"]}')
        except ValueError as error:
            print(f'RADIO {radius:g} m -> {error}')
    print('Mejor alternativa comparada; no prueba de óptimo global ni validación física del radio.')


if __name__=='__main__':main()
