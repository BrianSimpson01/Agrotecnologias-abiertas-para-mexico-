"""Conexiones geométricas Dubins con avance y curvatura acotada.

Construcción por tangentes/intersecciones de círculos. Devuelve todas las
familias CSC y CCC válidas entre dos poses; no comprueba la geocerca.
Sin dependencias externas. L/R indican giros a izquierda/derecha en ENU.
"""
import math


def _turn(sign, before, after):
    angle=(sign*(after-before)) % (2*math.pi)
    return 0.0 if min(angle,2*math.pi-angle)<1e-10 else angle


def _circle(pose, sign, radius):
    x,y,yaw=pose
    return x-sign*radius*math.sin(yaw),y+sign*radius*math.cos(yaw)


def dubins_paths(start, end, radius, max_length=300.0):
    """Lista ordenada (longitud exacta, segmentos (m, curvatura), familia).

    Incluye ambas intersecciones CCC cuando existen; una puede ser dominada.
    El llamador valida la trayectoria completa antes de utilizarla.
    """
    if (len(start)!=3 or len(end)!=3
            or not all(math.isfinite(v) for v in (*start,*end,radius,max_length))
            or radius<=0 or max_length<=0):
        raise ValueError('Poses, radio o longitud Dubins inválidos.')
    result=[]

    def add(segments, family):
        segments=tuple((max(0.0,length),curvature) for length,curvature in segments
                       if length>1e-9)
        total=sum(length for length,_ in segments)
        if 1e-9<total<=max_length+1e-8:
            result.append((total,segments,family))

    for first in (-1,1):
        a=_circle(start,first,radius)
        for last in (-1,1):
            b=_circle(end,last,radius)
            dx,dy=b[0]-a[0],b[1]-a[1]
            d=math.hypot(dx,dy)
            family=('L' if first>0 else 'R')+'S'+('L' if last>0 else 'R')
            if d<1e-9:
                if first==last:
                    add(((radius*_turn(first,start[2],end[2]),first/radius),),family)
                continue
            sine=(last-first)*radius/d
            if abs(sine)>1+1e-10:
                continue
            alpha=math.atan2(dy,dx)
            angle=math.asin(max(-1.0,min(1.0,sine)))
            # Las dos soluciones de tangencia; solo sirve longitud hacia delante.
            for heading in (alpha-angle,alpha-(math.pi-angle)):
                straight=d*math.cos(alpha-heading)
                if straight < -1e-8:
                    continue
                add(((radius*_turn(first,start[2],heading),first/radius),
                     (max(0.0,straight),0.0),
                     (radius*_turn(last,heading,end[2]),last/radius)),family)

        # CCC: los círculos primero y último tienen igual sentido.
        b=_circle(end,first,radius)
        dx,dy=b[0]-a[0],b[1]-a[1]
        d=math.hypot(dx,dy)
        if d<1e-9 or d>4*radius+1e-9:
            continue
        h=math.sqrt(max(0.0,4*radius*radius-d*d/4))
        mid=((a[0]+b[0])/2,(a[1]+b[1])/2)
        for side in (-1,1):
            c=(mid[0]-side*h*dy/d,mid[1]+side*h*dx/d)
            t1=((a[0]+c[0])/2,(a[1]+c[1])/2)
            t2=((c[0]+b[0])/2,(c[1]+b[1])/2)
            yaw1=math.atan2(first*(t1[0]-a[0]),-first*(t1[1]-a[1]))
            yaw2=math.atan2(-first*(t2[0]-c[0]),first*(t2[1]-c[1]))
            family='LRL' if first>0 else 'RLR'
            add(((radius*_turn(first,start[2],yaw1),first/radius),
                 (radius*_turn(-first,yaw1,yaw2),-first/radius),
                 (radius*_turn(first,yaw2,end[2]),first/radius)),family)
    return sorted(result,key=lambda option:option[0])


def point_connections(start, goal, radius, heading_step_deg=5.0, max_length=300.0):
    """Orientación final libre, muestreada; no garantiza el óptimo continuo."""
    if not 0<heading_step_deg<=90:
        raise ValueError('Paso de orientación final inválido.')
    bearing=math.atan2(goal[1]-start[1],goal[0]-start[0])
    n=math.ceil(360/heading_step_deg)
    headings=[start[2],bearing]+[2*math.pi*i/n for i in range(n)]
    seen=set()
    options=[]
    for yaw in headings:
        key=round(yaw % (2*math.pi),10)
        if key in seen:continue
        seen.add(key)
        for length,segments,family in dubins_paths(start,(*goal,yaw),radius,max_length):
            options.append((length,segments,'Dubins-'+family))
    return sorted(options,key=lambda option:option[0])
