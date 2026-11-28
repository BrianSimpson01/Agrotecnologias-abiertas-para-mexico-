---
icon: material/code-braces
---

# Software (ROS 2)

El software corre en **ROS 2 Iron** sobre una **Jetson Nano**, a la que se conectan las tres Raspberry Pi Pico, el GNSS-RTK y el radio de correcciones. Tiene dos partes:

- **Navegación en la Jetson (V7.3):** el programa que usa el tractor real. Planea una ruta curva dentro del terreno y **mueve el volante** para seguirla.
- **Simulación en Gazebo:** el modelo del tractor y un nodo de prueba para ensayar en la computadora.

[:material-download: Descargar navegación de la Jetson V7.3 (.zip)](recursos/software/jetson_navegacion_v7_3.zip){ .md-button .md-button--primary }
[:material-download: Descargar simulación `ros2_ws` (.zip)](recursos/software/ros2_ws.zip){ .md-button }

El código también está en las carpetas [`jetson/`](https://github.com/BrianSimpson01/Agrotecnologias-abiertas-para-mexico-/tree/main/jetson) y [`ros2_ws/`](https://github.com/BrianSimpson01/Agrotecnologias-abiertas-para-mexico-/tree/main/ros2_ws) de este repositorio.

!!! warning "Avance y freno manuales"
    En la versión actual, la navegación **solo controla el volante**. El conductor maneja embrague, palanca, acelerador y freno, a unos 0.10–0.15 m/s, y frena cuando aparece **ALTO MANUAL** o **META ALCANZADA**. El nodo no publica en `/cmd_vel` ni frena el tractor.

---

## Navegación en la Jetson (V7.3)

### Arquitectura

```mermaid
flowchart LR
    subgraph JET[Jetson Nano · Docker]
        AG[tractor-agent<br/>micro-ROS agent<br/>UDP 8888]
        RTK[tractor-rtk<br/>tractor_rtk_bridge]
        NAV[rtk_volante_prueba.py<br/>planeación y control]
        MAP[Mapa web :5000]
    end
    UM[UM982] -->|USB| RTK
    RAD[Radio de correcciones] -->|USB| RTK
    RTK -->|/rtk/odom<br/>/rtk/gga_quality| NAV
    MAP -->|/rtk/goal_pose| NAV
    NAV -->|/tractor/steering/cmd| AG
    AG <-->|Ethernet UDP| P1[Pico 1 · volante]
    P1 -->|/tractor/steering/state| AG
```

| Contenedor | Qué corre |
|---|---|
| `tractor-agent` | Agente micro-ROS (`microros/micro-ros-agent:iron`) en UDP, puerto 8888: el puente con la Pico 1 |
| `tractor-rtk` | Paquete `tractor_rtk_bridge` (UM982 y radio) y el nodo de navegación |

### Tópicos

| Tópico | Tipo | Dirección |
|---|---|---|
| `/rtk/odom` | `nav_msgs/Odometry` | RTK → navegación: posición y rumbo del tractor |
| `/rtk/gga_quality` | `std_msgs/UInt8` | RTK → navegación: calidad GGA (4 = RTK fijo) |
| `/rtk/goal_pose` | `geometry_msgs/Point` | Mapa → navegación: meta seleccionada |
| `/tractor/steering/cmd` | `ActuatorCommand` | Navegación → Pico 1 (solo con `actuate:=true`) |
| `/tractor/steering/preview` | `ActuatorCommand` | Navegación → nadie: modo de previsualización |
| `/tractor/steering/state` | `ActuatorState` | Pico 1 → navegación |

### Cómo navega

1. **Geocerca:** el terreno de la Ibero está definido como un polígono en `terreno_ibero.json`. La ruta nunca sale de él.
2. **Planeación:** compara rutas arco-recta y **Dubins** (CSC y CCC) solo hacia adelante y elige la más corta que respeta el radio de giro, la envolvente del tractor (3 m), un margen de 0.75 m y una reserva lateral de 0.50 m.
3. **Seguimiento:** a 5 Hz busca un punto de la ruta a una distancia de **anticipación** (`lookahead_m`) y calcula el ángulo de rueda para llegar a él con el modelo de bicicleta (distancia entre ejes 1.56 m).
4. **Volante:** convierte ese ángulo a una posición del eje del volante, alrededor del **centro −0.2 rad** (un valor menor gira a la derecha), y la manda a la Pico 1 con un límite de 0.50 rad/s.
5. **Supervisión:** la velocidad se estima con las posiciones del GPS. Si pasa de 0.30 m/s o la desviación lateral pasa de 0.50 m, muestra **ALTO MANUAL**. Si se pierde el RTK fijo (GGA 4) o el estado de la Pico tiene más de 0.5 s o reporta `hardware_error`, la navegación se **bloquea** y mantiene el volante.

### Parámetros principales

| Parámetro | Valor de uso | Qué hace |
|---|---|---|
| `actuate` | `true` / `false` | Mueve el volante o solo previsualiza |
| `center_rad` | −0.2 | Centro del volante con las llantas derechas |
| `positive_shaft_is_right` | `false` | Un valor mayor gira a la izquierda |
| `learned_limit_rad` | El del homing del día | Límite del volante aprendido por la Pico |
| `max_shaft_rate` | 0.50 rad/s | Velocidad máxima de cambio del volante |
| `planning_radius_m` | 3.5–12 m | Radio de giro de diseño para planear |
| `vehicle_radius_m` | 3.0 m | Envolvente del tractor |
| `lookahead_m` | 2.0 m (antes 3.0) | Anticipación del seguimiento |
| `record_csv` | `true` | Guarda un registro CSV de cada prueba |

### Ajuste V7.3 y análisis

La V7.3 reduce la anticipación de 3.0 a 2.0 m para bajar el error lateral y agrega registros para medirlo. En simulación con un modelo ideal (no son datos del tractor):

| Anticipación | RMSE lateral | P95 lateral |
|---|---|---|
| 3.0 m | 9.7 cm | 24.1 cm |
| 2.0 m | 3.7 cm | 10.5 cm |
| 1.5 m | — | 5.3 cm |

Herramientas incluidas:

| Script | Uso |
|---|---|
| `analizar_csv.py --latest` | Métricas de error lateral del último recorrido |
| `diagnosticar_rumbo_csv.py --latest` | Compara el rumbo del RTK con la dirección real del movimiento |
| `comparar_rutas.py` | Compara rutas con distintos radios sin mover el tractor |
| `monitor_rtk.py` | Muestra el estado del RTK |
| `instalar_v73.py` / `restaurar_paquete.py` | Instala con respaldo o regresa a la versión anterior |

La guía completa de instalación y de pruebas está en [`jetson/PRIMERO_LEEME.md`](https://github.com/BrianSimpson01/Agrotecnologias-abiertas-para-mexico-/blob/main/jetson/PRIMERO_LEEME.md), y el arranque paso a paso en [`ARRANQUE_COMPLETO.md`](https://github.com/BrianSimpson01/Agrotecnologias-abiertas-para-mexico-/blob/main/jetson/tractor_rtk_volante_prueba/ARRANQUE_COMPLETO.md). El resumen está en [Uso](uso.md#arranque-de-la-navegacion).

---

## Simulación en Gazebo

### Estructura del workspace

```text
ros2_ws/
└── src/
    ├── kubota_description/
    │   ├── urdf/kubota.urdf.xacro        # modelo del Kubota B2401
    │   ├── launch/display.launch.py      # visualización en RViz
    │   ├── launch/gazebo.launch.py       # simulación en Gazebo Harmonic
    │   ├── config/view_robot.rviz
    │   └── kubota_description/goto_point.py   # nodo de control
    └── tractor_interfaces/
        └── msg/
            ├── ActuatorCommand.msg
            └── ActuatorState.msg
```

| Paquete | Qué contiene |
|---|---|
| `kubota_description` | Modelo URDF del tractor, simulación con dirección Ackermann, configuración de RViz y el nodo `goto_point.py` |
| `tractor_interfaces` | Mensajes para comandar y leer el estado de los actuadores |

---

### Modelo del tractor (URDF)

El modelo `kubota_b2401` usa la geometría real del tractor:

| Parámetro | Valor |
|---|---|
| Distancia entre ejes | 1.56 m |
| Ancho de vía trasero | 0.85 m |
| Ancho de vía delantero | 0.73 m |
| Radio de rueda trasera | 0.38 m |
| Radio de rueda delantera | 0.252 m |
| Ancho de rueda trasera / delantera | 0.22 m / 0.16 m |
| Masa del chasis | 900 kg |
| Límite de dirección (ruedas) | ±0.733 rad (≈ 42°) |

En Gazebo, el plugin `gz-sim-ackermann-steering-system` mueve el modelo: recibe `/cmd_vel` y publica `/odom` y `/tf`.

---

### Nodo `goto_point.py`

Lleva el tractor a una coordenada con **control proporcional** y se detiene a menos de 0.25 m de la meta.

```mermaid
flowchart LR
    GOAL["/goal_pose<br/>geometry_msgs/Point"] --> N[ackermann_goto_point]
    ODOM["/odom<br/>nav_msgs/Odometry"] --> N
    N --> CMD["/cmd_vel<br/>geometry_msgs/Twist"]
```

| Parámetro | Valor |
|---|---|
| Frecuencia del lazo | 20 Hz |
| Ganancia lineal `kp_linear` | 0.5 |
| Ganancia angular `kp_angular` | 1.2 |
| Velocidad lineal máxima | 1.2 m/s |
| Velocidad angular máxima | 0.7 rad/s |
| Tolerancia de llegada | 0.25 m |

- **Error de rumbo:** el nodo calcula el ángulo hacia la meta y lo normaliza entre −π y π.
- **Freno en curvas:** la velocidad lineal se multiplica por `max(0.2, cos(error de rumbo))`, así el tractor desacelera en giros cerrados.
- **Saturación:** las órdenes se recortan a los límites del tractor.

!!! note "Velocidad máxima"
    El código permite hasta **1.2 m/s**, pero en la práctica el tractor llega como máximo a **0.83 m/s** (3 km/h, medido con el acelerador al máximo). El límite del código queda por encima de lo que el tractor puede alcanzar.

---

## Mensajes de los actuadores

**`ActuatorCommand.msg`**: orden a un actuador.

```text
float32 target_pos
float32 velocity
float32 acceleration
```

**`ActuatorState.msg`**: estado que reporta cada actuador.

```text
float32 current_pos
bool limit_switch_hit
bool hardware_error
```

`hardware_error` es la misma bandera que reporta el [volante](volante.md#protecciones) cuando se pierde el enlace UART o el bus I2C.

---

### Cómo correr la simulación

Requisitos: ROS 2 con `xacro`, `robot_state_publisher`, `joint_state_publisher_gui`, `rviz2`, Gazebo Harmonic y `ros_gz` (`ros_gz_sim`, `ros_gz_bridge`).

**Compilar**

```bash
cd ros2_ws
colcon build
source install/setup.bash
```

**Ver el modelo en RViz**

```bash
ros2 launch kubota_description display.launch.py
```

**Simular en Gazebo**

```bash
ros2 launch kubota_description gazebo.launch.py
```

**Mandar el tractor a un punto** (en otras dos terminales, con el workspace cargado)

```bash
ros2 run kubota_description goto_point.py
```

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/Point "{x: 5.0, y: 2.0, z: 0.0}"
```

!!! note "Siguiente paso"
    Los paquetes se están migrando a la **Jetson Nano**.
