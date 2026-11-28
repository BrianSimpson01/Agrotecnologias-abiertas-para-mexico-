# Comandos V7.2-rutas-diagnostico — Jetson mediante SSH

Tractor detenido y frenado para instalar, hacer homing y seleccionar meta.
Centro observado: -0.200 rad. Menor target_pos = derecha desde el asiento.
El avance/freno siguen siendo manuales. No arrancar la V7 anterior para navegar
con este sentido físico. El comparador de geometría puede usarse sin actualizar firmware. Para resolver
la corrupción de tramas del encoder hay que cargar AMBOS programas de firmware_crc/
(ver firmware_crc/LEEME_CRC.md). No iniciar pruebas de avance con hardware_error=true.

## Instalar la actualización

Descargar el ZIP con el nombre exacto `tractor_rtk_volante_v7_2_rutas_crc.zip`
en Descargas de Windows. Cerrar el nodo de navegación con Ctrl+C, conservando
tractor-agent y tractor-rtk. En PowerShell:

```powershell
scp "$env:USERPROFILE\Downloads\tractor_rtk_volante_v7_2_rutas_crc.zip" podadora@192.168.10.1:~/ros2_ws/
ssh podadora@192.168.10.1
```

Ya en la Jetson:

```bash
sudo docker exec tractor-rtk python3 -m zipfile -e /ws/tractor_rtk_volante_v7_2_rutas_crc.zip /ws/actualizacion_v72
sudo docker exec tractor-rtk python3 /ws/actualizacion_v72/instalar_v72.py
sudo docker exec tractor-rtk python3 /ws/tractor_rtk_volante_prueba/verificar_version.py
```

El instalador rechaza una navegación activa. Comprueba integridad, instala solo
la carpeta del controlador y muestra el respaldo `respaldo_antes_v72_...`.
No inicia navegación, no publica órdenes ni altera RTK, mapa o firmware.
Si el ZIP se descargó con otro nombre, renombrarlo primero al indicado.

## Comparación de rutas sin movimiento ni necesidad de Pico saludable

Después de instalar ROS, se puede comparar el caso real guardado:

```bash
sudo docker exec tractor-rtk python3 /ws/tractor_rtk_volante_prueba/comparar_rutas.py --snapshot /ws/tractor_rtk_volante_prueba/fixtures/caso_2026_11_24.json
```

O la última ruta guardada por el nodo:

```bash
sudo docker exec tractor-rtk python3 /ws/tractor_rtk_volante_prueba/comparar_rutas.py
```

No carga ROS, no publica y no toca firmware. Un radio menor debe validarse
físicamente después de tener el encoder operativo. En el caso recibido, radio9.5
permite unos13.3m frente a65.3m a radio10; la comparación no cambia el radio solo.

## Firmware antes de volver a actuar

El ZIP incluye firmware_crc/ con los sketches completos y guía de actualización.
Primero Pico V4.0 CRC16, luego ATtiny CRC y finalmente reinicio de Pico con agente
funcionando. Antes de ambos programas no se espera recibir encoder válido.
Hacer D, H y comprobar centro/estado. Conservar placa/core/reloj/programador
usados anteriormente. El instalador ROS no flashea microcontroladores.

## Terminal A: agente

Abrir PowerShell y entrar por SSH:

```powershell
ssh podadora@192.168.10.1
```

```bash
sudo docker ps --format 'table {{.Names}}\t{{.Status}}'
```

Si tractor-agent ya funciona, observarlo:

```bash
sudo docker logs --tail 20 -f tractor-agent
```

Si no existe, arrancarlo y mantener esta terminal abierta:

```bash
sudo docker run -it --rm --name tractor-agent --network host -e ROS_DOMAIN_ID=0 microros/micro-ros-agent:iron udp4 --port 8888 -v6
```

Si existe pero está detenido, usar `sudo docker start -ai tractor-agent`.
Hacer el homing por monitor serie 115200, comando H, después de arrancar el agente.
No reiniciar la Pico después del home sin repetirlo. Anotar su límite aprendido.

## Terminal B: RTK y mapa

Abrir otra conexión SSH con el mismo comando. Revisar adaptadores:

```bash
ls -l /dev/serial/by-id/
```

Los identificadores confirmados son CP2102=radio y 1a86=UM982. La asignación
siguiente conserva los nombres esperados DENTRO del contenedor, aunque cambie
el número ttyUSB del host. No intercambiar también los parámetros YAML.
Si tractor-rtk ya está funcionando, observarlo:

```bash
sudo docker logs --tail 30 -f tractor-rtk
```

Si no existe, ejecutar:

```bash
sudo docker run -it --rm --name tractor-rtk \
  --network host \
  --device "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0:/dev/ttyUSB0" \
  --device "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0:/dev/ttyUSB1" \
  -e ROS_DOMAIN_ID=0 -v "$HOME/ros2_ws:/ws" -w /ws \
  tractor-rtk:iron bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && ros2 launch tractor_rtk_bridge rtk.launch.py config:=/ws/src/tractor_rtk_bridge/config/tractor_rtk.yaml"
```

Si existe pero está detenido, usar `sudo docker start -ai tractor-rtk`.
Tras desconexión/reconexión USB puede ser necesario recrear este contenedor.

## Terminal C: comprobaciones y previsualización

Abrir otra conexión SSH. Ejecutar cada comando por separado:

```bash
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && timeout 10s ros2 topic echo /tractor/steering/state tractor_interfaces/msg/ActuatorState --once"
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && timeout 15s ros2 topic echo /rtk/gga_quality std_msgs/msg/UInt8"
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && timeout 10s ros2 topic echo /rtk/odom nav_msgs/msg/Odometry --once"
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && ros2 topic info /tractor/steering/cmd"
```

Antes de actuar: limit_switch_hit=false, hardware_error=false, GGA=4 reciente,
odometría nueva, homing confirmado y Publisher count=0 en steering/cmd.
Las velocidades twist en odom no están implementadas; sus ceros no son una
medición de velocidad. El programa estima velocidad a partir de posiciones.

Introducir el número positivo del límite que mostró el home de HOY, sin +/-:

```bash
read -r -p "Limite permitido del homing de hoy, en radianes: " LIMITE_HOME
```

Primero previsualizar, con tractor detenido:

```bash
sudo docker exec -it -e ROS_DOMAIN_ID=0 -e TRACTOR_LIMITE_HOME="$LIMITE_HOME" tractor-rtk bash -c '
  python3 /ws/tractor_rtk_volante_prueba/verificar_version.py &&
  source /opt/ros/iron/setup.bash &&
  source /ws/install/local_setup.bash &&
  python3 /ws/tractor_rtk_volante_prueba/rtk_volante_prueba.py \
    --ros-args -p actuate:=false -p supervised_motion:=true \
    -p map_mode:=true -p use_learned_range:=true -p curved_mode:=true \
    -p center_rad:=-0.2 -p positive_shaft_is_right:=false \
    -p max_shaft_rate:=0.50 -p learned_limit_rad:="$TRACTOR_LIMITE_HOME" \
    -p planning_radius_m:=12.0 -p vehicle_radius_m:=3.0
'
```

Esperar GGA=4 y v_GPS_est numérica cerca de cero ANTES de enviar una meta.
Abrir http://192.168.10.1:5000, seleccionar y enviar una meta interior.
Ver RUTA CALCULADA y objetivos calculados. La salida es steering/preview y el
volante no se moverá; no tiene que alcanzar el objetivo en este modo.
Rueda calculada positiva=izquierda ROS -> objetivo_eje mayor que -0.2.
Rueda calculada negativa=derecha -> objetivo_eje menor que -0.2.
La vista http://192.168.10.1:5000/static/ruta_curva.html es una instantánea,
no seguimiento en vivo ni confirmación de que la navegación siga activa.

Para comparar la ruta más corta del caso entregado, usar en la previsualización
`-p planning_radius_m:=9.5` en lugar de12.0. Es un cambio explícito de radio:
no realizar avance hasta tener el encoder operativo y validar el giro físico.
El radio no se cambia con ros2 param set durante una ejecución.

## Comprobación estacionaria de centro y sentido

Cerrar la previsualización con Ctrl+C. Con tractor inmovilizado, motor del tractor
apagado y home completado, comprobar otra vez steering/cmd Publisher count=0.
Los siguientes comandos SÍ mueven el volante. Ejecutarlos uno por uno,
esperar a que termine y observar current_pos y llantas desde el asiento:

```bash
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && ros2 topic pub --once /tractor/steering/cmd tractor_interfaces/msg/ActuatorCommand '{target_pos: -0.2, velocity: 0.0, acceleration: 0.0}'"
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && ros2 topic pub --once /tractor/steering/cmd tractor_interfaces/msg/ActuatorCommand '{target_pos: -0.5, velocity: 0.0, acceleration: 0.0}'"
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && ros2 topic pub --once /tractor/steering/cmd tractor_interfaces/msg/ActuatorCommand '{target_pos: -0.2, velocity: 0.0, acceleration: 0.0}'"
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && ros2 topic pub --once /tractor/steering/cmd tractor_interfaces/msg/ActuatorCommand '{target_pos: 0.1, velocity: 0.0, acceleration: 0.0}'"
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && ros2 topic pub --once /tractor/steering/cmd tractor_interfaces/msg/ActuatorCommand '{target_pos: -0.2, velocity: 0.0, acceleration: 0.0}'"
```

Esperado según observación actual: -.2 rectas, -.5 derecha, +.1 izquierda.
Si no coincide, detener prueba y revisar centro/sentido antes de avanzar.
No son grados de llanta: target_pos se expresa en radianes del eje del volante.
velocity y acceleration se ignoran en el firmware revisado; aplica rampa propia.

## Diagnóstico de un nuevo bloqueo

El nodo escribe el último bloqueo con estado y edades en:

```bash
sudo docker exec tractor-rtk cat /ws/tractor_rtk_volante_prueba/diagnostico_ultimo_bloqueo.json
```

hardware_error=true significa fallo reportado por la Pico: leer D/primer FALLO.
Muestra desactualizada con hardware_error=false significa que no llegó estado
válido dentro de0.5s: revisar agente/transporte. El tiempo no se amplía.
Con firmware V4, CRC_rechazadas corresponde a transporte; SALTO con CRC válido indica
que la lectura ya saltó en el origen o pasó íntegra como salto: la protección
permanece retenida. No reenviar metas para intentar tapar hardware_error=true.

## Actuación con conductor, después de las comprobaciones

Cerrar cualquier nodo de previsualización/navegación previo. Mantener el tractor
detenido al arrancar. Si se abrió otra sesión SSH, volver a introducir LIMITE_HOME.

```bash
sudo docker exec -it -e ROS_DOMAIN_ID=0 -e TRACTOR_LIMITE_HOME="$LIMITE_HOME" tractor-rtk bash -c '
  python3 /ws/tractor_rtk_volante_prueba/verificar_version.py &&
  source /opt/ros/iron/setup.bash &&
  source /ws/install/local_setup.bash &&
  python3 /ws/tractor_rtk_volante_prueba/rtk_volante_prueba.py \
    --ros-args -p actuate:=true -p supervised_motion:=true \
    -p map_mode:=true -p use_learned_range:=true -p curved_mode:=true \
    -p center_rad:=-0.2 -p positive_shaft_is_right:=false \
    -p max_shaft_rate:=0.50 -p learned_limit_rad:="$TRACTOR_LIMITE_HOME" \
    -p planning_radius_m:=12.0 -p vehicle_radius_m:=3.0
'
```

Esperar velocidad numérica cerca de cero, seleccionar meta NUEVA con tractor
detenido, revisar ruta y esperar DIRECCIÓN PREPARADA antes de iniciar avance.
Primera prueba corta con conductor a 0.10–0.15 m/s; controlar embrague, palanca,
acelerador y freno manualmente. Low/primera/tortuga no garantiza esa velocidad.
Ante ALTO MANUAL o META ALCANZADA el conductor frena. El bloqueo no frena, no
reanuda solo y mantiene el volante medido si el estado sigue siendo fiable.
No ampliar 0.50 m de desviación sin recalcular el margen de trayectoria.

## Cierre

Detener y frenar el tractor. Cerrar navegación con Ctrl+C. Para terminar todo:

```bash
sudo docker stop tractor-rtk tractor-agent
sudo shutdown -h now
```

El instalador guarda la versión anterior para inspección/rollback. Ese código
anterior conserva el sentido antiguo: restaurarlo no confirma que sea apto para
navegar con la dirección física observada ahora.
