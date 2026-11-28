---
icon: material/book-open-variant
---

# Uso

Cómo revisar, encender, operar y apagar el kit con seguridad.

!!! danger "Paro de emergencia"
    El paro de emergencia es **la persona que va montada en el tractor**. Durante toda la operación autónoma debe ir sentada, lista para meter los pies o las manos en los mandos, detener la máquina y **apagar el tractor**. Ante cualquier movimiento raro, primero detén el tractor y después averigua qué pasó.

---

## Antes de encender

Revisa esto cada vez, con el tablero apagado y el motor del tractor apagado:

- [ ] Hay una persona asignada para ir montada en el tractor como paro de emergencia, y sabe cómo detenerlo y apagarlo.
- [ ] El tractor está en un lugar plano y despejado, con el freno de mano puesto.
- [ ] Los tres mecanismos están bien sujetos a su base y a los mandos.
- [ ] Ningún cable está suelto, pelado o atorado en una parte que se mueve.
- [ ] Las antenas están firmes y su cable bien conectado.

---

## Encendido

Enciende primero lo que piensa y al final lo que mueve.

1. Conecta el tablero a la batería del tractor (12 V).
2. Verifica que la Jetson Nano y las tres Pico encendieron (sus luces indicadoras).
3. Confirma que los tres mecanismos están en su posición de descanso.
4. Activa la energía de los motores (24 V).
5. Con el agente micro-ROS funcionando, haz el **homing** del volante: en el monitor serial de la Pico 1 (115200 baudios) envía `H`. Busca sus dos topes y se centra. No toques el volante mientras tanto y **anota el límite aprendido** que muestra.
6. Arranca la navegación y envía la meta (ver abajo).

## Envío de coordenadas

Las coordenadas se mandan desde una computadora conectada a la red Wi-Fi de la Jetson.

1. Enciende la Jetson.
2. Conecta tu computadora a su Wi-Fi:
    - **Red:** `Tractor-Jetson`
    - **Contraseña:** la tiene el equipo.
3. Conecta un monitor y un teclado a la Jetson y abre una terminal.
4. Arranca el servidor del mapa:
    ```bash
    cd ~/mapa_tractor
    source .venv/bin/activate
    python servidor.py
    ```
5. Abre el mapa en el navegador de tu computadora, en **<http://10.42.0.1:5000>**.
6. Envía la meta desde la página de ruta: **<http://192.168.10.1:5000/static/ruta_curva.html>**.

<figure markdown="span">
  ![Dashboard de navegación: área de trabajo delimitada en el lote de la Ibero Puebla y objetivo enviado al tractor.](recursos/fotos/uso_dashboard.jpg){ width="650" }
  <figcaption>Dashboard de navegación: área de trabajo delimitada en el lote de la Ibero Puebla y objetivo enviado al tractor.</figcaption>
</figure>

## Arranque de la navegación

Todo corre en contenedores Docker de la Jetson. Desde la computadora se entra por SSH con `ssh podadora@192.168.10.1`, en tres terminales.

=== "A · Agente micro-ROS"

    ```bash
    sudo docker run -it --rm --name tractor-agent --network host -e ROS_DOMAIN_ID=0 \
      microros/micro-ros-agent:iron udp4 --port 8888 -v6
    ```

    Si ya existe: `sudo docker start -ai tractor-agent`. Después de esto se hace el homing (`H`).

=== "B · RTK y mapa"

    ```bash
    sudo docker run -it --rm --name tractor-rtk --network host \
      --device "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0:/dev/ttyUSB0" \
      --device "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0:/dev/ttyUSB1" \
      -e ROS_DOMAIN_ID=0 -v "$HOME/ros2_ws:/ws" -w /ws \
      tractor-rtk:iron bash -c "source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash && ros2 launch tractor_rtk_bridge rtk.launch.py config:=/ws/src/tractor_rtk_bridge/config/tractor_rtk.yaml"
    ```

    El CP2102 es el radio y el 1a86 es el UM982. Si ya existe: `sudo docker start -ai tractor-rtk`.

=== "C · Navegación"

    ```bash
    read -r -p "Limite permitido del homing de hoy, en radianes: " LIMITE_HOME
    sudo docker exec -it -e ROS_DOMAIN_ID=0 -e TRACTOR_LIMITE_HOME="$LIMITE_HOME" tractor-rtk bash -c '
      python3 /ws/tractor_rtk_volante_prueba/verificar_version.py &&
      source /opt/ros/iron/setup.bash && source /ws/install/local_setup.bash &&
      python3 /ws/tractor_rtk_volante_prueba/rtk_volante_prueba.py --ros-args \
        -p actuate:=true -p supervised_motion:=true -p map_mode:=true \
        -p use_learned_range:=true -p curved_mode:=true \
        -p center_rad:=-0.2 -p positive_shaft_is_right:=false \
        -p learned_limit_rad:="$TRACTOR_LIMITE_HOME" -p max_shaft_rate:=0.50 \
        -p planning_radius_m:=3.5 -p planning_budget_s:=8.0 \
        -p vehicle_radius_m:=3.0 -p lookahead_m:=2.0 -p record_csv:=true
    '
    ```

    Para **previsualizar sin mover el volante**, usa `actuate:=false`.

**Antes de mover el tractor**, comprueba:

- [ ] `limit_switch_hit=false` y `hardware_error=false` en `/tractor/steering/state`.
- [ ] Calidad GGA = 4 (RTK fijo) y odometría reciente en `/rtk/odom`.
- [ ] Homing confirmado y nadie más publicando en `/tractor/steering/cmd`.
- [ ] La velocidad estimada por GPS aparece cerca de cero.

Luego selecciona la meta **con el tractor detenido**, revisa la ruta calculada y espera **DIRECCIÓN PREPARADA**.

## Operación

<figure markdown="span">
  ![Prueba de navegación autónoma en la Ibero Puebla, con el operador montado como paro de emergencia.](recursos/fotos/uso_campo.jpg){ width="650" }
  <figcaption>Prueba de navegación autónoma en la Ibero Puebla, con el operador montado como paro de emergencia.</figcaption>
</figure>

- La navegación ([ver Software](software.md#navegacion-en-la-jetson-v73)) **solo mueve el volante**: sigue una ruta curva dentro del terreno de la Ibero.
- El conductor maneja embrague, palanca, acelerador y freno, a unos **0.10–0.15 m/s** medidos por GPS, con el acelerador bajo.
- Ante **ALTO MANUAL** (velocidad mayor que 0.30 m/s, desviación lateral mayor que 0.50 m, etc.) o **META ALCANZADA**, el conductor frena. El programa no frena ni reanuda solo.
- Si aparece un **bloqueo** (sin RTK fijo, estado de la Pico atrasado o `hardware_error`), el volante se queda donde está. No reenvíes metas para taparlo: revisa `diagnostico_ultimo_bloqueo.json`.
- Al terminar, detén el tractor, cierra la navegación con ++ctrl+c++ y analiza el recorrido con `analizar_csv.py --latest`.

## Apagado

Al revés que el encendido.

1. Detén el programa de manejo.
2. Espera a que los mecanismos regresen a descanso (freno aplicado, nada empujando el acelerador).
3. Corta la energía de los motores.
4. Desconecta el tablero de la batería del tractor.


---

## Si algo sale mal

| Qué notas | Qué hacer |
|---|---|
| Un mecanismo se mueve solo o no se detiene | La persona montada toma los mandos, detiene la máquina y apaga el tractor |
| Olor a quemado, humo o un cable caliente | Corta la alimentación principal y no vuelvas a encender hasta revisar |
| Un mecanismo no se mueve | Apaga y revisa que sus cables de potencia y de información estén bien conectados |
| El tractor no sigue el camino | Detén el programa y revisa las antenas, el USB del UM982 y el USB del radio en la Jetson |
| La posición brinca o tiene error de metros | No están llegando las correcciones: revisa el radio del rover y que la estación base esté encendida y transmitiendo |
| `hardware_error` activo en la telemetría | Se cortó el enlace UART o el I2C del encoder del volante: revisa ese cableado |

---

## Pruebas de campo

Los resultados de las primeras pruebas están en [Resultados](resultados.md).

Es la única etapa pendiente. Sirve para medir el **error de seguimiento de ruta**: qué tanto se separa el tractor de la línea que debía recorrer.

1. Planear una ruta de prueba.
2. Grabar la posición real con GNSS-RTK durante el recorrido.
3. Comparar punto por punto contra la ruta planeada.
4. Resumir la desviación lateral con el **RMSE** (raíz del error cuadrático medio).

!!! warning "Definir la referencia"
    El objetivo de 5 % de error necesita una referencia: porcentaje de la longitud de la ruta, del ancho de trabajo o un RMSE lateral en metros. Definirla antes de las pruebas.
