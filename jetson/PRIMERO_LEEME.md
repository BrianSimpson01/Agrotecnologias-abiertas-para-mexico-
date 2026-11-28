# Ajuste ROS V7.3 — anticipación y registro para reducir el error lateral

Esta entrega prepara una comparación controlada; no garantiza alcanzar 5 cm.
No requiere reprogramar la Pico ni el ATtiny. El centro -0.2, el sentido creciente
hacia izquierda, el radio seleccionado y las protecciones permanecen como estaban.
La compensación heading_offset_deg del RTK no se modifica.

## 1. Instalación con respaldo

Con el tractor detenido, cerrar SOLO el nodo de navegación con Ctrl+C.
Conservar tractor-rtk y tractor-agent funcionando. El instalador rechaza navegación
activa y conserva la carpeta anterior completa, incluidos sus registros.

Desde PowerShell en la computadora, después de descargar el ZIP:

```powershell
scp "$env:USERPROFILE\Downloads\ajuste_RMSE_ROS_v7_3.zip" podadora@192.168.10.1:~/ros2_ws/
```

Desde una terminal SSH de la Jetson:

```bash
sudo docker exec -it tractor-rtk bash -c '
  python3 -m zipfile -e /ws/ajuste_RMSE_ROS_v7_3.zip /ws/actualizacion_v73 &&
  python3 /ws/actualizacion_v73/instalar_v73.py
'
```

Debe indicar INSTALADA V7.3 y la ruta del RESPALDO ANTERIOR. No inicia nodos.
No repetir homing por instalar ROS; si hubo reinicio de Pico o fallo, usar el
procedimiento habitual y el límite aprendido NUEVO. El programa no lee ese límite.

## 2. Primera comparación: anticipación 2 m

En la misma terminal SSH, guardar el límite del homing actual. Este comando
solo introduce un número en Bash, no ejecuta el homing:

```bash
read -r -p "Limite permitido del homing actual, en radianes: " LIMITE_HOME
printf 'LIMITE_HOME = %s rad\n' "$LIMITE_HOME"
```

Con homing completado, centro físico comprobado y conductor preparado:

```bash
sudo docker exec -it \
  -e ROS_DOMAIN_ID=0 \
  -e TRACTOR_LIMITE_HOME="${LIMITE_HOME:?Falta definir LIMITE_HOME}" \
  tractor-rtk bash -c '
    python3 /ws/tractor_rtk_volante_prueba/verificar_version.py &&
    source /opt/ros/iron/setup.bash &&
    source /ws/install/local_setup.bash &&
    python3 /ws/tractor_rtk_volante_prueba/rtk_volante_prueba.py \
      --ros-args \
      -p actuate:=true \
      -p supervised_motion:=true \
      -p map_mode:=true \
      -p use_learned_range:=true \
      -p curved_mode:=true \
      -p center_rad:=-0.2 \
      -p positive_shaft_is_right:=false \
      -p learned_limit_rad:="$TRACTOR_LIMITE_HOME" \
      -p max_shaft_rate:=0.50 \
      -p planning_radius_m:=3.5 \
      -p planning_budget_s:=8.0 \
      -p vehicle_radius_m:=3.0 \
      -p lookahead_m:=2.0 \
      -p record_csv:=true
  '
```

Para previsualizar primero sin accionar, usar actuate:=false. Avance y freno siguen
siendo manuales. Seleccionar meta detenido, esperar estimación de velocidad y
preparación de dirección. Mantener aproximadamente 0.10 m/s medidos por GPS y el
acelerador bajo que funcionó; frenar ante ALTO MANUAL o META ALCANZADA.

Repetir una ruta e inicio/orientación comparables. Cambiar solo lookahead_m:
3.0 es la referencia anterior; 2.0 es el primer ensayo; 1.5 queda para después de
revisar 2.0. La respuesta puede oscilar con anticipación pequeña. No cambiar a la
vez radio, rampa, centro y heading_offset. No retocar la geocerca para mejorar métricas.

Al terminar, detener el tractor y cerrar el nodo con Ctrl+C. Analizar su CSV:

```bash
sudo docker exec tractor-rtk python3 /ws/tractor_rtk_volante_prueba/analizar_csv.py --latest
```

La salida muestra la ruta del archivo y métricas separadas por meta/ruta. Si el
CSV reciente es de previsualización, no habrá métricas de actuación. También puede
indicarse la ruta exacta del CSV en vez de --latest. Los registros están bajo
~/ros2_ws/tractor_rtk_volante_prueba/registros en la Jetson. Cada archivo conserva
todos los estados; solo se selecciona avance para las estadísticas. No se elimina
el sesgo del RMSE ni se filtran errores grandes.

## 3. Comprobar el desplazamiento persistente y el rumbo

Si queda una trayectoria paralela a unos 10–16 cm, comprobar referencias y
calibración. Una anticipación menor no identifica ni corrige por sí sola la causa.

Pasada diagnóstica: nueva ejecución, sin enviar NINGUNA meta al mapa, en terreno
nivelado, con conducción y dirección manuales. Iniciar este registro pasivo:

```bash
sudo docker exec -it -e ROS_DOMAIN_ID=0 tractor-rtk bash -c '
  source /opt/ros/iron/setup.bash &&
  source /ws/install/local_setup.bash &&
  python3 /ws/tractor_rtk_volante_prueba/rtk_volante_prueba.py \
    --ros-args -p actuate:=false -p record_csv:=true
'
```

Esperar GGA 4 y velocidad disponible. Avanzar hacia DELANTE 10–15 m en una recta
despejada dentro del área permitida; no dar vuelta dentro de esa grabación. Detener
y cerrar con Ctrl+C. Después:

```bash
sudo docker exec tractor-rtk python3 /ws/tractor_rtk_volante_prueba/diagnosticar_rumbo_csv.py --latest
```

El script muestra la diferencia entre rumbo reportado y dirección del desplazamiento.
Rechaza archivos de navegación, pasos demasiado cortos o poco rectos. Repetir en
otra grabación en sentido opuesto, otra vez avanzando HACIA DELANTE, no en reversa.
La diferencia es diagnóstica y puede incluir deriva o geometría de antena. No
aplica ni prescribe automáticamente un heading_offset nuevo. Conservar los dos
CSV para revisar consistencia antes de ajustar.

También revalidar -0.2 como centro real y medir ángulos físicos por lado para
varias posiciones del eje y ambos sentidos de aproximación. La relación angular
actual sigue siendo provisional; CSV wheel_est_rad es una estimación, no sensor de llanta.

## 4. Respaldo y restauración

El instalador imprime la ruta exacta de la carpeta anterior. Con el tractor
detenido y navegación cerrada puede restaurarse esa carpeta; conservar primero
la carpeta V7.3 y los CSV. No mezclar módulos de versiones distintas.
La herramienta de restauración conserva automáticamente la carpeta reemplazada:

```bash
sudo docker exec -it tractor-rtk python3 /ws/actualizacion_v73/restaurar_paquete.py /ws/RESPALDO_IMPRESO/tractor_rtk_volante_prueba
```

Sustituir /ws/RESPALDO_IMPRESO por la ruta exacta indicada al instalar. La
herramienta no inicia nodos y rechaza restaurar mientras hay navegación activa.
El ZIP incluye además un respaldo del paquete ROS V7.2, sin firmware. Ninguno de
los pasos modifica firmware, parámetros del RTK o la configuración del mapa.

## 5. Validación y alcance

Las pruebas unitarias ejecutan el nodo con adaptadores ROS de prueba: no se ha
conectado esta entrega a la Jetson del usuario. validacion_modelo.json contiene
SIMULACIONES con planta ideal, no datos reales. Ayudan a comprobar que la
anticipación y un posible sesgo de rumbo producen efectos distintos; no predicen
una precisión garantizada. Los datos previos de campo permanecen sin modificar.

Los CSV registran una fila por timestamp de odometría distinto, no una garantía
de independencia física GNSS. El punto de referencia sigue siendo el publicado
en /rtk/odom (gps_link); no se introduce compensación de antena sin medirla.
Estos análisis no acreditan conformidad ISO 12188-2:2012 ni convierten los
objetivos del proyecto de 10/5 cm en límites impuestos por la norma.
