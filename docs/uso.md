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
5. Espera el **homing** del volante: busca sus dos topes y se centra en 0.0 rad. No toques el volante mientras tanto.
6. Inicia el programa de manejo y envía las coordenadas (ver abajo).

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

## Operación

<figure markdown="span">
  ![Prueba de navegación autónoma en la Ibero Puebla, con el operador montado como paro de emergencia.](recursos/fotos/uso_campo.jpg){ width="650" }
  <figcaption>Prueba de navegación autónoma en la Ibero Puebla, con el operador montado como paro de emergencia.</figcaption>
</figure>

- ROS 2 recibe la posición del GNSS-RTK y los obstáculos del LiDAR.
- `goto_point.py` ([ver Software](software.md)) lleva el tractor hacia cada punto con **control proporcional** y se da por llegado a menos de 0.25 m.
- Las órdenes se saturan a 0.7 rad/s de velocidad angular y 1.2 m/s de velocidad lineal; el tractor alcanza como máximo 0.83 m/s.
- El modelo usa la geometría del tractor: distancia entre ejes 1.56 m; ancho de vía 0.85 m atrás y 0.73 m adelante.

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
