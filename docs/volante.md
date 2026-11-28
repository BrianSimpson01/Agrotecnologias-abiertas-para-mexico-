---
icon: material/steering
---

# Volante

El subsistema de dirección gira el volante con un **motor a pasos NEMA 23** acoplado por una **reducción 3:1**, y mide su posición real con un **encoder magnético absoluto AS5600**. No necesita interruptores de límite: con el homing encuentra sus topes y se centra solo.


<figure markdown="span">
  ![Subsistema del volante: motor con reducción de engranes 20:60 montado en la columna de dirección.](recursos/fotos/volante.jpg)
  <figcaption>Subsistema del volante: motor con reducción de engranes 20:60 montado en la columna de dirección.</figcaption>
</figure>

---

## Torque requerido

El torque para girar el volante se obtuvo de una **medición real con dinamómetro**: 2 kgf en el aro.

| Paso | Cálculo | Resultado |
|---|---|---|
| Fuerza | 2 kgf × 9.81 | 19.62 N |
| Radio del volante | 36.5 cm ÷ 2 | 0.1825 m |
| Torque en el volante | T = F · r = 19.62 × 0.1825 | **3.58 N·m** |
| Torque que debe dar el motor (reducción 3:1) | 3.58 ÷ 3 | 1.19 N·m |
| Margen | (3 N·m × 3) ÷ 3.58 N·m = 9 ÷ 3.58 | **2.51** |

- **Reducción 3:1:** el engrane del motor tiene 20 dientes y el del volante 60. El motor da 3 vueltas por cada vuelta del volante y el torque se multiplica por 3.
- **Recorrido:** el volante gira 450° de tope a tope (una vuelta y cuarto); el motor gira 1350°.

!!! warning "El margen es teórico"
    Usa el torque máximo de la ficha técnica y no descuenta pérdidas en los engranes ni la caída de torque del motor a pasos al aumentar la velocidad. El margen existe para absorber eso.

---

## Componentes

| Componente | Modelo | Función |
|---|---|---|
| Motor | NEMA 23 (cara de 57 mm), a pasos | Gira en incrementos fijos: contar pulsos es contar ángulo |
| Driver | DM860H (800 pasos por vuelta) | Amplificador entre el micro y el motor. Señales: Step y Direction |
| Encoder | AS5600 (efecto Hall, 12 bits) | Mide la orientación de un imán en el eje del motor: 0–4095 por vuelta |
| Lector del encoder | ATtiny412 | Lee el AS5600 por I2C y manda el ángulo a la Pico por UART |
| Controlador | Raspberry Pi Pico 1 (micro-ROS) | Calcula los pasos, verifica con el encoder y se comunica con ROS 2 |
| Red | Módulo Ethernet Wiznet por SPI | Enlace UDP con la Jetson Nano |
| Transmisión | Engranes 20 : 60 dientes | Reducción 3:1 |

El encoder es **absoluto**: al encender ya sabe su ángulo (uno incremental arranca en cero).

---

## Conexiones

| Pico 1 (GPIO) | Conecta a | Señal |
|---|---|---|
| GP1 | ATtiny412 (TX) | UART0 RX a 9600 baudios: ángulo del encoder |
| GP13 | DM860H | STEP (pulso activo en bajo, 100 µs) |
| GP15 | DM860H | DIR (a GND o en alta impedancia) |
| GP4 | Módulo Ethernet | SPI MISO |
| GP7 | Módulo Ethernet | SPI MOSI |
| GP6 | Módulo Ethernet | SPI SCK |
| GP5 | Módulo Ethernet | SPI CS |

| Red | Valor |
|---|---|
| IP de la Pico 1 | `192.168.10.177` |
| Agente micro-ROS (Jetson Nano) | `192.168.10.1`, puerto UDP `8888` |

---

## Procesamiento en dos capas

```mermaid
flowchart LR
    AS[AS5600<br/>encoder] -->|I2C| AT[ATtiny412]
    AT -->|UART 9600<br/>texto: 0–4095| PICO[Raspberry Pi Pico 1<br/>micro-ROS]
    PICO -->|STEP / DIR| DRV[DM860H]
    DRV --> MOT[NEMA 23]
    ROS[Jetson Nano<br/>ROS 2] <-->|Ethernet UDP| PICO
```

- **¿Por qué dos microcontroladores?** Para que la lectura del sensor nunca espere al control ni a la red. El ATtiny solo lee y envía; la Pico calcula y se comunica. También permite poner el sensor lejos de la tarjeta principal.
- **Trama de texto validada:** el ATtiny manda cada lectura como un número de 0 a 4095 en su propia línea. La Pico descarta cualquier línea que no sea un número en ese rango (por ejemplo, avisos `Error I2C:`), en lugar de convertirla en un cero.
- **Lógica multivuelta (`encAbs`):** el encoder regresa a 0 después de 4095. La Pico detecta ese salto y suma o resta una vuelta para tener una posición continua.
- **Sin bloqueos:** el lazo principal revisa el encoder, los comandos de ROS y los pulsos en cada vuelta, sin esperas largas.

### Tópicos ROS 2

| Tópico | Dirección | Frecuencia |
|---|---|---|
| `/tractor/steering/cmd` | ROS 2 → Pico (`ActuatorCommand`: ángulo en radianes del volante) | — |
| `/tractor/steering/state` | Pico → ROS 2 (`ActuatorState`: posición, límite y error) | 10 Hz |

A 0.83 m/s el tractor avanza 8.3 cm entre un mensaje y el siguiente, una resolución razonable a 3 km/h. Los campos `velocity` y `acceleration` del comando todavía no se usan.

### De radianes a pasos

El DM860H está configurado a **800 pasos por vuelta del motor** y el encoder va en el eje del motor. Con la reducción 3:1:

| Dato | Valor |
|---|---|
| Pasos por vuelta del motor | 800 |
| Pasos por vuelta del volante | 2,400 (0.15° por paso) |
| Cuentas del encoder por vuelta del volante | 12,288 (0.03° por cuenta) |
| Recorrido total del volante (450°) | 3,000 pasos |

```text
cuentas = ángulo_volante × 12,288 ÷ 2π
pasos   = cuentas × 800 ÷ 4,096
```

### Movimiento

| Parámetro | Valor |
|---|---|
| Velocidad inicial | 100 pulsos/s |
| Velocidad máxima | 400 pulsos/s |
| Aceleración y frenado (rampa) | 200 pulsos/s² |
| Tolerancia de posición | ±16 cuentas (≈ 0.47° del volante) |
| Ajustes finales | Hasta 6, de máximo 16 pasos cada uno, a 100 pulsos/s |
| Tiempo límite por movimiento | 90 s |

---

## Homing sin interruptores de límite

El homing **se inicia a mano**: con el mecanismo montado, se envía `H` por el monitor serial de la Pico. Una máquina de estados busca los dos topes físicos del volante y lo deja centrado.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Espera
    Espera --> Tope1: comando H
    Tope1 --> Pausa1: atasco detectado
    Pausa1 --> Tope2: 1 s
    Tope2 --> Pausa2: atasco detectado
    Pausa2 --> Centro: 1 s
    Centro --> Listo: encoder confirma el centro
```

1. **Búsqueda del primer tope:** el motor gira a unos 100 pulsos/s. Cada 400 ms compara el encoder; si avanzó 50 cuentas o menos, llegó al tope.
2. **Búsqueda del segundo tope:** después de una pausa de 1 s, gira hacia el otro lado y verifica con el encoder que de verdad invirtió el sentido.
3. **Mapeo:** el punto medio entre los topes se vuelve la referencia. El límite útil es la mitad del recorrido menos 200 cuentas de margen en cada extremo.
4. **Centrado:** lleva el volante a **0.055 rad** y espera a que el encoder lo confirme (hasta 3 correcciones). La navegación de la Jetson usa como centro real **−0.2 rad**, medido con las llantas derechas; un valor menor gira a la derecha.

Cumple el requisito de no invasivo y se adapta a otro tractor sin reprogramar el rango.

### Comandos por el monitor serial (115200 baudios)

| Comando | Acción |
|---|---|
| `H` | Inicia el homing |
| `P` | Detiene los pulsos; hay que repetir el homing |
| `D` | Muestra el estado del encoder (lecturas válidas, rechazadas, errores I2C, pulsos enviados) |

---

## Protecciones

1. **Límites virtuales:** la orden se recorta al rango aprendido en el homing, con 200 cuentas de margen en cada extremo. Al llegar al límite se publica `limit_switch_hit`.
2. **Límite de las ruedas:** en ROS 2, el modelo limita las ruedas delanteras a ±0.733 rad (≈ 42°) (`steer_limit` en el [modelo URDF](software.md#modelo-del-tractor-urdf)).
3. **Bandera `hardware_error`:** se publica si no hay lecturas válidas del encoder o si el sistema está en falla.
4. **Pérdida de comunicación con la Jetson:**
    - **Antes del homing:** la Pico se queda esperando al agente micro-ROS y no arranca. No aparece el mensaje de conexión exitosa en el serial.
    - **Durante la operación:** si falla la atención de comandos o la publicación del estado, la Pico detiene el motor y reporta un error.
5. **Corrección de pasos perdidos:** después de cada movimiento, la Pico espera lecturas nuevas del encoder y corrige la diferencia con pasos pequeños, así el volante llega al ángulo pedido.
6. **Falla bloqueada:** ante cualquier problema grave, la Pico deja de mandar pulsos y la falla se queda activa hasta reiniciarla. Se activa por:
    - más de 300 ms sin lecturas del encoder;
    - un salto del encoder de más de 1,800 cuentas entre lecturas;
    - desbordamiento de la UART del encoder;
    - no encontrar un tope en 75 s o no confirmar el centro;
    - no alcanzar la posición después de 6 ajustes.

---

## Piezas CAD

Archivos de SolidWorks del subsistema de dirección (piezas `.SLDPRT` y ensamble `.SLDASM`).

[:material-download: Descargar piezas del volante (.zip, 1.8 MB)](recursos/cad/Piezas_Volante.zip){ .md-button .md-button--primary }

| Archivo | Tipo | Descripción |
|---|---|---|
| `Volante.SLDASM` | Ensamble | Ensamble completo del subsistema |
| `Abrazaera.SLDPRT` | Pieza | Abrazadera de montaje al volante |
| `caja_motor_direccion.SLDPRT` | Pieza | Caja del motor de dirección |
| `driving_wheel_120mm.SLDPRT` | Pieza | Engrane del volante (120 mm) |
| `motor_gear_40mm.SLDPRT` | Pieza | Engrane del motor (40 mm) |
| `nema 27.SLDPRT` | Pieza | Modelo del motor a pasos |

!!! tip "Cómo abrirlos"
    Descomprime el `.zip` y abre `Volante.SLDASM` en SolidWorks, con todas las piezas en la misma carpeta.

---

## PCB

El volante lleva su propia **PCB de actuador**, el mismo diseño que usan la palanca y los pistones. Descargas y detalles en [Tablero → PCB de actuador](tablero.md#pcb-de-actuador).

---

## Código

### Pico 1: control del volante

Firmware de la **Pico 1** (versión 3.0), escrito con el núcleo Arduino-Pico y `micro_ros_arduino`.

[:material-download: Descargar `pico1_volante.ino`](recursos/firmware/pico1_volante.ino){ .md-button .md-button--primary }

??? example "Ver el código completo"

    ```cpp
    --8<-- "firmware/pico1_volante/pico1_volante.ino"
    ```


### ATtiny412: lectura del encoder

El ATtiny412 lee el AS5600 y manda el ángulo a la Pico.

| Parámetro | Valor |
|---|---|
| Bus I2C | 100 kHz, dirección del AS5600 `0x36` |
| Registro leído | `0x0C` (RAW ANGLE, 12 bits) |
| Salida | UART a 9600 baudios, un número de 0 a 4095 por línea |
| Frecuencia | Una lectura cada ~10 ms |
| Errores | Manda `Error I2C: n` o `Bytes recibidos: n`; la Pico los descarta y los cuenta |

[:material-download: Descargar `attiny412_encoder.ino`](recursos/firmware/attiny412_encoder.ino){ .md-button .md-button--primary }

??? example "Ver el código completo"

    ```cpp
    --8<-- "firmware/attiny412_encoder/attiny412_encoder.ino"
    ```
