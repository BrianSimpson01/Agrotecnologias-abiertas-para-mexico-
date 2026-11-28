#include <Arduino.h>
#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <tractor_interfaces/msg/actuator_command.h>
#include <tractor_interfaces/msg/actuator_state.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef __locale_ctype_ptr
#undef __locale_ctype_ptr
#endif
extern "C" {
  const char * __locale_ctype_ptr(void) {
    static const char ctype_dummy[257] = {0};
    return ctype_dummy + 1;
  }
}

// Cableado y transporte verificados en banco con la Jetson.
#define ETH_MISO_PIN 4
#define ETH_MOSI_PIN 7
#define ETH_SCK_PIN  6
#define ETH_CS_PIN   5
#define PIN_ENCODER  1
#define PIN_STEP    13
#define PIN_DIR     15
// GP1 es RX de UART0. Se conserva el cableado del ATtiny y 9600 baudios.
// La UART usa recepción por hardware en vez de SoftwareSerial/PIO.
auto &attiny = Serial1;

byte mac[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};
IPAddress pico_ip(192, 168, 10, 177);
IPAddress agent_ip(192, 168, 10, 1);
const uint16_t agent_port = 8888;
EthernetUDP udp;

// ---------------- PARAMETROS EDITABLES ----------------
const float STEPS_PER_REV_MOTOR = 800.0f;  // Confirmado en el driver.
const float GEAR_RATIO = 3.0f;
const long ENCODER_COUNTS_PER_REV = 4096;
const float COUNTS_PER_VOLANTE_REV = ENCODER_COUNTS_PER_REV * GEAR_RATIO;

// target_pos y current_pos se expresan en RADIANES DEL VOLANTE.
// La conversion desde el encoder del motor incluye la reduccion 3:1.
// El rango util se aprende entre los dos topes durante el homing.
// Se reserva un margen de 200 cuentas en cada extremo.
// El nodo del mapa ya usa +0.055 como centro. El home terminara ahi.
// target_pos/current_pos usan la misma referencia que ese nodo del mapa.
const float STRAIGHT_POSITION_RAD = 0.055f;
const long STRAIGHT_POSITION_COUNTS = lroundf(
    STRAIGHT_POSITION_RAD * COUNTS_PER_VOLANTE_REV / (2.0f * PI));
const long END_MARGIN_COUNTS = 200;
const long HOME_TOLERANCE_COUNTS = 16;

const unsigned long HOME_STEP_INTERVAL_US = 10000;  // Home: ~100 pulsos/s.
const float MOVE_START_PPS = 100.0f;
const float MOVE_MAX_PPS = 400.0f;  // Velocidad maxima normal, pulsos/s.
const float MOVE_ACCEL_PPS2 = 200.0f;  // Rampa de aceleracion y frenado.
const float CORRECTION_PPS = 100.0f;  // Ajustes finales lentos.
const unsigned long STALL_CHECK_MS = 400;
const long STALL_TOLERANCE_COUNTS = 50;
const long MIN_SEARCH_PROGRESS_COUNTS = 80;
const unsigned long WALL_PAUSE_MS = 1000;
const unsigned long HOME_SETTLE_MS = 400;
// Conserva el presupuesto anterior de ~7500 pulsos por busqueda a menor velocidad.
const unsigned long HOMING_SEARCH_TIMEOUT_MS = 75000;
const unsigned long HOME_CENTER_TIMEOUT_MS = 55000;
const uint8_t MAX_HOME_CORRECTIONS = 3;

// Ajuste final del firmware de Ubuntu con la tolerancia probada en banco.
const long POSITION_TOLERANCE_COUNTS = 16;
const unsigned long POSITION_SETTLE_MS = 400;
const long MAX_CORRECTION_STEPS = 16;          // Maximo por intento de ajuste.
const uint8_t MAX_POSITION_CORRECTIONS = 6;
// Un recorrido completo puede durar casi tanto como la busqueda entre topes.
// Se permiten 75 s de recorrido y 15 s adicionales para los ajustes finales.
const unsigned long POSITION_TIMEOUT_MS = HOMING_SEARCH_TIMEOUT_MS + 15000;

// Se acepta un salto menor que media vuelta; una discontinuidad causa fallo
// en vez de seguir publicando una posicion que haya perdido vueltas.
const int MAX_ENCODER_DELTA_COUNTS = 1800;
// Si se excede este intervalo, la referencia multivuelta deja de ser fiable.
const unsigned long MAX_ENCODER_GAP_MS = 300;

// ---------------- ESTADO ----------------
enum HomingStage {
  SEEK_FIRST_WALL, PAUSE_FIRST_WALL, SEEK_SECOND_WALL,
  PAUSE_SECOND_WALL, RETURN_TO_CENTER, READY, FAULT, WAIT_FOR_HOME
};
HomingStage homing_stage = WAIT_FOR_HOME;
bool is_homed = false;
bool hw_error = true;
bool fault_latched = false;
bool ros_initialized = false;
bool encListo = false;
int ultimoRaw = 0;
long encAbs = 0;
long lim1_enc = 0;
long safe_limit_enc = 0;
int sync_sign = 1;  // Signo del encoder para DIR conectado a GND.
long current_step_pos = 0;
long target_step_pos = 0;
unsigned long last_step_micros = 0;
unsigned long last_uart_rx = 0;
unsigned long encoder_samples = 0;
unsigned long encoder_lines_rejected = 0;
unsigned long encoder_i2c_reports = 0;
unsigned long encoder_uart_overflows = 0;
unsigned long step_pulses_sent = 0;
unsigned long step_pulses_at_last_rx = 0;
unsigned long stage_start = 0;
unsigned long last_stall_check = 0;
unsigned long stall_sample_start = 0;
long last_enc_at_check = 0;
long search_start_enc = 0;
long first_search_travel = 0;
bool settling = false;
unsigned long settle_start = 0;
unsigned long settle_sample_start = 0;
long settle_last_enc = 0;
uint8_t home_corrections = 0;
char buf[32];  // Tambien permite contar los avisos I2C del ATtiny.
uint8_t idx = 0;
bool line_overflow = false;
bool encoder_frame_aligned = false;
bool goal_received = false;
bool position_active = false;
bool position_settling = false;
long desired_encoder_counts = 0;
uint8_t position_corrections = 0;
unsigned long position_start = 0;
unsigned long position_settle_start = 0;
unsigned long position_settle_samples = 0;
long position_settle_enc = 0;
float move_speed_pps = MOVE_START_PPS;
int move_direction = 0;

// Ultimas tramas numericas recibidas, incluida la que causa un salto.
// Solo diagnostico: no se filtran saltos ni se reconstruyen vueltas perdidas.
const uint8_t ENCODER_TRACE_SIZE = 8;
struct EncoderTrace {
  int raw;
  unsigned long at_ms;
  unsigned long pulses;
};
EncoderTrace encoder_trace[ENCODER_TRACE_SIZE];
uint8_t encoder_trace_next = 0;
uint8_t encoder_trace_count = 0;

// ---------------- TRANSPORTE UDP ----------------
bool pico_eth_transport_open(struct uxrCustomTransport *) {
  return udp.begin(agent_port);
}
bool pico_eth_transport_close(struct uxrCustomTransport *) {
  udp.stop();
  return true;
}
size_t pico_eth_transport_write(struct uxrCustomTransport *, const uint8_t *data,
                               size_t len, uint8_t *) {
  udp.beginPacket(agent_ip, agent_port);
  udp.write(data, len);
  return udp.endPacket() ? len : 0;
}
size_t pico_eth_transport_read(struct uxrCustomTransport *, uint8_t *data,
                              size_t len, int timeout, uint8_t *) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)timeout) {
    int packet_size = udp.parsePacket();
    if (packet_size > 0) {
      int n = udp.read(data, packet_size > (int)len ? len : packet_size);
      return n > 0 ? (size_t)n : 0;
    }
    delay(1);
  }
  return 0;
}

rcl_publisher_t publisher;
rcl_subscription_t subscriber;
tractor_interfaces__msg__ActuatorCommand msg_cmd;
tractor_interfaces__msg__ActuatorState msg_state;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
unsigned long last_pub = 0;

// Prototipo explicito para el preprocesador de sketches Arduino.
void enter_stage(HomingStage next);

void latch_fault(const char *reason) {
  if (!fault_latched) {
    Serial.print("FALLO: ");
    Serial.println(reason);
    Serial.println("Se detienen los pulsos. Corrige la causa y reinicia la Pico.");
  }
  fault_latched = true;
  hw_error = true;
  is_homed = false;
  homing_stage = FAULT;
  position_active = false;
  target_step_pos = current_step_pos;
  digitalWrite(PIN_STEP, HIGH);
}

bool ros_ok(rcl_ret_t result) {
  if (result == RCL_RET_OK) return true;
  latch_fault("Error al inicializar o ejecutar micro-ROS.");
  return false;
}

long counts_to_steps(long counts) {
  return lroundf((float)counts * STEPS_PER_REV_MOTOR /
                 (float)ENCODER_COUNTS_PER_REV * sync_sign);
}

void enter_stage(HomingStage next) {
  homing_stage = next;
  stage_start = millis();
  last_stall_check = millis();
  last_enc_at_check = encAbs;
  search_start_enc = encAbs;
  stall_sample_start = encoder_samples;
  settling = false;
  Serial.print("Etapa homing: ");
  Serial.println((int)next);  // 0=tope1, 1=pausa1, 2=tope2, 3=pausa2, 4=centro, 5=listo.
}

void record_encoder_trace(int raw, unsigned long now) {
  encoder_trace[encoder_trace_next] = {raw, now, step_pulses_sent};
  encoder_trace_next = (encoder_trace_next + 1) % ENCODER_TRACE_SIZE;
  if (encoder_trace_count < ENCODER_TRACE_SIZE) ++encoder_trace_count;
}

void print_encoder_trace() {
  Serial.println("ENC HISTORIAL UART0-GP1 (antiguo -> reciente):");
  uint8_t first = (encoder_trace_next + ENCODER_TRACE_SIZE -
                   encoder_trace_count) % ENCODER_TRACE_SIZE;
  for (uint8_t i = 0; i < encoder_trace_count; ++i) {
    uint8_t slot = (first + i) % ENCODER_TRACE_SIZE;
    Serial.print("  ms=");
    Serial.print(encoder_trace[slot].at_ms);
    Serial.print(" raw=");
    Serial.print(encoder_trace[slot].raw);
    Serial.print(" pulsos_total=");
    Serial.println(encoder_trace[slot].pulses);
  }
}

void print_encoder_status() {
  Serial.print("ENC RX=");
  Serial.print(fault_latched ? "FALLO" : (encListo ? "OK" : "SIN_MUESTRA"));
  Serial.print(" raw=");
  Serial.print(encListo ? ultimoRaw : -1);
  Serial.print(" edad_ms=");
  Serial.print(encListo ? millis() - last_uart_rx : 0UL);
  Serial.print(" validas=");
  Serial.print(encoder_samples);
  Serial.print(" rechazadas=");
  Serial.print(encoder_lines_rejected);
  Serial.print(" I2C=");
  Serial.print(encoder_i2c_reports);
  Serial.print(" UART_overflow=");
  Serial.print(encoder_uart_overflows);
  Serial.print(" pulsos_total=");
  Serial.println(step_pulses_sent);
  if (fault_latched) print_encoder_trace();
}

void process_usb_commands() {
  while (Serial.available()) {
    const char command = Serial.read();
    if (command == 'P' || command == 'p') {
      is_homed = false;
      goal_received = false;
      position_active = false;
      position_settling = false;
      target_step_pos = current_step_pos;
      digitalWrite(PIN_STEP, HIGH);
      if (!fault_latched) {
        homing_stage = WAIT_FOR_HOME;
        Serial.println("PULSOS DETENIDOS. Envia H para repetir el homing.");
      }
    } else if (command == 'D' || command == 'd') {
      print_encoder_status();
    } else if (command == 'H' || command == 'h') {
      if (homing_stage != WAIT_FOR_HOME || hw_error || fault_latched) {
        Serial.println("Homing rechazado. Se requiere espera y encoder operativo.");
        continue;
      }
      first_search_travel = 0;
      Serial.println("Homing: tope 1 -> pausa -> tope 2 -> pausa -> centro verificado.");
      enter_stage(SEEK_FIRST_WALL);
    }
  }
}

void command_callback(const void *msgin) {
  const auto *cmd = (const tractor_interfaces__msg__ActuatorCommand *)msgin;
  if (!is_homed || hw_error || fault_latched) return;
  if (!isfinite(cmd->target_pos)) return;
  float counts = cmd->target_pos * COUNTS_PER_VOLANTE_REV / (2.0f * PI);
  if (counts > safe_limit_enc) counts = safe_limit_enc;
  if (counts < -safe_limit_enc) counts = -safe_limit_enc;
  long new_goal = lroundf(counts);
  // Un publicador repetitivo del MISMO objetivo no reinicia intentos ni el
  // tiempo limite; tampoco reactiva un ajuste ya completado.
  if (goal_received && new_goal == desired_encoder_counts) return;
  if (!position_active) {
    current_step_pos = counts_to_steps(encAbs);
    move_speed_pps = MOVE_START_PPS;
    move_direction = 0;
  }
  desired_encoder_counts = new_goal;
  goal_received = true;
  position_active = true;
  position_settling = false;
  position_corrections = 0;
  position_start = millis();
  // velocity y acceleration se mantienen sin uso, como en el original.
  target_step_pos = counts_to_steps(desired_encoder_counts);
  Serial.print("Objetivo efectivo (rad volante): ");
  Serial.println((float)desired_encoder_counts / COUNTS_PER_VOLANTE_REV * (2.0f * PI));
}

void accept_encoder_line() {
  if (fault_latched) return;
  if (line_overflow) {
    ++encoder_lines_rejected;
    return;
  }
  if (idx == 0) return;
  buf[idx] = '\0';
  if (strncmp(buf, "Error I2C:", 10) == 0 ||
      strncmp(buf, "Bytes recibidos:", 16) == 0) ++encoder_i2c_reports;
  // Solo numeros: "Error I2C: 2" y otros textos NO se convierten en un cero.
  for (uint8_t i = 0; i < idx; ++i) {
    if (buf[i] < '0' || buf[i] > '9') {
      ++encoder_lines_rejected;
      return;
    }
  }
  long raw = strtol(buf, NULL, 10);
  if (raw < 0 || raw > 4095) {
    ++encoder_lines_rejected;
    return;
  }
  unsigned long now = millis();
  record_encoder_trace((int)raw, now);
  if (!encListo) {
    ultimoRaw = (int)raw;
    encListo = true;
  } else {
    if (now - last_uart_rx > MAX_ENCODER_GAP_MS) {
      latch_fault("Intervalo excesivo entre lecturas del encoder.");
      print_encoder_status();
      return;
    }
    const int delta_raw = (int)raw - ultimoRaw;
    int d = delta_raw;
    if (d > 2048) d -= 4096;
    if (d < -2048) d += 4096;
    if (abs(d) > MAX_ENCODER_DELTA_COUNTS) {
      const int etapa = (int)homing_stage;
      ++encoder_lines_rejected;
      latch_fault("Salto ambiguo o excesivo del encoder.");
      Serial.print("ENC SALTO etapa=");
      Serial.print(etapa);
      Serial.print(" raw_anterior=");
      Serial.print(ultimoRaw);
      Serial.print(" raw_nuevo=");
      Serial.print(raw);
      Serial.print(" delta_raw=");
      Serial.print(delta_raw);
      Serial.print(" delta_corregido=");
      Serial.print(d);
      Serial.print(" dt_ms=");
      Serial.print(now - last_uart_rx);
      Serial.print(" pulsos_desde_lectura=");
      Serial.println(step_pulses_sent - step_pulses_at_last_rx);
      print_encoder_status();
      return;
    }
    encAbs += d;
    ultimoRaw = (int)raw;
  }
  last_uart_rx = now;
  step_pulses_at_last_rx = step_pulses_sent;
  ++encoder_samples;
  hw_error = false;
}

void process_attiny_uart() {
  // Una perdida de bytes puede alterar una trama aunque quede numerica.
  if (!fault_latched && attiny.overflow()) {
    ++encoder_uart_overflows;
    latch_fault("Desbordamiento UART0 del encoder; referencia no fiable.");
    print_encoder_status();
  }
  // Primero se comprueba la antiguedad: datos acumulados no rehabilitan
  // una referencia multivuelta que ya se perdio durante una interrupcion.
  if (encListo && !fault_latched &&
      millis() - last_uart_rx > MAX_ENCODER_GAP_MS) {
    latch_fault("No llegan lecturas recientes del encoder por GP1.");
    print_encoder_status();
  }
  while (attiny.available()) {
    int received = attiny.read();
    if (received < 0) break;  // No convertir el indicador -1 en un byte de trama.
    char c = (char)received;
    if (c == '\n') {
      // Al arrancar, la primera linea del ATtiny puede venir incompleta.
      if (encoder_frame_aligned) accept_encoder_line();
      encoder_frame_aligned = true;
      idx = 0;
      line_overflow = false;
    } else if (c != '\r') {
      if (idx < sizeof(buf) - 1 && !line_overflow) buf[idx++] = c;
      else line_overflow = true;  // Descartar toda la linea hasta '\n'.
    }
  }
  hw_error = fault_latched || !encListo;
}

void send_step(bool dir_high) {
  static int last_direction = -1;
  const int requested_direction = dir_high ? 1 : 0;
  if (requested_direction != last_direction) {
    digitalWrite(PIN_DIR, LOW);
    pinMode(PIN_DIR, dir_high ? OUTPUT : INPUT);  // GND o alta impedancia.
    last_direction = requested_direction;
    delayMicroseconds(10000);
  }
  digitalWrite(PIN_STEP, LOW);
  delayMicroseconds(100);
  digitalWrite(PIN_STEP, HIGH);
  ++step_pulses_sent;
  last_step_micros = micros();
}

bool step_towards_target(unsigned long interval_us) {
  if (current_step_pos == target_step_pos) return false;
  if (micros() - last_step_micros < interval_us) return false;
  bool forward = target_step_pos > current_step_pos;
  send_step(forward);
  current_step_pos += forward ? 1 : -1;
  return true;
}

bool step_normal_target() {
  long remaining_steps = target_step_pos - current_step_pos;
  if (remaining_steps == 0) return false;
  int direction = remaining_steps > 0 ? 1 : -1;
  if (direction != move_direction) {
    move_speed_pps = MOVE_START_PPS;
    move_direction = direction;
  }
  float next_speed = CORRECTION_PPS;
  if (position_corrections == 0) {
    // v^2 = v0^2 + 2*a*distancia. La rampa avanza con cada pulso emitido.
    next_speed = sqrtf(move_speed_pps * move_speed_pps + 2.0f * MOVE_ACCEL_PPS2);
    float braking_speed = sqrtf(MOVE_START_PPS * MOVE_START_PPS +
                               2.0f * MOVE_ACCEL_PPS2 * labs(remaining_steps));
    next_speed = fminf(next_speed, fminf(MOVE_MAX_PPS, braking_speed));
  }
  unsigned long interval_us = (unsigned long)ceilf(1000000.0f / next_speed);
  if (!step_towards_target(interval_us)) return false;
  move_speed_pps = next_speed;
  return true;
}

bool wall_detected() {
  if (millis() - last_stall_check < STALL_CHECK_MS ||
      encoder_samples - stall_sample_start < 2) {
    return false;
  }
  const bool stopped = labs(encAbs - last_enc_at_check) <= STALL_TOLERANCE_COUNTS;
  last_stall_check = millis();
  last_enc_at_check = encAbs;
  stall_sample_start = encoder_samples;
  if (!stopped) return false;
  if (labs(encAbs - search_start_enc) < MIN_SEARCH_PROGRESS_COUNTS) {
    latch_fault("Giro insuficiente antes del posible tope. Revisa el montaje y la posicion inicial.");
    return false;
  }
  return true;
}

void run_homing() {
  if (homing_stage == SEEK_FIRST_WALL || homing_stage == SEEK_SECOND_WALL) {
    if (millis() - stage_start > HOMING_SEARCH_TIMEOUT_MS) {
      latch_fault("Tiempo agotado buscando un tope.");
      return;
    }
    if (wall_detected()) {
      if (homing_stage == SEEK_FIRST_WALL) {
        first_search_travel = encAbs - search_start_enc;
        lim1_enc = encAbs;
        enter_stage(PAUSE_FIRST_WALL);
      } else {
        long span = encAbs - lim1_enc;
        long half_span = labs(span) / 2;
        if ((span > 0) == (first_search_travel > 0)) {
          latch_fault("El encoder no confirma la inversion entre busquedas de topes.");
          return;
        }
        if (half_span <= END_MARGIN_COUNTS + 2 * HOME_TOLERANCE_COUNTS) {
          latch_fault("Recorrido entre topes demasiado pequeno.");
          return;
        }
        sync_sign = span >= 0 ? 1 : -1;
        long center = (lim1_enc + encAbs) / 2;
        Serial.print("Recorrido entre topes (cuentas): ");
        Serial.println(labs(span));
        encAbs -= center;  // UNICO cambio de referencia: centro entre topes.
        safe_limit_enc = half_span - END_MARGIN_COUNTS;
        if (labs(STRAIGHT_POSITION_COUNTS) + HOME_TOLERANCE_COUNTS >= safe_limit_enc) {
          latch_fault("La compensacion de centro excede el recorrido aprendido.");
          return;
        }
        current_step_pos = counts_to_steps(encAbs);
        target_step_pos = counts_to_steps(STRAIGHT_POSITION_COUNTS);
        home_corrections = 0;
        Serial.print("Limite aprendido (+/- cuentas): ");
        Serial.println(safe_limit_enc);
        Serial.print("Limite permitido (+/- rad volante): ");
        Serial.println((float)safe_limit_enc / COUNTS_PER_VOLANTE_REV * (2.0f * PI), 6);
        Serial.print("Centro compensado de llantas (rad volante): ");
        Serial.println(STRAIGHT_POSITION_RAD, 6);
        enter_stage(PAUSE_SECOND_WALL);
      }
      return;
    }
    if (!fault_latched && micros() - last_step_micros >= HOME_STEP_INTERVAL_US)
      send_step(homing_stage == SEEK_SECOND_WALL);
    return;
  }

  if (homing_stage == PAUSE_FIRST_WALL) {
    if (millis() - stage_start >= WALL_PAUSE_MS) enter_stage(SEEK_SECOND_WALL);
    return;
  }
  if (homing_stage == PAUSE_SECOND_WALL) {
    if (millis() - stage_start >= WALL_PAUSE_MS) enter_stage(RETURN_TO_CENTER);
    return;
  }

  if (homing_stage == RETURN_TO_CENTER) {
    if (millis() - stage_start > HOME_CENTER_TIMEOUT_MS) {
      latch_fault("Tiempo agotado al verificar el centro.");
      return;
    }
    if (current_step_pos != target_step_pos) {
      step_towards_target(HOME_STEP_INTERVAL_US);
      settling = false;
      return;
    }
    // Se termino de emitir pasos: esperar lecturas posteriores al movimiento.
    if (!settling) {
      settling = true;
      settle_start = millis();
      settle_sample_start = encoder_samples;
      settle_last_enc = encAbs;
      return;
    }
    if (millis() - settle_start < HOME_SETTLE_MS ||
        encoder_samples - settle_sample_start < 2) return;

    bool stable = labs(encAbs - settle_last_enc) <= HOME_TOLERANCE_COUNTS;
    long home_error = encAbs - STRAIGHT_POSITION_COUNTS;
    if (labs(home_error) <= HOME_TOLERANCE_COUNTS && stable) {
      is_homed = true;
      enter_stage(READY);
      Serial.print("HOME confirmado por encoder. Residuo (cuentas): ");
      Serial.println(home_error);
      // NO forzar encAbs=0: ROS conserva la posicion realmente medida.
    } else if (labs(home_error) <= HOME_TOLERANCE_COUNTS) {
      settling = false;  // Dentro de tolerancia, pero esperar estabilidad.
    } else if (home_corrections < MAX_HOME_CORRECTIONS) {
      ++home_corrections;
      current_step_pos = counts_to_steps(encAbs);
      target_step_pos = counts_to_steps(STRAIGHT_POSITION_COUNTS);
      settling = false;
      Serial.print("Correccion de centro numero: ");
      Serial.println((int)home_corrections);
    } else {
      latch_fault("El encoder no confirma el centro tras los ajustes.");
    }
  }
}

void run_position() {
  if (!position_active) return;
  if (millis() - position_start > POSITION_TIMEOUT_MS) {
    latch_fault("Tiempo agotado al verificar la posicion ordenada.");
    return;
  }

  if (current_step_pos != target_step_pos) {
    int step_direction = target_step_pos > current_step_pos ? 1 : -1;
    int encoder_direction = step_direction * sync_sign;
    if ((encAbs >= safe_limit_enc && encoder_direction > 0) ||
        (encAbs <= -safe_limit_enc && encoder_direction < 0)) {
      target_step_pos = current_step_pos;  // Se podra regresar hacia dentro.
    } else {
      step_normal_target();
      position_settling = false;
      return;
    }
  }

  // Esperar datos posteriores al ultimo pulso antes de decidir otro ajuste.
  // Esto evita corregir contra una lectura de hace ~100 ms.
  if (!position_settling) {
    position_settling = true;
    position_settle_start = millis();
    position_settle_samples = encoder_samples;
    position_settle_enc = encAbs;
    return;
  }
  if (millis() - position_settle_start < POSITION_SETTLE_MS ||
      encoder_samples - position_settle_samples < 2) return;

  long error_counts = desired_encoder_counts - encAbs;
  bool stable = labs(encAbs - position_settle_enc) <= POSITION_TOLERANCE_COUNTS;
  if (!stable) {
    position_settling = false;
    return;  // Esperar estabilidad, conservando el tiempo limite total.
  }
  // Solo se sincroniza el contador de pulsos estando PARADO y con datos nuevos.
  // El encoder y su referencia NO se ponen artificialmente en el objetivo.
  current_step_pos = counts_to_steps(encAbs);
  target_step_pos = current_step_pos;
  if (labs(error_counts) <= POSITION_TOLERANCE_COUNTS) {
    position_active = false;
    position_settling = false;
    Serial.print("POSICION confirmada. Error (cuentas): ");
    Serial.println(error_counts);
    return;
  }
  if (position_corrections >= MAX_POSITION_CORRECTIONS) {
    latch_fault("El encoder no confirma el objetivo tras los ajustes.");
    return;
  }
  long adjustment = counts_to_steps(error_counts);
  if (adjustment > MAX_CORRECTION_STEPS) adjustment = MAX_CORRECTION_STEPS;
  if (adjustment < -MAX_CORRECTION_STEPS) adjustment = -MAX_CORRECTION_STEPS;
  // Un error fuera de tolerancia debe traducirse en al menos un pulso.
  if (adjustment == 0) {
    latch_fault("No se puede reducir el error con la resolucion configurada.");
    return;
  }
  int encoder_direction = (adjustment > 0 ? 1 : -1) * sync_sign;
  if ((encAbs >= safe_limit_enc && encoder_direction > 0) ||
      (encAbs <= -safe_limit_enc && encoder_direction < 0)) {
    latch_fault("El ajuste requerido excede el limite virtual.");
    return;
  }
  target_step_pos = current_step_pos + adjustment;
  ++position_corrections;
  position_settling = false;
  Serial.print("Ajuste final numero: ");
  Serial.print((int)position_corrections);
  Serial.print("; error (cuentas): ");
  Serial.println(error_counts);
}

void setup() {
  Serial.begin(115200);
  digitalWrite(PIN_STEP, HIGH);
  pinMode(PIN_STEP, OUTPUT);
  digitalWrite(PIN_DIR, LOW);
  pinMode(PIN_DIR, INPUT);
  while (!Serial && millis() < 3000) {}
  SPI.setRX(ETH_MISO_PIN);
  SPI.setTX(ETH_MOSI_PIN);
  SPI.setSCK(ETH_SCK_PIN);
  SPI.begin();
  Ethernet.init(ETH_CS_PIN);
  Ethernet.begin(mac, pico_ip);
  delay(1000);
  rmw_uros_set_custom_transport(false, NULL, pico_eth_transport_open,
      pico_eth_transport_close, pico_eth_transport_write, pico_eth_transport_read);
  while (rmw_uros_ping_agent(200, 1) != RMW_RET_OK) delay(500);

  allocator = rcl_get_default_allocator();
  if (!ros_ok(rclc_support_init(&support, 0, NULL, &allocator))) return;
  if (!ros_ok(rclc_node_init_default(&node, "pico_steering_node", "", &support))) return;
  if (!ros_ok(rclc_subscription_init_default(&subscriber, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(tractor_interfaces, msg, ActuatorCommand),
      "/tractor/steering/cmd"))) return;
  if (!ros_ok(rclc_publisher_init_default(&publisher, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(tractor_interfaces, msg, ActuatorState),
      "/tractor/steering/state"))) return;
  if (!ros_ok(rclc_executor_init(&executor, &support.context, 1, &allocator))) return;
  if (!ros_ok(rclc_executor_add_subscription(&executor, &subscriber,
      &msg_cmd, &command_callback, ON_NEW_DATA))) return;
  if (!attiny.setRX(PIN_ENCODER) || !attiny.setTX(-1) ||
      !attiny.setFIFOSize(128)) {
    ros_initialized = true;  // Objetos ROS listos: publicar el fallo de UART.
    latch_fault("No se pudo configurar UART0 RX GP1. Revisa el core Arduino-Pico.");
    return;
  }
  attiny.begin(9600);
  ros_initialized = true;
  Serial.println("VERSION VOLANTE 3.0 UART0-GP1 | RX 9600 | FIFO 128 | TX deshabilitado");
  Serial.println("Esperando homing. H inicia con el mecanismo montado; P detiene los pulsos.");
  Serial.println("D muestra el estado del encoder por GP1.");
}

void loop() {
  process_attiny_uart();
  // Si setup fallo, los objetos ROS podrian no estar inicializados.
  // Durante fallos de encoder se sigue publicando hardware_error=true.
  if (!ros_initialized) return;
  process_usb_commands();
  rcl_ret_t spin_result = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(0));
  if (spin_result != RCL_RET_OK && spin_result != RCL_RET_TIMEOUT)
    latch_fault("Error al atender comandos ROS.");
  process_attiny_uart();

  bool is_virtual_limit_hit = false;
  if (!hw_error && !fault_latched) {
    if (!is_homed && homing_stage != WAIT_FOR_HOME) {
      run_homing();
    } else if (is_homed) {
      is_virtual_limit_hit = labs(encAbs) >= safe_limit_enc;
      run_position();
    }
  }

  if (millis() - last_pub >= 100) {
    last_pub = millis();
    msg_state.current_pos = (float)encAbs / COUNTS_PER_VOLANTE_REV * (2.0f * PI);
    msg_state.limit_switch_hit = is_virtual_limit_hit;
    msg_state.hardware_error = hw_error;
    rcl_ret_t result = rcl_publish(&publisher, &msg_state, NULL);
    if (result != RCL_RET_OK) latch_fault("No se pudo publicar el estado ROS.");
  }
}