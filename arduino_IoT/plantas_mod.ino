// Incluye las librerías necesarias para el módem y la comunicación MQTT
// Requiere instalar Librerias: StreamDebugger y TimerOne desde libray Manager
#include <TimerOne.h>
#include <RIC3D.h>
#include <RIC3DMODEM.h>
// Definiciones de pines y variables globales
#define SerialMon Serial  // Monitor serial para depuración
#define SerialAT Serial3  // Comunicación con el módem 4G
#define meat_t_filter_order 1
#define meat_h_filter_order 1
#define veggie_t_filter_order 1
#define veggie_h_filter_order 1
#define alpha_meat_t 0.1
#define alpha_meat_h 0.1
#define alpha_veggie_t 0.1
#define alpha_veggie_h 0.1
#define VAR_TEMP AI0
#define VAR_LUX AI1
#define VAR_PH AI2
#define VAR_DO AI3
#define Vin_FACTOR 10400 / 2200
#define V_REF 2.56
#define ADC_RES 1023.0
#define A_FACTOR 40
//T(i) = -30 + 30 * \frac{i - 4}{16}
#define FROM_A_TO_TEMP(i) -30 + 30 * (i - 4) / 16
//%HR(v) = 100 * \frac{v}{10}
#define FROM_V_TO_HUM(v) 10 * v
#define MAX_MEAT_T 30
#define MIN_MEAT_T 15
#define MAX_MEAT_H 32400
#define MIN_MEAT_H 0
#define MAX_VEGGIE_T 7.5
#define MIN_VEGGIE_T 5.5
#define MAX_VEGGIE_H 100.0
#define MIN_VEGGIE_H 40.0

// Aproximación de solubilidad de oxígeno en agua dulce (mg/L) en función de T (°C)
// Fuente: ajuste polinómico típico para 0-30 °C
float do_saturation_mgL(float tempC) {
  float T = tempC;
  return 14.161f - 0.3943f * T + 0.007714f * T * T - 0.0000646f * T * T * T;
}

// Calcula % de saturación de O2 a partir de oxígeno disuelto (mg/L) y temperatura (°C)
float compute_do_saturation_percent(float do_mgL, float tempC) {
  float sat = do_saturation_mgL(tempC);
  if (sat <= 0.001f) return 0.0f;
  float perc = (do_mgL / sat) * 100.0f;
  if (perc < 0.0f) perc = 0.0f;
  if (perc > 150.0f) perc = 150.0f; // límite superior por seguridad
  return perc;
}



RIC3DMODEM gModem;

// Configuración del módem (ajustar según el hardware y proveedor)
const char apn[] = "grupotesacom.claro.com.ar";
const char apnUser[] = "";
const char apnPassword[] = "";

const char mqttHost[] = "10.25.1.152";           // host de tdata
const int mqttPort = 4098;                       // puerto
const char mqttUser[] = "ps4z7il5zqfes6ij1f1x";  // aca se debe poner el token del device de tdata
const char* mqttPassword = NULL;

// Module baud rate
uint32_t rate = 115200;

// Select SIM Card (0 = right, 1 = left)
bool sim_selected = 1;

struct analog_stats {
  float current_value;
  float filtered_value;
  float min_filtered_value;
  float max_filtered_value;
  float sum_filtered_values;
  float cant_filtered_values;
  float* buffer;
};

analog_stats* meat_t_stats;
analog_stats* meat_h_stats;
analog_stats* veggie_t_stats;
analog_stats* veggie_h_stats;
int meat_door = 0;  // Valor digital cuando la puerta está cerrada
bool error_sensor1 = false;
bool meat_t_ceiling_alarm = false;
bool meat_t_floor_alarm = false;
bool meat_h_ceiling_alarm = false;
bool meat_h_floor_alarm = false;
bool veggie_t_ceiling_alarm = false;
bool veggie_t_floor_alarm = false;
bool veggie_h_ceiling_alarm = false;
bool veggie_h_floor_alarm = false;
bool door_open_alarm = false;

int flow_counter = 0;
int flow_state = 0;
// Añadir más flags según sea necesario

// Temporizadores
unsigned long tiempo_medicion = 0;
const unsigned long intervalo_medicion = 1000;  // Intervalo para mediciones (1 segundo)

unsigned long tiempo_reporte = 0;
const unsigned long intervalo_reporte = 60000;  // Intervalo para reportes (15 minutos)

//-------------------------------------
volatile uint8_t lastDI0 = LOW;
volatile uint32_t pulseCounter = 0;
volatile long lastLedBlink = 0;

//-------------------------------------
void timer1ISR(void) {
  //conteo de pulsos
  uint8_t di0 = digitalRead(DI3);
  if (di0 != lastDI0) {
    lastDI0 = di0;
    pulseCounter++;
    digitalWrite(LED3, !digitalRead(LED3));
  }
  uint8_t flow_value = digitalRead(DI0);
  if (flow_state > flow_value) {
    flow_counter++;
    digitalWrite(LED2, !digitalRead(LED2));
  }
  flow_state = flow_value;
  //led blink
  if (millis() - lastLedBlink > 1000) {
    lastLedBlink = millis();
    digitalWrite(LED1, !digitalRead(LED1));
    SerialMon.println(F("Blink LED1"));
  }
}

//-------------------------------------
void modemSetup() {
  SerialMon.println(F("modemSetup()"));
  pinMode(SIM_SELECT, OUTPUT);
  SerialAT.begin(rate);
  //gModem.begin(&SerialAT, &SerialMon);
  gModem.begin(&SerialAT, &SerialMon, true, true);  //depuración + at dump
  digitalWrite(SIM_SELECT, sim_selected);

  gModem.turnOff();
  gModem.turnOn();
}

int modemInit() {
  int result;
  SerialMon.println(F("modemInit()"));
  gModem.test();
  if (result = gModem.test()) return result;
  SerialMon.println(F("ok"));
  gModem.deactivatePDPContext();
  if (result = gModem.createPDPContext(apn, apnUser, apnPassword)) return result;
  SerialMon.println(F("ok"));
  if (result = gModem.activatePDPContext()) return result;
  SerialMon.println(F("ok"));
  if (result = gModem.connectMQTTClient(mqttHost, mqttPort, mqttUser, mqttPassword)) return result;
  SerialMon.println(F("ok"));
  return result;
}

float filter1(float value, float* buffer, float alpha) {
  return alpha * value + (1 - alpha) * *buffer;
}

float filter5(float value, float* buffer) {
  // Desplazar los valores en el buffer
  for (int i = 4; i > 0; i--) {
    buffer[i] = buffer[i - 1];
  }
  buffer[0] = value;
  // Calcular la media
  float sum = 0.0;
  for (int i = 0; i < 5; i++) {
    sum += buffer[i];
  }
  return sum / 5.0;
}

float measure_to_value_v(float measure) {
  return (measure * V_REF) / ADC_RES * Vin_FACTOR;
}
//SHUNT
float measure_to_value_a(float measure) {
  return measure / A_FACTOR;
}

// Funciones para lectura de sensores

void leerSensores() {
  SerialMon.println(F("Lectura de Sensores"));

  // TEMP (AI0)
  float tempC = FROM_A_TO_TEMP(
      measure_to_value_a(analogRead(VAR_TEMP)));
  meat_t_stats->current_value = tempC;

  // LUX: lectura directa desde VAR_LUX
  float lux_raw = measure_to_value_v(analogRead(VAR_LUX));

// Interpretamos lux_raw como PPFD y lo convertimos a lux (aprox. factor 54 para luz tipo solar)
float lux_ppfd = lux_raw;
float lux = lux_ppfd * 54.0f;

  meat_h_stats->current_value = lux;

  // pH (AI2)
  float ph = measure_to_value_v(analogRead(VAR_PH));
  veggie_t_stats->current_value = ph;

  // Oxígeno disuelto (AI3) en mg/L (suponiendo calibración en measure_to_value_v)
  float do_mgL = measure_to_value_v(analogRead(VAR_DO));

  // Saturación de oxígeno (%), depende de DO y temperatura
  float do_sat_pct = compute_do_saturation_percent(do_mgL, tempC);
  veggie_h_stats->current_value = do_sat_pct;

  // Entrada digital adicional (por ejemplo, estado de puerta)
  meat_door = digitalRead(DI0);
}


void pushBuffer(analog_stats* stats) {
  for (size_t i = 0; i < meat_t_filter_order - 1; i++) {
    stats->buffer[i + 1] = stats->buffer[i];
  }
  stats->buffer[0] = stats->filtered_value;
}
void updateLimits(analog_stats* stats) {
  if (stats->filtered_value > stats->max_filtered_value) {
    stats->max_filtered_value = stats->filtered_value;
  }
  if (stats->filtered_value < stats->min_filtered_value) {
    stats->min_filtered_value = stats->filtered_value;
  }
}
void updateAnalogStats(analog_stats* stats) {
  pushBuffer(stats);
  stats->filtered_value = filter1(stats->current_value, stats->buffer, alpha_meat_t);
  updateLimits(stats);
  stats->sum_filtered_values += stats->filtered_value;
  stats->cant_filtered_values += 1;
}
// Funciones para actualizar estadísticas
void actualizarEstadisticas() {
  SerialMon.println(F("Actualizar Estadistica"));

  updateAnalogStats(meat_t_stats);
  SerialMon.println(F("Meat Temp:"));
  SerialMon.println(meat_t_stats->filtered_value);

  updateAnalogStats(meat_h_stats);
  SerialMon.println(F("Meat H%:"));
  SerialMon.println(meat_h_stats->filtered_value);

  updateAnalogStats(veggie_t_stats);
  SerialMon.println(F("Veggie Temp:"));
  SerialMon.println(veggie_t_stats->filtered_value);

  updateAnalogStats(veggie_h_stats);
  SerialMon.println(F("Veggie H%:"));
  SerialMon.println(veggie_h_stats->filtered_value);

  SerialMon.println(F("Flow counter :"));
  SerialMon.println(flow_counter);
}


void updateAlarmFlags(float reading, float max_threshold, float min_threshold, bool& ceiling_alarm, bool& floor_alarm) {
  if (reading > max_threshold) {
    SerialMon.println(F("Max Alarm Triggered!"));
    ceiling_alarm = true;
  } else {
    ceiling_alarm = false;
  }
  if (reading < min_threshold) {
    SerialMon.println(F("Min Alarm Triggered!"));
    floor_alarm = true;
  } else {
    floor_alarm = false;
  }
}
// Funciones para detección de alarmas y errores
void verificarAlarmas() {
  SerialMon.println(F("Verificar Alarmas"));
  // Verificar si los valores de los sensores superan umbrales definidos
  // Actualizar los flags de alarma correspondientemente
  updateAlarmFlags(meat_t_stats->filtered_value, MAX_MEAT_T, MIN_MEAT_T, meat_t_ceiling_alarm, meat_t_floor_alarm);
  updateAlarmFlags(meat_h_stats->filtered_value, MAX_MEAT_H, MIN_MEAT_H, meat_h_ceiling_alarm, meat_h_floor_alarm);
  updateAlarmFlags(veggie_t_stats->filtered_value, MAX_VEGGIE_T, MIN_VEGGIE_T, veggie_t_ceiling_alarm, veggie_t_floor_alarm);
  updateAlarmFlags(veggie_h_stats->filtered_value, MAX_VEGGIE_H, MIN_VEGGIE_H, veggie_h_ceiling_alarm, veggie_h_floor_alarm);
}

void enviarAlarmas() {
  // 0 es temp carne
  // 1 es hum carne
  // 2 es temp verdura
  // 3 es hum verdura
  // 4 es puerta abierta
  if (meat_t_ceiling_alarm) {
    SerialMon.println(F("Meat Temp Ceiling Alarm"));

    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 0},
      { "alarm_value", meat_t_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  } else if (meat_t_floor_alarm) {
    SerialMon.println(F("Meat Temp Floor Alarm"));

    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 0},
      { "alarm_value", meat_t_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }
  if (veggie_t_ceiling_alarm) {
    SerialMon.println(F("Veggie Temp Ceiling Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 2},
      { "alarm_value", veggie_t_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }
  else if (veggie_t_floor_alarm) {
    SerialMon.println(F("Veggie Temp Floor Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 2},
      { "alarm_value", veggie_t_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }
  if (meat_h_ceiling_alarm) {
    SerialMon.println(F("Meat Humidity Ceiling Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 1},
      { "alarm_value", meat_h_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }
  else if (meat_h_floor_alarm) {
    SerialMon.println(F("Meat Humidity Floor Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 1},
      { "alarm_value", meat_h_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }
  if (veggie_h_ceiling_alarm) {
    SerialMon.println(F("Veggie Humidity Ceiling Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 3},
      { "alarm_value", veggie_h_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }
  else if (veggie_h_floor_alarm) {
    SerialMon.println(F("Veggie Humidity Floor Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 3},
      { "alarm_value", veggie_h_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }
  if (meat_door == 1) {
    SerialMon.println(F("Door Open Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 4},
      { "alarm_value", meat_door }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }

  // Enviar alarmas al broker MQTT si se han detectado
  // Utilizar gmodem.PublishData() o la función correspondiente
}

// Funciones para reportes
void enviarReporte() {
  SerialMon.println(F("Enviar Reportes"));
  // Calcular promedios
  // Enviar máximos, mínimos y promedios al broker MQTT
  RIC3DMODEM::KVNum telemetry[] = {
    { "meat_t_avg", meat_t_stats->sum_filtered_values / meat_t_stats->cant_filtered_values },
    { "meat_t_min", meat_t_stats->min_filtered_value },
    { "meat_t_max", meat_t_stats->max_filtered_value },
    { "meat_h_avg", meat_h_stats->sum_filtered_values / meat_h_stats->cant_filtered_values },
    { "meat_h_min", meat_h_stats->min_filtered_value },
    { "meat_h_max", meat_h_stats->max_filtered_value },
    { "veggie_t_avg", veggie_t_stats->sum_filtered_values / veggie_t_stats->cant_filtered_values },
    { "veggie_t_min", veggie_t_stats->min_filtered_value },
    { "veggie_t_max", veggie_t_stats->max_filtered_value },
    { "veggie_h_avg", veggie_h_stats->sum_filtered_values / veggie_h_stats->cant_filtered_values },
    { "veggie_h_min", veggie_h_stats->min_filtered_value },
    { "veggie_h_max", veggie_h_stats->max_filtered_value },
    { "door_state", meat_door },
    { "flow_count", flow_counter }
  };
  int rc = gModem.publishDataMultiple(telemetry, 14, millis() / 1000);
}

void resetStatStruct(analog_stats* stats) {
  stats->min_filtered_value = INFINITY;
  stats->max_filtered_value = -INFINITY;
  stats->sum_filtered_values = 0;
  stats->cant_filtered_values = 0;
}
void resetearEstadisticas() {
  SerialMon.println(F("Resetear Estadisticas"));
  // Resetear máximos, mínimos, suma y contador de medi
  resetStatStruct(meat_t_stats);
  resetStatStruct(meat_h_stats);
  resetStatStruct(veggie_t_stats);
  resetStatStruct(veggie_h_stats);
  flow_counter = 0;
}

// Función de se
void setup() {

  delay(100);
  pinMode(DI0, INPUT_PULLUP);
  pinMode(DI1, INPUT_PULLUP);
  pinMode(DI2, INPUT_PULLUP);
  pinMode(DI3, INPUT_PULLUP);
  pinMode(AI0, INPUT);
  pinMode(AI1, INPUT);
  pinMode(AI2, INPUT);
  pinMode(AI3, INPUT);
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  pinMode(LED3, OUTPUT);

    SerialMon.println(F("Inicializar comunicación serial para depuración"));
    // Inicializar comunicación serial para depuración
  SerialMon.begin(115200);

    // Configurar pines de entrada para sensores
    // pinMode(PIN_SENSOR1, INPUT);
    // Añadir configuración de pines según sea necesario

    //módem
    modemSetup();
    int result;
    while (result = modemInit()) {
      SerialMon.print(F("falló! -> "));
        SerialMon.println(result);
      delay(10000);
    }
    SerialMon.println(F("Inicializacion de Modem"));
    // Inicializar variables y temporizadores
    tiempo_medicion = millis();
    tiempo_reporte = millis();

    analogReference(INTERNAL2V56);
    noInterrupts();
    Timer1.initialize(5000);            //5ms -> 100hz
    Timer1.attachInterrupt(timer1ISR);  // blinkLED to run every 0.15 seconds
    interrupts();
    // Inicializar variables estadísticas y de alarmas
    // resetearEstadisticas();
    //
    // Inicializar estructuras de estadísticas
    meat_t_stats = new analog_stats{ 0, 0, INFINITY,-INFINITY, 0, 0, new float[meat_t_filter_order]{ 0 } };
    meat_h_stats = new analog_stats{ 0, 0, INFINITY,-INFINITY, 0, 0, new float[meat_h_filter_order]{ 0 } };
    veggie_t_stats = new analog_stats{ 0, 0, INFINITY,-INFINITY, 0, 0, new float[veggie_t_filter_order]{ 0 } };
    veggie_h_stats = new analog_stats{ 0, 0, INFINITY,-INFINITY, 0, 0, new float[veggie_h_filter_order]{ 0 } };
}

// Función principal
void loop() {
  // Mantener la conexión
  // Reconectar si es necesario

  // Tomar lecturas periódi
  if (millis() - tiempo_medicion >= intervalo_medicion) {
    tiempo_medicion = millis();

    // Leer sensores
    leerSensores();

    // Aplicar filtros
    // Por ejemplo:
    // sensor1_valor_filtrado = aplicarFiltroOrden1(sensor1_valor, sensor1_valor_anterior);
    // o
    // sensor1_valor_filtrado = aplicarMediaMovil(buffer_sensor1, sensor1_valor);

    // Actualizar estadísti
    // Las estadisticas pueden verse impactadas por el valor filtrado... He adjuntado un pequeño documento al respe
    actualizarEstadisticas();

    // Verificar alarmas
    verificarAlarmas();

    // Enviar alarmas si corresponde
    enviarAlarmas();
  }

  // Enviar reportes periódi
  if (millis() - tiempo_reporte >= intervalo_reporte) {
    tiempo_reporte = millis();

    // Enviar reporte al broker MQTT
    enviarReporte();

    // Resetear estadísticas para el próximo
    resetearEstadisticas();
  }

  // Otras tareas si es necesario
  // Manejo de eventos, comunicación,
}

