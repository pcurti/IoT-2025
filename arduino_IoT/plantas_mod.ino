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

// Aproximación de solubilidad de oxígeno disuelto en agua dulce (mg/L) según T (°C)
float do_saturation_mgL(float tempC) {
  float T = tempC;
  // Polinomio típico en 0-30 °C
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

// Configuración del módem y MQTT
const char* apn = "igprs.claro.com.ar";
const char* user = "clarogprs";
const char* pass = "clarogprs999";

char sim_pin[5] = "1111";
char imei[20];

// MQTT broker settings
char broker[] = "mqtt.ric3d.com";
int port = 1883;
char topicData[] = "iot/sensor/data";
char topicStatus[] = "iot/sensor/status";

// Indicadores de conexión
bool modemConnected = false;
bool mqttConnected = false;

// Estructuras para medir la transmisión
int MQTT_uplink_failures = 0;
int MQTT_uplink_sucess = 0;
int max_finish_hang = 0;
int max_start_hang = 0;

// Estructura para estadísticas de sensores
struct analog_stats {
  float max_value;
  float min_value;
  float average_value;
  float max_filtered_value;
  float min_filtered_value;
  float filtered_value;
  float current_value;
  float sum_values;
  float cant_values;
  float sum_filtered_values;
  float cant_filtered_values;
  float* buffer;
};

analog_stats* meat_t_stats;
analog_stats* meat_h_stats;
analog_stats* veggie_t_stats;
analog_stats* veggie_h_stats;
int meat_door = 0;
int water_pump_status = 0;  // Estado digital de la bomba de agua
  // Valor digital cuando la puerta está cerrada
bool error_sensor1 = false;
bool meat_t_ceiling_alarm = false;
bool meat_t_floor_alarm = false;
bool meat_h_ceiling_alarm = false;
bool meat_h_floor_alarm = false;
bool veggie_t_ceiling_alarm = false;
bool veggie_t_floor_alarm = false;
bool veggie_h_ceiling_alarm = false;
bool veggie_h_floor_alarm = false;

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
}

float flow_counter = 0;

// Inicializar las estadísticas
analog_stats* initStatStruct(int filter_order) {
  analog_stats* stats = (analog_stats*)malloc(sizeof(analog_stats));
  if (stats == NULL)
    return NULL;
  stats->max_value = -INFINITY;
  stats->min_value = INFINITY;
  stats->average_value = 0;
  stats->max_filtered_value = -INFINITY;
  stats->min_filtered_value = INFINITY;
  stats->filtered_value = 0;
  stats->current_value = 0;
  stats->sum_values = 0;
  stats->cant_values = 0;
  stats->sum_filtered_values = 0;
  stats->cant_filtered_values = 0;
  stats->buffer = (float*)malloc(filter_order * sizeof(float));
  if (stats->buffer == NULL) {
    free(stats);
    return NULL;
  }
  for (size_t i = 0; i < filter_order; i++) {
    stats->buffer[i] = 0;
  }
  return stats;
}

// Reiniciar las estructuras de estadísticas
void resetStatStruct(analog_stats* stats) {
  stats->max_value = -INFINITY;
  stats->min_value = INFINITY;
  stats->average_value = 0;
  stats->max_filtered_value = -INFINITY;
  stats->min_filtered_value = INFINITY;
  stats->filtered_value = 0;
  stats->sum_values = 0;
  stats->cant_values = 0;
  stats->sum_filtered_values = 0;
  stats->cant_filtered_values = 0;
}

void resetearEstadisticas() {
  resetStatStruct(meat_t_stats);
  resetStatStruct(meat_h_stats);
  resetStatStruct(veggie_t_stats);
  resetStatStruct(veggie_h_stats);
  flow_counter = 0;
}

// Función de setup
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
  pinMode(LED0, OUTPUT);
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  pinMode(LED3, OUTPUT);
  SerialMon.begin(9600);
  SerialAT.begin(115200);

  Timer1.initialize(1000000);
  Timer1.attachInterrupt(timer1ISR);

  // Inicializar estadísticas para cada sensor
  meat_t_stats = initStatStruct(meat_t_filter_order);
  meat_h_stats = initStatStruct(meat_h_filter_order);
  veggie_t_stats = initStatStruct(veggie_t_filter_order);
  veggie_h_stats = initStatStruct(veggie_h_filter_order);

  // Inicializar módem y MQTT
  if (initModem()) {
    modemConnected = true;
    if (connectMQTT()) {
      mqttConnected = true;
    } else {
      SerialMon.println(F("Error: No se pudo conectar a MQTT"));
    }
  } else {
    SerialMon.println(F("Error: No se pudo inicializar el módem"));
  }

  SerialMon.println(F("Setup completo"));
}

// Inicializar módem
bool initModem() {
  SerialMon.println(F("Inicializando módem..."));

  if (!gModem.begin(SerialAT)) {
    SerialMon.println(F("Error al iniciar módem"));
    return false;
  }

  if (!gModem.startup(NULL, false, 1, false)) {
    SerialMon.println(F("Error en startup del módem"));
    return false;
  }

  SerialMon.println(F("Módem inicializado"));
  return true;
}

// Conectar a MQTT
bool connectMQTT() {
  SerialMon.println(F("Conectando al broker MQTT..."));

  if (!gModem.startClient(apn, user, pass, 1)) {
    SerialMon.println(F("Error al iniciar cliente de datos"));
    return false;
  }

  if (!gModem.startMQTT(broker, port, "aquaponics_device", 120, 1)) {
    SerialMon.println(F("Error al conectar al broker MQTT"));
    return false;
  }

  SerialMon.println(F("Conectado al broker MQTT"));
  return true;
}

// Funciones para actualizar estadísticas

void updateMaxMinAverageStruct(analog_stats* stats) {
  // Actualizar máximos y mínimos
  if (stats->current_value > stats->max_value) {
    stats->max_value = stats->current_value;
  }
  if (stats->current_value < stats->min_value) {
    stats->min_value = stats->current_value;
  }

  // Actualizar promedio
  stats->sum_values += stats->current_value;
  stats->cant_values++;
  stats->average_value = stats->sum_values / stats->cant_values;
}

// Función para aplicar filtro recursivo de orden n
float multi_order_filter(float x, float alpha, float* buffer, size_t order) {
  buffer[0] = alpha * x + (1 - alpha) * buffer[0];
  for (size_t i = 1; i < order; ++i) {
    buffer[i] = alpha * buffer[i - 1] + (1 - alpha) * buffer[i];
  }
  return buffer[order - 1];
}

void pushBuffer(analog_stats* stats) {
  for (size_t i = 0; i < meat_t_filter_order - 1; i++) {
    stats->buffer[i + 1] = stats->buffer[i];
  }
}

void updateMaxMinAverageStructWithFilter(analog_stats* stats, float alpha, int filter_order,
                                         float measure) {
  // Aplicar filtro recursivo de orden 1
  stats->filtered_value =
      multi_order_filter(measure, alpha, stats->buffer, filter_order);
  stats->sum_filtered_values += stats->filtered_value;
  stats->cant_filtered_values++;
  if (stats->filtered_value > stats->max_filtered_value) {
    stats->max_filtered_value = stats->filtered_value;
  }
  if (stats->filtered_value < stats->min_filtered_value) {
    stats->min_filtered_value = stats->filtered_value;
  }
}

// Funciones de utilidad para verificar rangos y actualizar alarmas

void updateAnalogStats(analog_stats* stats, float alpha, int filter_order,
                       bool* ceiling_alarm, bool* floor_alarm, int max, int min) {
  if (stats->current_value > max || stats->current_value < min) {
    // Si el valor está fuera de rango se enciende la alarma
    if (stats->current_value > max)
      *ceiling_alarm = true;
    else if (stats->current_value < min)
      *floor_alarm = true;
  } else {
    *ceiling_alarm = false;
    *floor_alarm = false;
    // Solo actualizamos estadísticas cuando el sensor está en rango
    updateMaxMinAverageStruct(stats);
    pushBuffer(stats);
    updateMaxMinAverageStructWithFilter(stats, alpha, filter_order,
                                        stats->average_value);
  }
}

// LAST_PROJECT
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

  // Luz (AI1)
  float lux_raw = measure_to_value_v(analogRead(VAR_LUX));
  // En plantas interpretamos lux_raw como PPFD y lo convertimos a lux aprox. (factor 54)
  float lux_ppfd = lux_raw;
  float lux = lux_ppfd * 54.0f;
  meat_h_stats->current_value = lux;

  // pH (AI2)
  float ph = measure_to_value_v(analogRead(VAR_PH));
  veggie_t_stats->current_value = ph;

  // Oxígeno disuelto (AI3) en mg/L (según calibración de measure_to_value_v)
  float do_mgL = measure_to_value_v(analogRead(VAR_DO));

  // Saturación de oxígeno (%) en función de DO y temperatura
  float do_sat_pct = compute_do_saturation_percent(do_mgL, tempC);
  veggie_h_stats->current_value = do_sat_pct;

  // Entrada digital de puerta
  meat_door = digitalRead(DI0);

  // Entrada digital de estado de bomba de agua
  water_pump_status = digitalRead(DI1);
}

void pushBuffer(analog_stats* stats) {
  for (size_t i = 0; i < meat_t_filter_order - 1; i++) {
    stats->buffer[i + 1] = stats->buffer[i];
  }
}

// Funciones de actualización de estadísticas
void actualizarEstadisticas() {
  updateAnalogStats(meat_t_stats, alpha_meat_t, meat_t_filter_order,
                    &meat_t_ceiling_alarm, &meat_t_floor_alarm,
                    MAX_MEAT_T, MIN_MEAT_T);
  updateAnalogStats(meat_h_stats, alpha_meat_h, meat_h_filter_order,
                    &meat_h_ceiling_alarm, &meat_h_floor_alarm,
                    MAX_MEAT_H, MIN_MEAT_H);
  updateAnalogStats(veggie_t_stats, alpha_veggie_t, veggie_t_filter_order,
                    &veggie_t_ceiling_alarm, &veggie_t_floor_alarm,
                    MAX_VEGGIE_T, MIN_VEGGIE_T);
  updateAnalogStats(veggie_h_stats, alpha_veggie_h, veggie_h_filter_order,
                    &veggie_h_ceiling_alarm, &veggie_h_floor_alarm,
                    MAX_VEGGIE_H, MIN_VEGGIE_H);
}

// Control de alarmas
void controlarAlarmas() {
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
  } else if (meat_h_ceiling_alarm) {
    SerialMon.println(F("Meat Humidity Ceiling Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 1},
      { "alarm_value", meat_h_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  } else if (meat_h_floor_alarm) {
    SerialMon.println(F("Meat Humidity Floor Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 1},
      { "alarm_value", meat_h_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  } else if (veggie_t_ceiling_alarm) {
    SerialMon.println(F("Veggie Temp Ceiling Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 2},
      { "alarm_value", veggie_t_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  } else if (veggie_t_floor_alarm) {
    SerialMon.println(F("Veggie Temp Floor Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 2},
      { "alarm_value", veggie_t_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  } else if (veggie_h_ceiling_alarm) {
    SerialMon.println(F("Veggie Humidity Ceiling Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 3},
      { "alarm_value", veggie_h_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  } else if (veggie_h_floor_alarm) {
    SerialMon.println(F("Veggie Humidity Floor Alarm"));
    RIC3DMODEM::KVNum telemetry[] = {
      { "alarm_type", 3},
      { "alarm_value", veggie_h_stats->filtered_value }
    };
    gModem.publishDataMultiple(telemetry, 2, millis() / 1000);
  }
}

// Funciones para reportes
void enviarReporte() {
  SerialMon.println(F("Enviar Reportes"));
  // Calcular promedios
  // Enviar máximos, mínimos y promedios al broker MQTT
  RIC3DMODEM::KVNum telemetry[] = {
  { "water_temperature_avg", meat_t_stats->sum_filtered_values / meat_t_stats->cant_filtered_values },
  { "water_temperature_min", meat_t_stats->min_filtered_value },
  { "water_temperature_max", meat_t_stats->max_filtered_value },
  { "lux_avg", meat_h_stats->sum_filtered_values / meat_h_stats->cant_filtered_values },
  { "lux_min", meat_h_stats->min_filtered_value },
  { "lux_max", meat_h_stats->max_filtered_value },
  { "ph_avg", veggie_t_stats->sum_filtered_values / veggie_t_stats->cant_filtered_values },
  { "ph_min", veggie_t_stats->min_filtered_value },
  { "ph_max", veggie_t_stats->max_filtered_value },
  { "oxygen_saturation_avg", veggie_h_stats->sum_filtered_values / veggie_h_stats->cant_filtered_values },
  { "oxygen_saturation_min", veggie_h_stats->min_filtered_value },
  { "oxygen_saturation_max", veggie_h_stats->max_filtered_value },
  { "door_state", meat_door },
  { "water_pump_status", water_pump_status },
  { "flow_count", flow_counter }
};
  int rc = gModem.publishDataMultiple(telemetry, 15, millis() / 1000);
}

void resetStatStruc(analog_stats* stats) {
  stats->max_value = -INFINITY;
  stats->min_value = INFINITY;
  stats->average_value = 0;
  stats->max_filtered_value = -INFINITY;
  stats->min_filtered_value = INFINITY;
  stats->filtered_value = 0;
  stats->sum_values = 0;
  stats->cant_values = 0;
  stats->sum_filtered_values = 0;
  stats->cant_filtered_values = 0;
}

int leer_flow_counter() {
  int tmpPulseCounter = pulseCounter;
  pulseCounter = 0;
  //convertimos en frecuencia
  lastLedBlink = millis();
  return tmpPulseCounter;
}

// Loop principal
void loop() {

  // actualizamos flow
  flow_counter = leer_flow_counter();

  if (!modemConnected || !mqttConnected) {
    SerialMon.println(F("Reconectando módem/MQTT..."));
    if (!modemConnected && initModem()) {
      modemConnected = true;
    }
    if (!mqttConnected && connectMQTT()) {
      mqttConnected = true;
    }
  }

  // Leer sensores periódicamente
  static unsigned long lastReadTime = 0;
  const unsigned long intervalo_lectura = 5000;  // 5 segundos
  if (millis() - lastReadTime >= intervalo_lectura) {
    lastReadTime = millis();
    leerSensores();
    actualizarEstadisticas();
    controlarAlarmas();
  }

  // Enviar reporte periódico
  static unsigned long tiempo_reporte = 0;
  const unsigned long intervalo_reporte = 60000;  // 60 segundos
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
