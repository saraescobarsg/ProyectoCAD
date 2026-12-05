// =====================================================================
//  Wearable construcción — clasificación de actividad con Random Forest
//  ESP32 DevKit v1 + MPU-6500 + MAX30102 + OLED SSD1306 + buzzer
//
//  Clases del modelo (modelo_rf.h, generado por entrenamiento/entrenar.py):
//    descanso    -> Reposo
//    caminata    -> Actividad cotidiana
//    martillando -> Uso de herramienta mecánica
//    taladrando  -> Uso de herramienta eléctrica
//    impacto     -> Impacto / movimiento brusco (evento atípico -> ALERTA)
//  La actividad mostrada se suaviza con las últimas 3 ventanas (~3.8 s);
//  el impacto se alerta de inmediato, sin suavizar.
//  Frecuencia cardiaca: normal / bradicardia / taquicardia (reglas + contexto)
//
//  Modos (se cambian por MQTT publicando en wearable/construccion/cmd/TRAB-01):
//    "inferencia" -> el modelo clasifica y publica telemetría y alertas
//    "captura"    -> manda la señal cruda a 200 Hz para grabar datos de entrenamiento
//    "beep"       -> prueba del buzzer
//
//  Librerías (Gestor de librerías del IDE de Arduino):
//    PubSubClient (Nick O'Leary), Adafruit SSD1306, Adafruit GFX,
//    SparkFun MAX3010x Pulse and Proximity Sensor Library
// =====================================================================
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "MAX30105.h"
#include "heartRate.h"
#include <math.h>

#include "config.h"
#include "secrets.h"
#include "caracteristicas.h"
#include "modelo_rf.h"

#if RF_N_CARACT != N_CARACT
#error "modelo_rf.h no coincide con caracteristicas.h: vuelve a ejecutar entrenar.py"
#endif

// ================= OBJETOS =================
// clkDuring y clkAfter a 400 kHz: la librería por defecto deja el bus en 100 kHz
Adafruit_SSD1306 display(128, 64, &Wire, -1, 400000UL, 400000UL);
MAX30105 ppg;
WiFiClient espClient;
PubSubClient mqtt(espClient);

// ================= REGISTROS MPU-6500 =================
const uint8_t MPU = 0x68;
enum : uint8_t {
  R_SMPLRT_DIV = 0x19, R_CONFIG = 0x1A, R_GYRO_CONFIG = 0x1B, R_ACCEL_CONFIG = 0x1C,
  R_ACCEL_CONFIG2 = 0x1D, R_FIFO_EN = 0x23, R_INT_STATUS = 0x3A, R_ACCEL_XOUT_H = 0x3B,
  R_USER_CTRL = 0x6A, R_PWR_MGMT_1 = 0x6B, R_FIFO_COUNTH = 0x72, R_FIFO_R_W = 0x74,
  R_WHO_AM_I = 0x75
};

// ================= ESTADO COMPARTIDO ENTRE TAREAS =================
#define RING 1024                       // 5.1 s de señal cruda
static int16_t ring[RING][6];
static volatile uint32_t totalMuestras = 0;   // índice global de la siguiente muestra
static volatile uint32_t ultimaPerdida = 0;   // índice donde hubo un hueco (FIFO desbordado)
static volatile uint32_t nPerdidas = 0;
static portMUX_TYPE muxRing = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t mutexI2C;
static TaskHandle_t hProceso = nullptr;
static QueueHandle_t colaMQTT;
static volatile uint8_t modo = MODO_INICIAL;  // 0 inferencia, 1 captura
static float sesgoGyro[3] = {0, 0, 0};

// Frecuencia cardiaca (escrita por la tarea de sensores)
static volatile float bpmActual = 0;
static volatile bool dedoPresente = false;
static volatile uint32_t nPPG = 0, ultimoLatidoN = 0, latidosValidos = 0;
static volatile float rr[16];
static volatile uint8_t rrIdx = 0, rrN = 0;

// Buzzer (patrones no bloqueantes, los ejecuta la tarea de sensores)
static volatile uint8_t buzzerPatron = 0;  // 0 nada, 1 impacto (2 pitidos), 2 cardiaca (3 largos), 3 prueba

struct Mensaje { char topico[64]; char texto[480]; };

// ================= I2C =================
static void escribirMPU(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
static uint8_t leerMPU(uint8_t reg) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom(MPU, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0;
}
static void resetFIFO() {
  escribirMPU(R_USER_CTRL, 0x00);
  escribirMPU(R_USER_CTRL, 0x04);          // FIFO_RST
  escribirMPU(R_USER_CTRL, 0x40);          // FIFO_EN
}

static bool configurarMPU() {
  uint8_t who = leerMPU(R_WHO_AM_I);
  Serial.printf("WHO_AM_I = 0x%02X\n", who);
  if (who != 0x70 && who != 0x71 && who != 0x73) return false;
  escribirMPU(R_PWR_MGMT_1, 0x80); delay(100);   // reset
  escribirMPU(R_PWR_MGMT_1, 0x01); delay(50);    // reloj PLL
  escribirMPU(R_CONFIG, 0x40 | 0x02);  // FIFO no sobrescribe + DLPF giroscopio 92 Hz (1 kHz interno)
  escribirMPU(R_SMPLRT_DIV, 4);        // 1000 / (1 + 4) = 200 Hz
  escribirMPU(R_GYRO_CONFIG, 0x10);    // ±1000 °/s
  escribirMPU(R_ACCEL_CONFIG, 0x10);   // ±8 g
  escribirMPU(R_ACCEL_CONFIG2, 0x02);  // DLPF acelerómetro 99 Hz
  escribirMPU(R_FIFO_EN, 0x78);        // acelerómetro + giroscopio X Y Z (12 bytes por muestra)
  resetFIFO();
  return true;
}

// Lee todas las muestras disponibles en la FIFO de la IMU y las pone en el anillo.
static void drenarFIFO() {
  if (leerMPU(R_INT_STATUS) & 0x10) {      // FIFO desbordada: se descarta y se marca hueco
    resetFIFO();
    nPerdidas++;
    ultimaPerdida = totalMuestras;
    return;
  }
  Wire.beginTransmission(MPU); Wire.write(R_FIFO_COUNTH); Wire.endTransmission(false);
  Wire.requestFrom(MPU, (uint8_t)2);
  if (Wire.available() < 2) return;
  uint16_t cuenta = ((Wire.read() << 8) | Wire.read()) & 0x1FFF;
  uint16_t muestras = cuenta / 12;
  while (muestras > 0) {
    uint8_t lote = muestras > 10 ? 10 : muestras;   // el búfer de Wire es de 128 bytes
    Wire.beginTransmission(MPU); Wire.write(R_FIFO_R_W); Wire.endTransmission(false);
    Wire.requestFrom(MPU, (uint8_t)(lote * 12));
    if (Wire.available() < lote * 12) { resetFIFO(); ultimaPerdida = totalMuestras; return; }
    for (uint8_t s = 0; s < lote; s++) {
      int16_t v[6];
      for (int k = 0; k < 6; k++) v[k] = (int16_t)((Wire.read() << 8) | Wire.read());
      portENTER_CRITICAL(&muxRing);
      memcpy(ring[totalMuestras % RING], v, sizeof(v));
      totalMuestras = totalMuestras + 1;
      portEXIT_CRITICAL(&muxRing);
    }
    muestras -= lote;
  }
}

// ================= FRECUENCIA CARDIACA (PPG) =================
static float tasas[4];
static void procesarPPG(uint32_t ir) {
  nPPG = nPPG + 1;
  if (ir < IR_DEDO_PRESENTE) {
    dedoPresente = false; bpmActual = 0; latidosValidos = 0; rrN = 0;
    return;
  }
  dedoPresente = true;
  if (checkForBeat(ir)) {
    uint32_t delta = (nPPG - ultimoLatidoN) * 10;  // ms (PPG a 100 muestras/s)
    ultimoLatidoN = nPPG;
    float inst = 60000.0f / (float)delta;
    if (inst >= 30.0f && inst <= 220.0f) {
      tasas[latidosValidos % 4] = inst;
      latidosValidos = latidosValidos + 1;
      uint8_t n = latidosValidos < 4 ? latidosValidos : 4;
      float s = 0;
      for (uint8_t i = 0; i < n; i++) s += tasas[i];
      bpmActual = s / n;
      rr[rrIdx] = (float)delta;
      rrIdx = (rrIdx + 1) % 16;
      if (rrN < 16) rrN = rrN + 1;
    }
  }
  if ((nPPG - ultimoLatidoN) * 10 > 3000) {   // más de 3 s sin latido: dato viejo
    bpmActual = 0; latidosValidos = 0;
  }
}

// ================= BUZZER =================
static void actualizarBuzzer() {
  // cada patrón: duraciones alternando encendido/apagado (ms)
  static const uint16_t P1[] = {180, 100, 220};
  static const uint16_t P2[] = {400, 150, 400, 150, 400};
  static const uint16_t P3[] = {100};
  static uint8_t activo = 0, paso = 0;
  static uint32_t t0 = 0;
  const uint16_t* p = nullptr; uint8_t largo = 0;
  if (activo == 0 && buzzerPatron != 0) {
    activo = buzzerPatron; buzzerPatron = 0; paso = 0; t0 = millis();
    tone(PIN_BUZZER, 2500);
  }
  if (activo == 0) return;
  if (activo == 1) { p = P1; largo = 3; } else if (activo == 2) { p = P2; largo = 5; } else { p = P3; largo = 1; }
  if (millis() - t0 >= p[paso]) {
    paso++; t0 = millis();
    if (paso >= largo) { noTone(PIN_BUZZER); activo = 0; return; }
    if (paso % 2 == 0) tone(PIN_BUZZER, 2500); else noTone(PIN_BUZZER);
  }
}

// ================= TAREA 1: SENSORES (cada 10 ms) =================
static void tareaSensores(void*) {
  TickType_t ultimo = xTaskGetTickCount();
  uint32_t disparo = 0;
  uint8_t ciclo = 0;
  for (;;) {
    vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(10));
    if (xSemaphoreTake(mutexI2C, pdMS_TO_TICKS(50)) == pdTRUE) {
      drenarFIFO();
      if (++ciclo % 2 == 0) {                     // PPG cada 20 ms (su FIFO guarda 320 ms)
        ppg.check();
        while (ppg.available()) { procesarPPG(ppg.getFIFOIR()); ppg.nextSample(); }
      }
      xSemaphoreGive(mutexI2C);
    }
    actualizarBuzzer();
    uint32_t total = totalMuestras;
    if (modo == 0 && total >= CAR_N && total - disparo >= HOP_MUESTRAS) {
      disparo = total;
      xTaskNotifyGive(hProceso);
    }
  }
}

// ================= TAREA 2: CLASIFICACIÓN =================
static float ventana[CAR_N][6];
static CarTrabajo trabajo;

static const char* const GRUPOS[3] = {"reposo", "actividad", "evento_atipico"};
#define N_SUAVIZADO 3   // ventanas promediadas para la actividad mostrada

static void publicar(const char* topico, const char* texto) {
  Mensaje m;
  strncpy(m.topico, topico, sizeof(m.topico) - 1); m.topico[sizeof(m.topico) - 1] = 0;
  strncpy(m.texto, texto, sizeof(m.texto) - 1);    m.texto[sizeof(m.texto) - 1] = 0;
  xQueueSend(colaMQTT, &m, 0);   // si la cola está llena (sin red) se descarta
}

static int leerBateria() {
  int raw = analogRead(PIN_BAT_ADC);
  if (raw < 100) return 100;     // sin divisor conectado (alimentado por USB)
  return constrain(map(raw, 1800, 2600, 0, 100), 0, 100);
}

static void dibujarOLED(int clase, float conf, float frec, int bpm, const char* estFC, bool alerta) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  if (alerta) {
    display.fillRect(0, 0, 128, 11, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setCursor(2, 2);
    display.print("! ALERTA ");
    display.print(clase == RF_IDX_IMPACTO ? "IMPACTO" : estFC);
    display.setTextColor(SSD1306_WHITE);
  } else {
    display.setCursor(0, 0);
    display.print(WORKER_ID);
    display.print(modo == 0 ? " | MODELO" : " | CAPTURA");
    display.drawLine(0, 10, 128, 10, SSD1306_WHITE);
  }
  display.setCursor(0, 15);
  display.setTextSize(2);
  display.print(clase >= 0 ? RF_CORTO[clase] : "--");
  display.setTextSize(1);
  display.setCursor(0, 34);
  display.printf("Conf:%3d%%  F:%4.1fHz", (int)(conf * 100), frec);
  display.setCursor(0, 45);
  if (bpm > 0) display.printf("FC:%3d lpm %s", bpm, estFC);
  else display.print("FC: --  (sin contacto)");
  display.setCursor(0, 56);
  display.print(mqtt.connected() ? "MQTT OK" : (WiFi.status() == WL_CONNECTED ? "WiFi OK, sin MQTT" : "SIN RED"));
  display.display();
}

// --- evaluación cardiaca ---
enum { EFC_SIN_DATO, EFC_NORMAL, EFC_BRADI, EFC_TAQUI };
static const char* const NOMBRE_FC[] = {"sin_dato", "normal", "bradicardia", "taquicardia"};

static void tareaProceso(void*) {
  int estadoPrevio = EFC_SIN_DATO, racha = 0;
  uint32_t ultimaAlertaFC[4] = {0, 0, 0, 0};
  uint32_t ultimoImpacto = 0;
  uint32_t alertaVisibleHasta = 0;
  const float fcMax = 220.0f - EDAD_TRABAJADOR;
  char txt[480];

  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (modo != 0) continue;
    uint32_t t0 = micros();

    // 1) copiar las últimas 512 muestras del anillo
    static int16_t crudo[CAR_N][6];
    uint32_t fin;
    portENTER_CRITICAL(&muxRing);
    fin = totalMuestras;
    for (int i = 0; i < CAR_N; i++) memcpy(crudo[i], ring[(fin - CAR_N + i) % RING], 12);
    portEXIT_CRITICAL(&muxRing);
    for (int i = 0; i < CAR_N; i++) {
      const int16_t* s = crudo[i];
      ventana[i][0] = s[0] / ACC_LSB_POR_G;
      ventana[i][1] = s[1] / ACC_LSB_POR_G;
      ventana[i][2] = s[2] / ACC_LSB_POR_G;
      ventana[i][3] = s[3] / GYR_LSB_POR_DPS;
      ventana[i][4] = s[4] / GYR_LSB_POR_DPS;
      ventana[i][5] = s[5] / GYR_LSB_POR_DPS;
    }
    if (ultimaPerdida > fin - CAR_N && ultimaPerdida <= fin) continue;  // ventana con hueco
    for (int i = 0; i < CAR_N; i++)
      for (int k = 0; k < 3; k++) ventana[i][3 + k] -= sesgoGyro[k];

    // 2) características + Random Forest
    float f[N_CARACT], prob[RF_N_CLASES];
    extraer_caracteristicas(ventana, &trabajo, f);
    int clase = rf_predecir(f, prob);
    float conf = prob[clase];
    const char* regla = "modelo";
    float picoG = f[2];
    if (IMPACTO_UMBRAL_DURO_G > 0 && picoG >= IMPACTO_UMBRAL_DURO_G - 1.0f) {
      // pico absoluto real (magnitud cerca de la saturación)
      float maxMag = 0;
      for (int i = 0; i < CAR_N; i++) {
        float m = sqrtf(ventana[i][0] * ventana[i][0] + ventana[i][1] * ventana[i][1] + ventana[i][2] * ventana[i][2]);
        if (m > maxMag) maxMag = m;
      }
      if (maxMag >= IMPACTO_UMBRAL_DURO_G && clase != RF_IDX_IMPACTO) { clase = RF_IDX_IMPACTO; regla = "saturacion"; conf = 1.0f; }
    }
    bool esImpacto = (clase == RF_IDX_IMPACTO);
    float confImpacto = conf;

    // Suavizado: promedio de probabilidades de las últimas N_SUAVIZADO ventanas.
    // Evita que la actividad mostrada salte de una clase a otra en cada ventana.
    static float hist[N_SUAVIZADO][RF_N_CLASES];
    static int nHist = 0, posHist = 0;
    for (int c = 0; c < RF_N_CLASES; c++) hist[posHist][c] = prob[c];
    posHist = (posHist + 1) % N_SUAVIZADO;
    if (nHist < N_SUAVIZADO) nHist++;
    float suav[RF_N_CLASES];
    int claseSuav = 0;
    for (int c = 0; c < RF_N_CLASES; c++) {
      suav[c] = 0;
      for (int h = 0; h < nHist; h++) suav[c] += hist[h][c];
      suav[c] /= nHist;
      if (suav[c] > suav[claseSuav]) claseSuav = c;
    }
    if (!esImpacto) {            // el impacto se muestra tal cual; lo demás, suavizado
      clase = (claseSuav == RF_IDX_IMPACTO) ? clase : claseSuav;
      conf = suav[clase];
      for (int c = 0; c < RF_N_CLASES; c++) prob[c] = suav[c];
    }
    bool indeterminado = conf < CONF_MINIMA;
    int grupo = RF_GRUPO[clase];

    // 3) frecuencia cardiaca con contexto
    float bpm = (latidosValidos >= 3) ? bpmActual : 0;
    bool confiable = dedoPresente && bpm > 0 && !esImpacto && f[0] < FC_ACC_STD_MAX;
    int estado = EFC_SIN_DATO;
    bool critico = false;
    if (bpm > 0) {
      if (bpm < FC_BRADI) { estado = EFC_BRADI; critico = bpm < FC_CRITICA_BAJA; }
      else if (grupo == 0) { if (bpm > FC_TAQUI_REPOSO) { estado = EFC_TAQUI; critico = bpm > FC_CRITICA_ALTA_REP; } else estado = EFC_NORMAL; }
      else { if (bpm > FC_TAQUI_ESFUERZO * fcMax) { estado = EFC_TAQUI; critico = bpm > fcMax; } else estado = EFC_NORMAL; }
    }
    if (confiable) { racha = (estado == estadoPrevio) ? racha + 1 : 1; estadoPrevio = estado; }
    float rmssd = 0;
    {
      uint8_t n = rrN, idx = rrIdx;
      if (n >= 3) {
        float s = 0; int c = 0;
        for (int i = 1; i < n; i++) {
          float a = rr[(idx + 16 - n + i - 1) % 16], b = rr[(idx + 16 - n + i) % 16];
          s += (b - a) * (b - a); c++;
        }
        rmssd = sqrtf(s / c);
      }
    }

    // 4) alertas
    uint32_t ahora = millis();
    bool hayAlerta = false;
    if (esImpacto && (confImpacto >= CONF_ALERTA_IMPACTO || strcmp(regla, "saturacion") == 0) &&
        ahora - ultimoImpacto > ENFRIAMIENTO_IMPACTO_MS) {
      ultimoImpacto = ahora;
      buzzerPatron = 1;
      hayAlerta = true;
      snprintf(txt, sizeof(txt),
               "{\"worker_id\":\"%s\",\"tipo\":\"IMPACTO\",\"nivel\":\"advertencia\",\"conf\":%.2f,"
               "\"regla\":\"%s\",\"pico_g\":%.2f,\"jerk_max\":%.1f,\"gyro_max\":%.0f,\"bpm\":%d}",
               WORKER_ID, confImpacto, regla, picoG, f[4], f[17], (int)bpm);
      publicar(TOPICO_ALERTAS, txt);
    }
    if ((estado == EFC_BRADI || estado == EFC_TAQUI) && confiable &&
        (critico || racha >= VENTANAS_CONFIRMAR) && ahora - ultimaAlertaFC[estado] > ENFRIAMIENTO_FC_MS) {
      ultimaAlertaFC[estado] = ahora;
      buzzerPatron = 2;
      hayAlerta = true;
      snprintf(txt, sizeof(txt),
               "{\"worker_id\":\"%s\",\"tipo\":\"%s\",\"nivel\":\"%s\",\"bpm\":%d,\"contexto\":\"%s\","
               "\"ventanas\":%d,\"hrv_rmssd\":%.1f}",
               WORKER_ID, estado == EFC_BRADI ? "BRADICARDIA" : "TAQUICARDIA", critico ? "critica" : "advertencia",
               (int)bpm, GRUPOS[grupo], racha, rmssd);
      publicar(TOPICO_ALERTAS, txt);
    }
    if (estado == EFC_NORMAL && confiable) { ultimaAlertaFC[EFC_BRADI] = 0; ultimaAlertaFC[EFC_TAQUI] = 0; }
    if (hayAlerta) alertaVisibleHasta = ahora + 4000;

    // 5) telemetría
    uint32_t msProc = (micros() - t0) / 1000;
    char probs[96];
    int pp = 0;
    for (int c = 0; c < RF_N_CLASES; c++)
      pp += snprintf(probs + pp, sizeof(probs) - pp, "%s%.2f", c ? "," : "", prob[c]);
    snprintf(txt, sizeof(txt),
             "{\"worker_id\":\"%s\",\"clase\":\"%s\",\"categoria\":\"%s\",\"descripcion\":\"%s\","
             "\"grupo\":\"%s\",\"conf\":%.2f,\"indeterminado\":%d,\"p\":[%s],\"frec_dom\":%.2f,"
             "\"acc_std\":%.3f,\"pico_g\":%.2f,\"gyro_media\":%.1f,\"jerk_max\":%.1f,\"bpm\":%d,"
             "\"estado_fc\":\"%s\",\"fc_confiable\":%d,\"hrv_rmssd\":%.1f,\"bat\":%d,\"perdidas\":%u,\"ms_proc\":%u}",
             WORKER_ID, RF_CLASES[clase], RF_CATEGORIA[clase], RF_DESCRIPCION[clase], GRUPOS[grupo], conf,
             indeterminado ? 1 : 0, probs, f[6], f[0], picoG, f[15], f[4],
             (int)bpm, NOMBRE_FC[estado], confiable ? 1 : 0, rmssd, leerBateria(),
             (unsigned)nPerdidas, (unsigned)msProc);
    publicar(TOPICO_TELEMETRIA, txt);
    Serial.println(txt);

    if (xSemaphoreTake(mutexI2C, pdMS_TO_TICKS(100)) == pdTRUE) {
      dibujarOLED(clase, conf, f[6], (int)bpm, NOMBRE_FC[estado], ahora < alertaVisibleHasta);
      xSemaphoreGive(mutexI2C);
    }
  }
}

// ================= RED =================
static void alComando(char* topico, byte* datos, unsigned int largo) {
  char cmd[24] = {0};
  memcpy(cmd, datos, largo < sizeof(cmd) - 1 ? largo : sizeof(cmd) - 1);
  for (char* c = cmd; *c; c++) *c = tolower(*c);
  if (strstr(cmd, "captura")) { modo = 1; Serial.println("Modo CAPTURA"); }
  else if (strstr(cmd, "inferencia") || strstr(cmd, "modelo")) { modo = 0; Serial.println("Modo INFERENCIA"); }
  else if (strstr(cmd, "beep")) buzzerPatron = 3;
}

static void gestionarRed() {
  static uint32_t tWifi = 0, tMqtt = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - tWifi > 10000) { tWifi = millis(); WiFi.disconnect(); WiFi.begin(WIFI_SSID, WIFI_PASS); }
    return;
  }
  if (!mqtt.connected()) {
    if (millis() - tMqtt > 5000) {
      tMqtt = millis();
      String cid = String("Wearable_") + WORKER_ID + "_" + String((uint32_t)ESP.getEfuseMac(), HEX);
      if (mqtt.connect(cid.c_str(), MQTT_USER, MQTT_PASS)) {
        mqtt.subscribe(TOPICO_COMANDOS);
        Serial.println("MQTT conectado");
      }
    }
    return;
  }
  mqtt.loop();
}

// En modo captura manda bloques de 40 muestras crudas (200 ms) con su número de secuencia.
static void enviarCaptura() {
  static uint32_t leidas = 0;
  static uint8_t modoPrevio = 0;
  if (modo != 1) { modoPrevio = modo; return; }
  uint32_t total = totalMuestras;
  if (modoPrevio != 1) { leidas = total; modoPrevio = 1; }
  if (total - leidas > RING - 80) leidas = total - (RING - 80);   // se perdió señal (red lenta)
  static char txt[1900];
  for (int n = 0; n < 3 && total - leidas >= 40; n++) {
    int p = snprintf(txt, sizeof(txt), "{\"w\":\"%s\",\"s\":%u,\"fs\":%d,\"bpm\":%d,\"d\":[",
                     WORKER_ID, (unsigned)leidas, IMU_FS_HZ, (int)bpmActual);
    static int16_t bloque[40][6];
    portENTER_CRITICAL(&muxRing);
    for (int i = 0; i < 40; i++) memcpy(bloque[i], ring[(leidas + i) % RING], 12);
    portEXIT_CRITICAL(&muxRing);
    for (int i = 0; i < 40; i++) {
      const int16_t* s = bloque[i];
      p += snprintf(txt + p, sizeof(txt) - p, "%s%d,%d,%d,%d,%d,%d", i ? "," : "",
                    s[0], s[1], s[2],
                    (int)(s[3] - sesgoGyro[0] * GYR_LSB_POR_DPS),
                    (int)(s[4] - sesgoGyro[1] * GYR_LSB_POR_DPS),
                    (int)(s[5] - sesgoGyro[2] * GYR_LSB_POR_DPS));
    }
    snprintf(txt + p, sizeof(txt) - p, "]}");
    if (!mqtt.connected() || !mqtt.publish(TOPICO_CAPTURA, txt)) break;
    leidas += 40;
  }
  static uint32_t tOled = 0;
  if (millis() - tOled > 1000 && xSemaphoreTake(mutexI2C, pdMS_TO_TICKS(50)) == pdTRUE) {
    tOled = millis();
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);  display.print(WORKER_ID); display.print(" | CAPTURA");
    display.drawLine(0, 10, 128, 10, SSD1306_WHITE);
    display.setCursor(0, 18); display.printf("Muestras: %u", (unsigned)leidas);
    display.setCursor(0, 30); display.printf("Huecos FIFO: %u", (unsigned)nPerdidas);
    display.setCursor(0, 42); display.printf("FC: %d lpm", (int)bpmActual);
    display.setCursor(0, 56); display.print(mqtt.connected() ? "MQTT OK" : "SIN MQTT");
    display.display();
    xSemaphoreGive(mutexI2C);
  }
}

// ================= SETUP =================
static void mensajeOLED(const char* titulo, const char* l1, const char* l2) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);  display.println(titulo);
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);
  display.setCursor(0, 22); display.println(l1);
  display.setCursor(0, 40); display.println(l2);
  display.display();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUZZER, OUTPUT);
  noTone(PIN_BUZZER);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C) && !display.begin(SSD1306_SWITCHCAPVCC, 0x3D)) {
    Serial.println("FALLO CRITICO: OLED no responde.");
    while (1) delay(1000);
  }
  mensajeOLED("AUTODIAGNOSTICO", "Verificando sensores", "y bateria...");
  delay(600);

  if (!configurarMPU()) {
    mensajeOLED("ERROR HARDWARE", "IMU MPU-6500", "no detectada (0x68)");
    while (1) delay(1000);
  }
  if (!ppg.begin(Wire, I2C_SPEED_FAST)) {
    mensajeOLED("ERROR HARDWARE", "Sensor MAX30102", "no detectado (0x57)");
    while (1) delay(1000);
  }
  // brillo 0x28, promedio 4, modo rojo+IR, 400 Hz -> 100 muestras/s efectivas
  ppg.setup(40, 4, 2, 400, 411, 4096);
  Wire.setClock(400000);

  char bat[32];
  snprintf(bat, sizeof(bat), "Sensores OK | Bat:%d%%", leerBateria());
  mensajeOLED("INICIO DE SESION", WORKER_ID, bat);
  tone(PIN_BUZZER, 2500); delay(100); noTone(PIN_BUZZER);
  delay(1200);

  // Calibración: sesgo del giroscopio con la muñeca quieta (2 s)
  mensajeOLED("CALIBRACION INICIAL", "Mantenga la muneca", "quieta (2 seg)...");
  resetFIFO();
  delay(50);
  double suma[3] = {0, 0, 0};
  uint32_t n = 0;
  uint32_t tFin = millis() + 2000;
  while (millis() < tFin) {
    drenarFIFO();
    while (n < totalMuestras) {
      const int16_t* s = ring[n % RING];
      for (int k = 0; k < 3; k++) suma[k] += s[3 + k] / GYR_LSB_POR_DPS;
      n++;
    }
    delay(10);
  }
  if (n > 50) for (int k = 0; k < 3; k++) sesgoGyro[k] = suma[k] / n;
  Serial.printf("Sesgo giroscopio: %.2f %.2f %.2f °/s (%u muestras)\n", sesgoGyro[0], sesgoGyro[1], sesgoGyro[2], (unsigned)n);

  mensajeOLED("CONECTANDO RED", "Enlazando servidor", MQTT_HOST);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(alComando);
  mqtt.setBufferSize(2048);
  mqtt.setSocketTimeout(3);

  mutexI2C = xSemaphoreCreateMutex();
  colaMQTT = xQueueCreate(8, sizeof(Mensaje));
  xTaskCreatePinnedToCore(tareaProceso, "proceso", 8192, nullptr, 2, &hProceso, 1);
  xTaskCreatePinnedToCore(tareaSensores, "sensores", 4096, nullptr, 3, nullptr, 1);

  mensajeOLED("SISTEMA LISTO", "Monitoreo activo", modo == 0 ? "Modo: MODELO" : "Modo: CAPTURA");
}

// ================= LOOP: red y publicación =================
void loop() {
  gestionarRed();
  Mensaje m;
  while (xQueueReceive(colaMQTT, &m, 0) == pdTRUE) {
    if (mqtt.connected()) mqtt.publish(m.topico, m.texto);
  }
  enviarCaptura();
  delay(5);
}
