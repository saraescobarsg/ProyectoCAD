// =====================================================================
//  config.h  —  Parámetros del wearable (todo lo que normalmente se ajusta)
// =====================================================================
#ifndef CONFIG_H
#define CONFIG_H

// ---------- Placa ----------
// Descomenta si compilas para ESP32-S3:
// #define USAR_ESP32_S3
#ifdef USAR_ESP32_S3
  #define PIN_SDA      8
  #define PIN_SCL      9
  #define PIN_BAT_ADC  4
  #define PIN_BUZZER   10
#else
  #define PIN_SDA      21
  #define PIN_SCL      22
  #define PIN_BAT_ADC  34
  #define PIN_BUZZER   25
#endif

// ---------- Identidad y red ----------
#define WORKER_ID        "TRAB-01"
#define MQTT_HOST        "172.20.10.6"
#define MQTT_PORT        1883
#define TOPICO_TELEMETRIA "wearable/construccion/telemetria"
#define TOPICO_ALERTAS    "wearable/construccion/alertas"
#define TOPICO_CAPTURA    "wearable/construccion/captura/" WORKER_ID
#define TOPICO_COMANDOS   "wearable/construccion/cmd/" WORKER_ID

// Modo al encender: 0 = inferencia (modelo funcionando), 1 = captura (manda datos crudos)
#define MODO_INICIAL     0

// ---------- IMU (MPU-6500) ----------
// 200 Hz, ±8 g, ±1000 °/s, filtros internos ~92-99 Hz. NO cambiar sin reentrenar.
#define IMU_FS_HZ        200
#define ACC_LSB_POR_G    4096.0f
#define GYR_LSB_POR_DPS  32.8f
#define HOP_MUESTRAS     256     // analizar cada 1.28 s (ventanas de 2.56 s con 50 % de solape)

// ---------- Clasificación ----------
#define CONF_MINIMA          0.50f  // por debajo se reporta como "indeterminado"
#define CONF_ALERTA_IMPACTO  0.60f
#define ENFRIAMIENTO_IMPACTO_MS 3000  // no repetir la alerta del mismo golpe (ventanas solapadas)
// Red de seguridad: si la aceleración llega casi a la saturación del sensor (±8 g) se
// marca impacto aunque el modelo dude. Pon 0 para desactivar y dejar todo al modelo.
#define IMPACTO_UMBRAL_DURO_G 7.5f

// ---------- Frecuencia cardiaca ----------
#define EDAD_TRABAJADOR      40      // FC máxima estimada = 220 - edad
#define FC_BRADI             60.0f   // < 60 lpm
#define FC_TAQUI_REPOSO      100.0f  // > 100 lpm en descanso
#define FC_TAQUI_ESFUERZO    0.85f   // > 85 % de la FC máxima en actividad
#define FC_CRITICA_BAJA      40.0f   // alerta inmediata
#define FC_CRITICA_ALTA_REP  150.0f  // alerta inmediata en descanso
#define VENTANAS_CONFIRMAR   4       // ventanas seguidas (~5 s) para confirmar una alerta
#define ENFRIAMIENTO_FC_MS   60000   // no repetir la misma alerta cardiaca antes de 1 min
#define IR_DEDO_PRESENTE     50000   // umbral del MAX30102 para considerar piel en contacto
// Con mucho movimiento el PPG se llena de ruido: esas ventanas no cuentan para alertar
#define FC_ACC_STD_MAX       0.35f   // g

#endif
