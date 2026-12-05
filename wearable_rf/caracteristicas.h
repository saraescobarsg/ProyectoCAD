// =====================================================================
//  caracteristicas.h  —  Extracción de características de una ventana IMU
//  (MPU-6500: 3 ejes acelerómetro en g + 3 ejes giroscopio en °/s)
//
//  IMPORTANTE: este archivo tiene un espejo exacto en Python
//  (entrenamiento/caracteristicas.py). Si cambias algo aquí, cámbialo allá
//  y vuelve a entrenar; si no, el modelo recibe números distintos a los que
//  vio al entrenar.
// =====================================================================
#ifndef CARACTERISTICAS_H
#define CARACTERISTICAS_H

#include <math.h>
#include <string.h>

#define CAR_N        512      // muestras por ventana (2.56 s a 200 Hz)
#define CAR_FS       200.0f   // Hz
#define CAR_DEC      4        // diezmado para la autocorrelación (-> 50 Hz)
#define CAR_ND       (CAR_N / CAR_DEC)
#define CAR_LAG_MIN  12       // 0.24 s a 50 Hz
#define CAR_LAG_MAX  125      // 2.50 s a 50 Hz
#define N_CARACT     28

#ifndef PI
#define PI 3.14159265358979f
#endif

static const char* const NOMBRES_CARACT[N_CARACT] = {
  "acc_std", "acc_p2p", "acc_pico", "acc_curtosis", "jerk_max", "jerk_rms",
  "acc_f_dom", "acc_f_centroide", "acc_entropia",
  "acc_b_0.3_3", "acc_b_3_8", "acc_b_8_15", "acc_b_15_30", "acc_b_30_60", "acc_b_60_100",
  "gyr_media", "gyr_std", "gyr_max", "gyr_f_dom", "gyr_b_0.3_3", "gyr_b_3_15",
  "acc_dir_ratio", "gyr_dir_ratio", "gyr_std_eje1",
  "acc_periodicidad", "acc_periodo_s", "gyr_periodicidad", "acc_gyr_corr"
};

// Bandas de energía relativa del acelerómetro (Hz)
static const float BANDAS_ACC[6][2] = {
  {0.3f, 3.0f}, {3.0f, 8.0f}, {8.0f, 15.0f}, {15.0f, 30.0f}, {30.0f, 60.0f}, {60.0f, 100.01f}
};

// ---------------- FFT radix-2 en sitio ----------------
static void car_fft(float* re, float* im, int n) {
  int j = 0;
  for (int i = 0; i < n; i++) {
    if (i < j) {
      float t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
    int m = n >> 1;
    while (m >= 1 && j >= m) { j -= m; m >>= 1; }
    j += m;
  }
  for (int len = 2; len <= n; len <<= 1) {
    float ang = -2.0f * PI / (float)len;
    for (int k = 0; k < len / 2; k++) {
      float wr = cosf(ang * k), wi = sinf(ang * k);
      for (int i = k; i < n; i += len) {
        int p = i + len / 2;
        float tr = wr * re[p] - wi * im[p];
        float ti = wr * im[p] + wi * re[p];
        re[p] = re[i] - tr; im[p] = im[i] - ti;
        re[i] += tr;        im[i] += ti;
      }
    }
  }
}

// Espectro de potencia (bins 1..N/2-1) de x con media removida y ventana de Hann.
// re/im son buffers de trabajo de tamaño CAR_N; potencia de tamaño CAR_N/2.
static void car_espectro(const float* x, float* re, float* im, float* potencia) {
  float media = 0;
  for (int i = 0; i < CAR_N; i++) media += x[i];
  media /= CAR_N;
  for (int i = 0; i < CAR_N; i++) {
    float w = 0.5f - 0.5f * cosf(2.0f * PI * i / (float)(CAR_N - 1));
    re[i] = (x[i] - media) * w;
    im[i] = 0;
  }
  car_fft(re, im, CAR_N);
  potencia[0] = 0;
  for (int k = 1; k < CAR_N / 2; k++) potencia[k] = re[k] * re[k] + im[k] * im[k];
}

static float car_banda(const float* P, float total, float lo, float hi) {
  float s = 0;
  for (int k = 1; k < CAR_N / 2; k++) {
    float f = k * CAR_FS / CAR_N;
    if (f >= lo && f < hi) s += P[k];
  }
  return s / total;
}

// Máxima autocorrelación normalizada (lags 0.24–2.5 s) sobre la señal diezmada.
static void car_periodicidad(const float* x, float* dec, float* pico, float* periodo) {
  float media = 0;
  for (int i = 0; i < CAR_ND; i++) {
    float s = 0;
    for (int k = 0; k < CAR_DEC; k++) s += x[i * CAR_DEC + k];
    dec[i] = s / CAR_DEC;
    media += dec[i];
  }
  media /= CAR_ND;
  float e0 = 0;
  for (int i = 0; i < CAR_ND; i++) { dec[i] -= media; e0 += dec[i] * dec[i]; }
  *pico = 0; *periodo = 0;
  if (e0 < 1e-12f) return;
  float mejor = -2; int lag_mejor = CAR_LAG_MIN;
  for (int lag = CAR_LAG_MIN; lag <= CAR_LAG_MAX; lag++) {
    float s = 0;
    for (int i = 0; i + lag < CAR_ND; i++) s += dec[i] * dec[i + lag];
    float r = s / e0;
    if (r > mejor) { mejor = r; lag_mejor = lag; }
  }
  *pico = mejor;
  *periodo = lag_mejor / (CAR_FS / CAR_DEC);
}

// Las sumas se acumulan en double: con señales casi quietas el float pierde precisión.
static float car_std(const float* x, int n, float* media_out) {
  double m = 0;
  for (int i = 0; i < n; i++) m += x[i];
  m /= n;
  double v = 0;
  for (int i = 0; i < n; i++) v += ((double)x[i] - m) * ((double)x[i] - m);
  if (media_out) *media_out = (float)m;
  return (float)sqrt(v / n);
}

// Estructura de trabajo (~16 KB): se pasa desde fuera para no usar la pila.
typedef struct {
  float amag[CAR_N];
  float gmag[CAR_N];
  float re[CAR_N];
  float im[CAR_N];
  float P[CAR_N / 2];
  float eje[CAR_N];
  float dec[CAR_ND];
} CarTrabajo;

// datos: arreglo [CAR_N][6] = ax ay az (g)  gx gy gz (°/s)
static void extraer_caracteristicas(const float datos[][6], CarTrabajo* w, float* f) {
  const int N = CAR_N;
  // magnitudes
  for (int i = 0; i < N; i++) {
    const float* s = datos[i];
    w->amag[i] = sqrtf(s[0] * s[0] + s[1] * s[1] + s[2] * s[2]);
    w->gmag[i] = sqrtf(s[3] * s[3] + s[4] * s[4] + s[5] * s[5]);
  }
  // ---- acelerómetro (señal dinámica con signo: magnitud - su media) ----
  float amed;
  float astd = car_std(w->amag, N, &amed);
  float mx = -1e9f, mn = 1e9f, pico = 0;
  double m2 = 0, m4 = 0;
  for (int i = 0; i < N; i++) {
    float d = w->amag[i] - amed;
    if (d > mx) mx = d;
    if (d < mn) mn = d;
    if (fabsf(d) > pico) pico = fabsf(d);
    double dd = (double)d * d;
    m2 += dd; m4 += dd * dd;
  }
  m2 /= N; m4 /= N;
  f[0] = astd;
  f[1] = mx - mn;
  f[2] = pico;
  f[3] = (m2 > 1e-12) ? (float)(m4 / (m2 * m2) - 3.0) : 0.0f;
  float jmax = 0, jsum = 0;
  for (int i = 1; i < N; i++) {
    float j = fabsf(w->amag[i] - w->amag[i - 1]) * CAR_FS;
    if (j > jmax) jmax = j;
    jsum += j * j;
  }
  f[4] = jmax;
  f[5] = sqrtf(jsum / (N - 1));

  car_espectro(w->amag, w->re, w->im, w->P);
  float total = 1e-12f, fc = 0, pmax = -1; int kmax = 1;
  for (int k = 1; k < N / 2; k++) {
    total += w->P[k];
    fc += (k * CAR_FS / N) * w->P[k];
    if (w->P[k] > pmax) { pmax = w->P[k]; kmax = k; }
  }
  float ent = 0;
  for (int k = 1; k < N / 2; k++) {
    float p = w->P[k] / total;
    if (p > 1e-12f) ent -= p * log2f(p);
  }
  f[6] = kmax * CAR_FS / N;
  f[7] = fc / total;
  f[8] = ent / log2f((float)(N / 2 - 1));
  for (int b = 0; b < 6; b++) f[9 + b] = car_banda(w->P, total, BANDAS_ACC[b][0], BANDAS_ACC[b][1]);

  // ---- giroscopio ----
  float gmed;
  float gstd = car_std(w->gmag, N, &gmed);
  float gmax = 0;
  for (int i = 0; i < N; i++) if (w->gmag[i] > gmax) gmax = w->gmag[i];
  f[15] = gmed;
  f[16] = gstd;
  f[17] = gmax;
  car_espectro(w->gmag, w->re, w->im, w->P);
  float gtot = 1e-12f, gpmax = -1; int gk = 1;
  for (int k = 1; k < N / 2; k++) {
    gtot += w->P[k];
    if (w->P[k] > gpmax) { gpmax = w->P[k]; gk = k; }
  }
  f[18] = gk * CAR_FS / N;
  f[19] = car_banda(w->P, gtot, 0.3f, 3.0f);
  f[20] = car_banda(w->P, gtot, 3.0f, 15.0f);

  // ---- desviación por eje, ordenada (no depende de cómo se ponga la IMU) ----
  for (int grupo = 0; grupo < 2; grupo++) {
    float s[3];
    for (int e = 0; e < 3; e++) {
      for (int i = 0; i < N; i++) w->eje[i] = datos[i][grupo * 3 + e];
      s[e] = car_std(w->eje, N, 0);
    }
    float smax = s[0];
    if (s[1] > smax) smax = s[1];
    if (s[2] > smax) smax = s[2];
    float ratio = smax / (s[0] + s[1] + s[2] + 1e-9f);
    if (grupo == 0) f[21] = ratio;
    else { f[22] = ratio; f[23] = smax; }
  }

  // ---- periodicidad (ritmo de pasos / golpes) ----
  for (int i = 0; i < N; i++) w->eje[i] = w->amag[i];
  car_periodicidad(w->eje, w->dec, &f[24], &f[25]);
  float gper, gperiodo;
  car_periodicidad(w->gmag, w->dec, &gper, &gperiodo);
  f[26] = gper;

  // ---- correlación acelerómetro-giroscopio ----
  double sab = 0;
  for (int i = 0; i < N; i++) sab += (double)(w->amag[i] - amed) * (w->gmag[i] - gmed);
  sab /= N;
  f[27] = (astd > 1e-9f && gstd > 1e-9f) ? (float)fabs(sab / ((double)astd * gstd)) : 0.0f;
}

#endif
