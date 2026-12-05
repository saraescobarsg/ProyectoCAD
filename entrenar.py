"""Entrena el Random Forest con TUS grabaciones reales y lo exporta a C para la ESP32.

  python entrenar.py                         # lee los CSV de ../capturas_imu
  python entrenar.py --datos C:/ruta/capturas_imu

Los CSV son los de guardar_captura_imu.py (o capturar.py):
  actividad,muestra,t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps
Cada archivo es una sesión. Graba varias sesiones por actividad (ideal 3 o más).

Clases del modelo:
  descanso    -> Reposo
  caminata    -> Actividad cotidiana
  martillando -> Uso de herramienta mecánica
  taladrando  -> Uso de herramienta eléctrica
  impacto     -> Impacto / movimiento brusco (evento atípico, ALERTA)
                 * no tiene grabaciones: se SIMULA encima de ventanas reales

Validación honesta: se deja fuera una sesión completa, se entrena con el resto y se prueba
con esa sesión; se repite con todas. Luego el modelo final se entrena con todo.

Salida:
  ../firmware/wearable_rf/modelo_rf.h
  modelo_rf.joblib, reporte_entrenamiento.txt
"""
import argparse
import glob
import os
import time

import joblib
import numpy as np
import pandas as pd
from sklearn.ensemble import RandomForestClassifier
from sklearn.metrics import classification_report, confusion_matrix

import caracteristicas as car
import sintetico

AQUI = os.path.dirname(os.path.abspath(__file__))
SALIDA_H = os.path.join(AQUI, "..", "firmware", "wearable_rf", "modelo_rf.h")

CLASES = ["descanso", "caminata", "martillando", "taladrando", "impacto"]
CATEGORIA = {
    "descanso": "reposo",
    "caminata": "actividad_cotidiana",
    "martillando": "herramienta_mecanica",
    "taladrando": "herramienta_electrica",
    "impacto": "impacto",
}
DESCRIPCION = {   # lo que se muestra (texto completo)
    "descanso": "Reposo",
    "caminata": "Actividad cotidiana",
    "martillando": "Herramienta mecanica",
    "taladrando": "Herramienta electrica",
    "impacto": "Impacto / mov. brusco",
}
CORTO = {         # OLED en letra grande (máx. 10 caracteres)
    "descanso": "REPOSO",
    "caminata": "COTIDIANA",
    "martillando": "MECANICA",
    "taladrando": "ELECTRICA",
    "impacto": "IMPACTO",
}
GRUPO = {"descanso": 0, "caminata": 1, "martillando": 1, "taladrando": 1, "impacto": 2}  # 0 reposo, 1 actividad, 2 evento
ALIAS = {
    "descanso": "descanso", "reposo": "descanso",
    "caminata": "caminata", "caminando": "caminata", "cotidiana": "caminata",
    "martillando": "martillando", "martillo": "martillando", "herramienta_mecanica": "martillando",
    "taladrando": "taladrando", "taladro": "taladrando", "herramienta_electrica": "taladrando",
    "impacto": "impacto",
}
HOP_PRUEBA = 128   # paso entre ventanas para evaluar (75 % de solape)
HOP_ENTRENO = 64   # más ventanas para entrenar
RECORTE_S = 5.0    # se descartan los primeros y últimos segundos de cada sesión (tomar/soltar la herramienta)


# ---------------------------------------------------------------- datos reales
def cargar_sesiones(carpeta):
    """Devuelve lista de (sesion, clase, [tramos (n,6)]) partiendo donde haya huecos."""
    sesiones = []
    archivos = sorted(glob.glob(os.path.join(carpeta, "**", "*.csv"), recursive=True))
    for ruta in archivos:
        d = pd.read_csv(ruta)
        if "actividad" not in d.columns:
            continue
        clase = ALIAS.get(str(d["actividad"].iloc[0]).strip().lower())
        if clase is None:
            print(f"  [!] {os.path.basename(ruta)}: actividad '{d['actividad'].iloc[0]}' desconocida, se omite")
            continue
        cols = ["ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps"]
        x = d[cols].to_numpy(float)
        corte = np.diff(d["muestra"].to_numpy()) != 1
        if "t_us" in d.columns:
            corte |= np.diff(d["t_us"].to_numpy()) > 20000   # > 20 ms sin muestras
        idx = np.flatnonzero(corte) + 1
        partes = np.split(x, idx)
        r = int(RECORTE_S * 200)
        if len(partes) == 1:
            partes = [partes[0][r:len(partes[0]) - r]]
        else:
            partes[0] = partes[0][r:]
            partes[-1] = partes[-1][:len(partes[-1]) - r]
        tramos = [t for t in partes if len(t) >= car.N]
        sesiones.append((os.path.splitext(os.path.basename(ruta))[0], clase, tramos))
    return sesiones


def ventanas(tramos, hop):
    out = []
    for t in tramos:
        for i in range(0, len(t) - car.N + 1, hop):
            out.append(t[i:i + car.N])
    return out


def aumentar(v, rng):
    """Copia levemente distinta de una ventana real: ±15 % de intensidad y algo de ruido."""
    w = v.copy()
    media = w.mean(0)
    w[:, :3] = media[:3] + (w[:, :3] - media[:3]) * rng.uniform(0.85, 1.15)
    w[:, 3:] = media[3:] + (w[:, 3:] - media[3:]) * rng.uniform(0.85, 1.15)
    w[:, :3] += rng.normal(0, 0.003, (len(w), 3))
    w[:, 3:] += rng.normal(0, 0.1, (len(w), 3))
    return w


def armar(sesiones, hop, rng, n_aumento=0, n_impacto=None):
    """Matriz de características + etiquetas; agrega impactos simulados sobre fondos reales."""
    X, y, fondos = [], [], []
    for _, clase, tramos in sesiones:
        for v in ventanas(tramos, hop):
            X.append(car.extraer(v)); y.append(clase)
            for _ in range(n_aumento):
                X.append(car.extraer(aumentar(v, rng))); y.append(clase)
            fondos.append(v)
    if fondos:
        conteo = np.bincount([CLASES.index(c) for c in y], minlength=len(CLASES))
        n_imp = n_impacto if n_impacto is not None else int(np.mean(conteo[conteo > 0]))
        for _ in range(n_imp):
            base = fondos[rng.integers(len(fondos))]
            X.append(car.extraer(sintetico.agregar_impacto(base, rng))); y.append("impacto")
    return np.array(X), np.array(y)


def nuevo_rf(a):
    return RandomForestClassifier(n_estimators=a.arboles, max_depth=a.profundidad, min_samples_leaf=3,
                                  max_features="sqrt", class_weight="balanced", n_jobs=-1,
                                  random_state=a.semilla)


# ---------------------------------------------------------------- exportar a C
def _flotante_c(v):
    s = f"{v:.9g}"
    if not any(ch in s for ch in ".eEn"):
        s += ".0"
    return s + "f"


def exportar_c(rf, ruta, info):
    feats, umbrales, izq, der, hojas, raices = [], [], [], [], [], []
    orden = [list(rf.classes_).index(c) for c in CLASES]
    for est in rf.estimators_:
        t = est.tree_
        base = len(feats)
        raices.append(base)
        for i in range(t.node_count):
            if t.children_left[i] == -1:
                p = t.value[i][0]
                p = (p / p.sum())[orden]
                feats.append(-1); umbrales.append(0.0); izq.append(len(hojas)); der.append(0)
                hojas.append(np.round(p * 255).astype(int))
            else:
                feats.append(int(t.feature[i])); umbrales.append(float(t.threshold[i]))
                izq.append(base + int(t.children_left[i])); der.append(base + int(t.children_right[i]))
    n_nodos, n_hojas = len(feats), len(hojas)
    assert n_nodos < 65535, "modelo demasiado grande: baja --arboles o --profundidad"

    def fila(vals, fmt, por=12):
        return "\n".join("  " + ", ".join(fmt(v) for v in vals[i:i + por]) + "," for i in range(0, len(vals), por))

    def lista_str(d):
        return ", ".join(f'"{d[c]}"' for c in CLASES)

    tam = n_nodos * 9 + n_hojas * len(CLASES)
    with open(ruta, "w", encoding="utf-8") as fh:
        fh.write(f"""// =====================================================================
//  modelo_rf.h  —  GENERADO por entrenamiento/entrenar.py ({time.strftime('%Y-%m-%d %H:%M')})
//  {info}
//  Random Forest: {len(raices)} árboles, {n_nodos} nodos, {n_hojas} hojas (~{tam / 1024:.1f} KB en flash)
//  No editar a mano: vuelve a ejecutar entrenar.py
// =====================================================================
#ifndef MODELO_RF_H
#define MODELO_RF_H
#include <stdint.h>

#define RF_N_CLASES {len(CLASES)}
#define RF_N_ARBOLES {len(raices)}
#define RF_N_CARACT {len(car.NOMBRES)}
#define RF_IDX_IMPACTO {CLASES.index("impacto")}

static const char* const RF_CLASES[RF_N_CLASES] = {{ {lista_str({c: c for c in CLASES})} }};
static const char* const RF_CATEGORIA[RF_N_CLASES] = {{ {lista_str(CATEGORIA)} }};
static const char* const RF_DESCRIPCION[RF_N_CLASES] = {{ {lista_str(DESCRIPCION)} }};
static const char* const RF_CORTO[RF_N_CLASES] = {{ {lista_str(CORTO)} }};
// 0 = reposo, 1 = actividad, 2 = evento atípico
static const uint8_t RF_GRUPO[RF_N_CLASES] = {{ {", ".join(str(GRUPO[c]) for c in CLASES)} }};

static const uint16_t RF_RAIZ[RF_N_ARBOLES] = {{
{fila(raices, str)}
}};
static const int8_t RF_FEAT[{n_nodos}] = {{
{fila(feats, str, 24)}
}};
static const float RF_UMBRAL[{n_nodos}] = {{
{fila(umbrales, _flotante_c, 8)}
}};
static const uint16_t RF_IZQ[{n_nodos}] = {{
{fila(izq, str, 16)}
}};
static const uint16_t RF_DER[{n_nodos}] = {{
{fila(der, str, 16)}
}};
static const uint8_t RF_HOJA[{n_hojas}][RF_N_CLASES] = {{
{fila(["{" + ", ".join(map(str, h)) + "}" for h in hojas], str, 8)}
}};

// Devuelve la clase ganadora y deja en prob[] la probabilidad de cada clase (0..1).
static int rf_predecir(const float* x, float* prob) {{
  uint32_t acum[RF_N_CLASES] = {{0}};
  for (int a = 0; a < RF_N_ARBOLES; a++) {{
    uint16_t i = RF_RAIZ[a];
    while (RF_FEAT[i] >= 0) i = (x[RF_FEAT[i]] <= RF_UMBRAL[i]) ? RF_IZQ[i] : RF_DER[i];
    const uint8_t* h = RF_HOJA[RF_IZQ[i]];
    for (int c = 0; c < RF_N_CLASES; c++) acum[c] += h[c];
  }}
  int mejor = 0;
  uint32_t total = 0;
  for (int c = 0; c < RF_N_CLASES; c++) {{
    total += acum[c];
    if (acum[c] > acum[mejor]) mejor = c;
  }}
  for (int c = 0; c < RF_N_CLASES; c++) prob[c] = total ? (float)acum[c] / (float)total : 0.0f;
  return mejor;
}}

#endif
""")
    return n_nodos, tam


# ---------------------------------------------------------------- principal
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--datos", default=os.path.join(AQUI, "..", "capturas_imu"))
    ap.add_argument("--arboles", type=int, default=30)
    ap.add_argument("--profundidad", type=int, default=10)
    ap.add_argument("--aumento", type=int, default=2, help="copias modificadas por ventana real (solo entreno)")
    ap.add_argument("--semilla", type=int, default=7)
    a = ap.parse_args()
    rng = np.random.default_rng(a.semilla)
    rep = []

    def log(*x):
        s = " ".join(str(v) for v in x)
        print(s); rep.append(s)

    sesiones = cargar_sesiones(a.datos)
    if not sesiones:
        raise SystemExit(f"No encontré CSV en {os.path.abspath(a.datos)}")
    log("Sesiones reales:")
    for s, c, tr in sesiones:
        n = sum(len(t) for t in tr)
        log(f"  {s:32s} {c:12s} {n / 200:6.1f} s  ({len(ventanas(tr, HOP_PRUEBA))} ventanas)")
    faltan = [c for c in CLASES if c != "impacto" and c not in {s[1] for s in sesiones}]
    if faltan:
        log("[!] Sin grabaciones para:", faltan)

    # ---- validación: dejar una sesión fuera ----
    log("\n=== Validación dejando una sesión completa fuera ===")
    y_real, y_pred = [], []
    for i, (nombre, clase, tramos) in enumerate(sesiones):
        resto = [s for j, s in enumerate(sesiones) if j != i]
        if clase not in {s[1] for s in resto}:
            log(f"  {nombre}: es la única sesión de '{clase}', no se puede evaluar fuera")
            continue
        Xtr, ytr = armar(resto, HOP_ENTRENO, rng, a.aumento)
        rf = nuevo_rf(a).fit(Xtr, ytr)
        Xte, yte = armar([(nombre, clase, tramos)], HOP_PRUEBA, rng, 0,
                         n_impacto=len(ventanas(tramos, HOP_PRUEBA)) // 2)
        p = rf.predict(Xte)
        reales = yte != "impacto"
        log(f"  {nombre:32s} acierto {np.mean(p[reales] == yte[reales]) * 100:5.1f} %   "
            f"impactos simulados encima detectados {np.mean(p[~reales] == 'impacto') * 100:5.1f} %")
        y_real += list(yte); y_pred += list(p)
    if y_real:
        y_real, y_pred = np.array(y_real), np.array(y_pred)
        log("\n" + classification_report(y_real, y_pred, labels=CLASES, digits=3, zero_division=0))
        log("Matriz de confusión (filas = real, columnas = predicho):", CLASES)
        log(confusion_matrix(y_real, y_pred, labels=CLASES))
        m = y_real != "impacto"
        log(f"\nExactitud en las 4 actividades REALES (sesiones nunca vistas): {np.mean(y_pred[m] == y_real[m]) * 100:.1f} %")
        log(f"Falsas alertas de impacto en actividades reales: {np.mean(y_pred[m] == 'impacto') * 100:.1f} % de las ventanas")

    # ---- segunda prueba: primer 70 % de cada sesión para entrenar, último 30 % para probar ----
    log("\n=== Prueba por tiempo: 70 % inicial de cada sesión entrena, 30 % final prueba ===")
    entreno, prueba = [], []
    for nombre, clase, tramos in sesiones:
        t = np.vstack(tramos)
        corte = int(len(t) * 0.7)
        entreno.append((nombre, clase, [t[:corte]]))
        if len(t) - corte - car.N >= car.N:      # margen de una ventana para que no se solapen
            prueba.append((nombre, clase, [t[corte + car.N:]]))
    Xtr, ytr = armar(entreno, HOP_ENTRENO, rng, a.aumento)
    rf = nuevo_rf(a).fit(Xtr, ytr)
    Xte, yte = armar(prueba, HOP_PRUEBA, rng, 0)
    p = rf.predict(Xte)
    log(classification_report(yte, p, labels=CLASES, digits=3, zero_division=0))
    log("Matriz de confusión:", CLASES)
    log(confusion_matrix(yte, p, labels=CLASES))
    m = yte != "impacto"
    log(f"Exactitud en las 4 actividades reales (minutos finales no vistos): {np.mean(p[m] == yte[m]) * 100:.1f} %")

    # ---- modelo final con todo ----
    X, y = armar(sesiones, HOP_ENTRENO, rng, a.aumento)
    rf = nuevo_rf(a).fit(X, y)
    log(f"\nModelo final: {len(y)} ventanas de entrenamiento",
        dict(zip(*np.unique(y, return_counts=True))))
    log("Características más importantes:")
    for v, k in sorted(zip(rf.feature_importances_, car.NOMBRES), reverse=True)[:10]:
        log(f"  {k:18s} {v:.3f}")
    info = f"Entrenado con {len(sesiones)} sesiones reales + impactos simulados"
    n_nodos, tam = exportar_c(rf, SALIDA_H, info)
    joblib.dump({"modelo": rf, "clases": CLASES, "nombres": car.NOMBRES}, os.path.join(AQUI, "modelo_rf.joblib"))
    log(f"Exportado {os.path.normpath(SALIDA_H)}: {a.arboles} árboles, {n_nodos} nodos, ~{tam / 1024:.1f} KB")
    with open(os.path.join(AQUI, "reporte_entrenamiento.txt"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(rep))


if __name__ == "__main__":
    main()
