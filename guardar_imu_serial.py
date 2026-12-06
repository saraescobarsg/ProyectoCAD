#!/usr/bin/env python3
"""Guarda en CSV las filas DATA emitidas por captura_imu_serial.ino."""
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("Falta pyserial. Instala con: python -m pip install pyserial")
    raise SystemExit(1)

ACTIVIDADES = {
    "1": "descanso",
    "2": "caminata",
    "3": "martillando",
    "4": "taladrando",
}
COLUMNAS = ["actividad", "muestra", "t_us", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps"]
BAUDRATE = 460800


def elegir_puerto():
    puertos = list(list_ports.comports())
    if not puertos:
        print("No detecte puertos seriales. Conecta la ESP32 y revisa el cable USB.")
        raise SystemExit(1)
    print("\nPuertos seriales disponibles:")
    for i, p in enumerate(puertos, 1):
        print(f"  {i}. {p.device} - {p.description}")
    while True:
        valor = input("Selecciona el numero del puerto: ").strip()
        if valor.isdigit() and 1 <= int(valor) <= len(puertos):
            return puertos[int(valor) - 1].device
        print("Selecciona uno de los numeros mostrados.")


def main():
    print("\nActividad que vas a registrar:")
    for k, v in ACTIVIDADES.items():
        print(f"  {k}. {v}")
    while True:
        opcion = input("Selecciona 1-4: ").strip()
        if opcion in ACTIVIDADES:
            actividad = ACTIVIDADES[opcion]
            break
        print("Opcion no valida.")

    while True:
        duracion_txt = input("Duracion en segundos [120]: ").strip()
        if not duracion_txt:
            duracion = 120
            break
        try:
            duracion = int(duracion_txt)
            if duracion > 0:
                break
        except ValueError:
            pass
        print("Escribe un numero entero mayor que cero.")

    puerto = elegir_puerto()
    carpeta = Path.home() / "Downloads" / "capturas_serial"
    carpeta.mkdir(parents=True, exist_ok=True)
    sello = datetime.now().strftime("%Y%m%d_%H%M%S")
    ruta = carpeta / f"{actividad}_{sello}.csv"

    print(f"\nAbriendo {puerto} a {BAUDRATE} baudios...")
    print("Cierra el Monitor Serial de Arduino antes de continuar.")
    filas = 0
    errores = 0
    inicio = None

    try:
        with serial.Serial(puerto, BAUDRATE, timeout=1) as ser, ruta.open("w", newline="", encoding="utf-8") as archivo:
            writer = csv.writer(archivo)
            writer.writerow(COLUMNAS)
            print("Puerto abierto. La ESP32 puede reiniciarse al abrir el puerto.")
            print("Deja la IMU quieta durante la calibracion y realiza SOLO la actividad elegida cuando empiecen a llegar muestras.")
            print("Presiona Ctrl+C para terminar antes.\n")

            while True:
                linea = ser.readline().decode("utf-8", errors="replace").strip()
                if not linea or not linea.startswith("DATA,"):
                    continue
                partes = linea.split(",")
                if len(partes) != 9:
                    errores += 1
                    continue
                try:
                    muestra = int(partes[1])
                    t_us = int(partes[2])
                    valores = [float(x) for x in partes[3:9]]
                except ValueError:
                    errores += 1
                    continue

                if inicio is None:
                    inicio = time.monotonic()
                    print("¡Captura iniciada! Recibiendo muestras...")
                writer.writerow([actividad, muestra, t_us, *valores])
                filas += 1

                if filas % 1000 == 0:
                    archivo.flush()
                    transcurrido = time.monotonic() - inicio
                    print(f"Muestras guardadas: {filas} | {transcurrido:.1f} s")

                if time.monotonic() - inicio >= duracion:
                    break

    except KeyboardInterrupt:
        print("\nCaptura detenida por el usuario.")
    except serial.SerialException as exc:
        print(f"\nError del puerto serial: {exc}")
        print("Verifica el puerto, el cable USB y que el Monitor Serial de Arduino este cerrado.")
        raise SystemExit(2)

    print("\nResumen de captura")
    print(f"Actividad: {actividad}")
    print(f"Muestras guardadas: {filas}")
    print(f"Filas invalidas: {errores}")
    print(f"CSV: {ruta}")
    if filas == 0:
        print("No se recibieron muestras DATA. Comprueba que cargaste captura_imu_serial.ino y que el MPU responde.")
    else:
        print(f"Duracion aproximada: {filas / 200:.1f} s a 200 Hz nominales")


if __name__ == "__main__":
    main()
