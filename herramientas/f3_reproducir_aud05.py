# -*- coding: utf-8 -*-
"""Fase 3 — Reproduce un vídeo grabado a través del ciclo de AUD-05, sin MAVLink.

Pasa cada fotograma por ejecutar_ciclo_control_integrado() con un vehículo simulado:
nunca conecta con el dron ni con el SITL y no transmite nada. Sirve para:
  - P2 (D-4): comprobar que AUD-05 obtiene la misma medida que procesar_offline.py
    (--comparar registro.csv);
  - P4 (D-1): contar los cortes de control con el modo GUIDED simulado (--modo GUIDED).

Tiempos: i/--fps (por defecto 30, como los procesados de la Fase 2) o los de captura
del CSV de f2_grabar.py (--tiempos-csv). Resultado: resumen por consola y, con --salida,
un CSV por fotograma. Los datos de resultados/ no se suben al repositorio.

Uso:
  python herramientas/f3_reproducir_aud05.py VIDEO [--fps 30 | --tiempos-csv CSV]
         [--modo ALT_HOLD|GUIDED] [--comparar registro.csv] [--salida CSV]
"""
import argparse
import csv
import importlib.util
import sys
from collections import Counter
from pathlib import Path

import cv2

RAIZ = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RAIZ))
import percepcion as pc  # noqa: E402


def cargar_aud05():
    ruta = RAIZ / "AUD-05_v5.22_vision_externa_candidata.py"
    spec = importlib.util.spec_from_file_location("aud05", ruta)
    modulo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(modulo)
    return modulo


def leer_tiempos(ruta_csv):
    with open(ruta_csv, newline="", encoding="utf-8") as f:
        return [float(fila["t_s"]) for fila in csv.DictReader(f) if fila.get("ret", "1") == "1"]


def leer_registro(ruta_csv):
    with open(ruta_csv, newline="", encoding="utf-8") as f:
        return {int(fila["frame"]): fila for fila in csv.DictReader(f)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("video")
    grupo = ap.add_mutually_exclusive_group()
    grupo.add_argument("--fps", type=float, default=30.0)
    grupo.add_argument("--tiempos-csv")
    ap.add_argument("--modo", choices=("ALT_HOLD", "GUIDED"), default="ALT_HOLD",
                    help="GUIDED: selección observada y disponibilidad simuladas; tras cada "
                         "EMERGENCIA el 'piloto' pasa un fotograma a ALT_HOLD y vuelve a GUIDED")
    ap.add_argument("--comparar", help="registro.csv de procesar_offline.py del mismo vídeo")
    ap.add_argument("--salida", help="CSV por fotograma (no lo guarde dentro del repositorio)")
    a = ap.parse_args()

    aud = cargar_aud05()
    cal, motivo_cal = aud.cargar_calibracion_optica()
    if cal is None:
        sys.exit(f"Sin calibración: {motivo_cal}")
    procesador = pc.ProcesadorVision(cal, aud.LADO_REAL_CM, aud.ID_ARUCO_OBJETIVO)
    fsm = aud.FSM_Seguridad()
    tiempos = leer_tiempos(a.tiempos_csv) if a.tiempos_csv else None
    registro = leer_registro(a.comparar) if a.comparar else None
    ordenes = []

    cap = cv2.VideoCapture(a.video)
    if not cap.isOpened():
        sys.exit(f"No se puede abrir {a.video}")

    filas, causas = [], Counter()
    difs_z, difs_est, discrepancias_valida = [], [], 0
    modo_anterior = "ALT_HOLD"
    t_prev = None
    i = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if tiempos is not None:
            if i >= len(tiempos):
                break
            t = tiempos[i]
        else:
            t = i / a.fps
        dt = (1.0 / 30.0) if t_prev is None else (t - t_prev)
        t_prev = t

        modo = a.modo
        if a.modo == "GUIDED" and fsm.en_emergencia_latched:
            modo = "ALT_HOLD"  # reconocimiento del piloto (A-10), un fotograma
        r = aud.ejecutar_ciclo_control_integrado(
            fsm=fsm, procesador=procesador, frame=frame, modo_pixhawk=modo,
            modo_anterior=modo_anterior, t_actual=t, calibracion_autorizada_ok=True,
            dt_medidas_in=dt, transmisor_mavlink=lambda veh, vx, vy, vz: ordenes.append(vx),
            vehiculo_ref=None, navegacion_ekf_valida=(modo == "GUIDED"))
        if r["transicion"].endswith("->EMERGENCIA"):
            causas[fsm.causa_emergencia] += 1
        modo_anterior = modo

        if registro is not None and i in registro:
            ref = registro[i]
            valida_ref = ref["valida"] == "1"
            if valida_ref != (r["z_candidata"] is not None):
                discrepancias_valida += 1
            elif valida_ref:
                difs_z.append(abs(r["z_candidata"] - float(ref["z_cm"])))
            if ref["z_est_cm"] and r["z_estimada"] is not None:
                difs_est.append(abs(r["z_estimada"] - float(ref["z_est_cm"])))

        filas.append([i, f"{t:.6f}", modo, r["estado_final"].name, r["transicion"],
                      "" if r["z_candidata"] is None else f"{r['z_candidata']:.4f}",
                      "" if r["z_estimada"] is None else f"{r['z_estimada']:.4f}",
                      "" if r["orden_mavlink"] is None else f"{r['orden_mavlink']:+.3f}",
                      r["motivo_rechazo"], fsm.causa_emergencia or ""])
        i += 1
    cap.release()

    n_validos = sum(1 for f in filas if f[5])
    duracion = filas[-1][1] if filas else "0"
    print(f"Vídeo: {Path(a.video).name} | fotogramas: {len(filas)} | duración: {float(duracion):.2f} s | "
          f"válidos: {n_validos} ({100.0 * n_validos / max(1, len(filas)):.1f} %) | modo: {a.modo} | "
          f"tiempos: {'CSV de captura' if tiempos else f'{a.fps:g} FPS nominales'} | {motivo_cal}")
    estados = Counter(f[3] for f in filas)
    print("Estados:", dict(estados))
    print(f"Enclavamientos (EMERGENCIA): {sum(causas.values())}", dict(causas))
    if a.modo == "GUIDED":
        print(f"Órdenes simuladas (no transmitidas): {len(ordenes)}")
    if registro is not None:
        print(f"Comparación con {Path(a.comparar).name}: discrepancias de validez = {discrepancias_valida}; "
              f"|ΔZ| máx = {max(difs_z, default=0.0):.6f} cm ({len(difs_z)} medidas); "
              f"|ΔZ_est| máx = {max(difs_est, default=0.0):.6f} cm ({len(difs_est)} estimaciones)")
    if a.salida:
        with open(a.salida, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["frame", "t_s", "modo", "estado", "transicion", "z_cm", "z_est_cm",
                        "orden_m_s", "motivo", "causa_emergencia"])
            w.writerows(filas)
        print(f"CSV: {a.salida}")


if __name__ == "__main__":
    main()
