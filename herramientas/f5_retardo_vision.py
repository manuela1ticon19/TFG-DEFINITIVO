"""Fase 5 — Retardo y ruido de la visión externa medidos en la placa (sesión en casa, sin hélices).

Lee un .BIN de la Pixhawk grabado con LOG_DISARMED = 1 mientras AUD-05 (o f4_banco_vision.py)
publica la pose y el dron se gira a mano delante del marcador:

  - Retardo: compara la guiñada (o el cabeceo) que llega de la visión (VISP.Y / VISP.P, con la hora
    de llegada a la placa) con el ángulo integrado del giróscopo (IMU.GyrZ / IMU.GyrY), que no tiene
    retardo apreciable. El desfase de máxima correlación es el retardo total de la cadena de visión
    (cámara → vídeo analógico → capturadora → AUD-05 → enlace → placa): lo que debe valer VISO_DELAY_MS.
  - Ruido: desviación típica de la velocidad que llega de la visión (VISV) en los tramos quietos y
    de su parte rápida (VISV menos su media móvil de 0,5 s) en toda la sesión. Es lo que debe declarar
    VISO_VEL_M_NSE. Sin motores no hay vibraciones: es el ruido mínimo esperable en vuelo.

Uso:
  python herramientas/f5_retardo_vision.py <archivo.BIN> [--eje guinada|cabeceo] [--desde S] [--hasta S]
  (--desde/--hasta: tiempo de la placa en s, para limitar el análisis al tramo de giros)
"""
import argparse
import math
import sys

import numpy as np
from pymavlink import mavutil

FS = 200.0                 # Hz de remuestreo
MAX_RETARDO_S = 0.8
VENTANA_QUIETO_S = 1.0
UMBRAL_QUIETO_RAD_S = 0.02  # giro máximo para considerar el dron quieto


def leer(ruta):
    m = mavutil.mavlink_connection(ruta)
    imu, visp, visv, parm = [], [], [], {}
    while True:
        x = m.recv_match(type=["IMU", "VISP", "VISV", "PARM"])
        if x is None:
            break
        t = x.get_type()
        if t == "IMU" and getattr(x, "I", 0) == 0:
            imu.append((x.TimeUS / 1e6, x.GyrX, x.GyrY, x.GyrZ))
        elif t == "VISP":
            visp.append((x.TimeUS / 1e6, x.PX, x.PY, x.PZ, x.R, x.P, x.Y))
        elif t == "VISV":
            visv.append((x.TimeUS / 1e6, x.VX, x.VY, x.VZ))
        elif t == "PARM":
            parm[x.Name] = x.Value
    return np.array(imu), np.array(visp), np.array(visv), parm


def recortar(a, desde, hasta):
    if len(a) == 0:
        return a
    ok = np.ones(len(a), bool)
    if desde is not None:
        ok &= a[:, 0] >= desde
    if hasta is not None:
        ok &= a[:, 0] <= hasta
    return a[ok]


def retardo(imu, visp, eje):
    col_gyr, col_vis = (3, 6) if eje == "guinada" else (2, 5)
    t0, t1 = max(imu[0, 0], visp[0, 0]), min(imu[-1, 0], visp[-1, 0])
    t = np.arange(t0, t1, 1 / FS)
    # Ángulo del giróscopo: integral de la velocidad angular (deriva lenta, se quita con el detrend).
    # Trapecios: con la suma por la derecha el ángulo saldría adelantado medio periodo (20 ms a 25 Hz).
    ang_imu = np.concatenate([[0.0], np.cumsum(np.diff(imu[:, 0]) * 0.5 * (imu[1:, col_gyr] + imu[:-1, col_gyr]))])
    g = np.interp(t, imu[:, 0], ang_imu)
    v = np.interp(t, visp[:, 0], np.radians(np.unwrap(visp[:, col_vis], period=360.0)))
    # Quitar tendencia lineal (deriva del giróscopo y sesgo de la visión).
    g = g - np.polyval(np.polyfit(t, g, 1), t)
    v = v - np.polyval(np.polyfit(t, v, 1), t)
    n = int(MAX_RETARDO_S * FS)
    mejores = []
    for k in range(0, n + 1):    # la visión llega DESPUÉS: v(t) ≈ g(t − k/FS)
        a, b = g[: len(g) - k], v[k:]
        mejores.append(np.corrcoef(a, b)[0, 1])
    mejores = np.array(mejores)
    k = int(np.argmax(np.abs(mejores)))
    # Refinado parabólico alrededor del máximo.
    if 0 < k < n:
        y0, y1, y2 = np.abs(mejores[k - 1 : k + 2])
        den = y0 - 2 * y1 + y2
        k_fino = k + (0.5 * (y0 - y2) / den if den != 0 else 0.0)
    else:
        k_fino = float(k)
    amplitud = np.degrees(np.std(g))
    return k_fino / FS, mejores[k], amplitud, t1 - t0


def ruido(imu, visv):
    if len(visv) < 20:
        return None
    t = visv[:, 0]
    # Tramos quietos: giro total < umbral durante la ventana.
    giro = np.linalg.norm(imu[:, 1:4], axis=1)
    quieto = np.array([
        np.all(giro[(imu[:, 0] >= ti - VENTANA_QUIETO_S / 2) & (imu[:, 0] <= ti + VENTANA_QUIETO_S / 2)] < UMBRAL_QUIETO_RAD_S)
        for ti in t
    ])
    res = {"n": len(visv), "n_quieto": int(quieto.sum())}
    if quieto.sum() >= 20:
        res["std_quieto"] = visv[quieto, 1:4].std(0)
    # Parte rápida en toda la sesión: VISV menos su media móvil de 0,5 s.
    dt = np.median(np.diff(t))
    w = max(3, int(round(0.5 / dt)))
    suave = np.array([np.convolve(visv[:, c], np.ones(w) / w, mode="same") for c in (1, 2, 3)]).T
    res["std_rapida"] = (visv[w:-w, 1:4] - suave[w:-w]).std(0)
    res["p99"] = np.percentile(np.abs(visv[:, 1:4]), 99, axis=0)
    res["hz"] = 1 / dt
    return res


def prueba():
    """Autoprueba con datos sintéticos: giros a mano (~0,7 Hz, ±15°) y retardo conocido."""
    rng = np.random.default_rng(1)
    fallos = 0
    for retardo_real in (0.08, 0.15, 0.30):
        t_imu = np.arange(0, 60, 1 / 25)
        ang = np.radians(15) * np.sin(2 * np.pi * 0.7 * t_imu) * (0.6 + 0.4 * np.sin(2 * np.pi * 0.05 * t_imu))
        gz = np.gradient(ang, t_imu) + 0.01 + rng.normal(0, 0.005, len(t_imu))   # sesgo + ruido
        imu = np.column_stack([t_imu, 0 * t_imu, 0 * t_imu, gz])
        t_vis = np.arange(0.5, 60, 1 / 15) + rng.uniform(-0.01, 0.01, len(np.arange(0.5, 60, 1 / 15)))
        yaw = np.degrees(np.interp(t_vis - retardo_real, t_imu, ang)) + 180 + rng.normal(0, 0.3, len(t_vis))
        visp = np.column_stack([t_vis] + [0 * t_vis] * 5 + [yaw])
        r, c, _, _ = retardo(imu, visp, "guinada")
        ok = abs(r - retardo_real) <= 0.02 and c > 0.9
        fallos += not ok
        print(f"  retardo real {retardo_real * 1000:.0f} ms -> estimado {r * 1000:.0f} ms (corr {c:.3f}) {'OK' if ok else 'FALLO'}")
    print("Autoprueba:", "OK" if fallos == 0 else f"{fallos} FALLOS")
    return fallos


def main():
    if "--prueba" in sys.argv:
        sys.exit(prueba())
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bin")
    ap.add_argument("--eje", choices=["guinada", "cabeceo"], default="guinada")
    ap.add_argument("--desde", type=float)
    ap.add_argument("--hasta", type=float)
    a = ap.parse_args()

    imu, visp, visv, parm = leer(a.bin)
    print(f"Archivo: {a.bin}")
    print(f"  IMU: {len(imu)} muestras | VISP: {len(visp)} | VISV: {len(visv)}")
    for p in ("VISO_DELAY_MS", "VISO_VEL_M_NSE", "LOG_DISARMED"):
        if p in parm:
            print(f"  {p} = {parm[p]:g}")
    if len(imu) < 100 or len(visp) < 50:
        sys.exit("Faltan datos: ¿LOG_DISARMED = 1 y AUD-05 publicando durante la grabación?")
    imu, visp, visv = (recortar(x, a.desde, a.hasta) for x in (imu, visp, visv))
    hz_imu = 1 / np.median(np.diff(imu[:, 0]))
    hz_vis = 1 / np.median(np.diff(visp[:, 0]))
    print(f"  Tramo: {visp[0, 0]:.1f}–{visp[-1, 0]:.1f} s | IMU {hz_imu:.0f} Hz | VISP {hz_vis:.1f} Hz")

    r, c, amp, dur = retardo(imu, visp, a.eje)
    print(f"\nRetardo de la visión ({a.eje}): {r * 1000:.0f} ms  (correlación {c:+.3f}, amplitud del giro {amp:.1f}°, {dur:.0f} s)")
    if abs(c) < 0.9:
        print("  AVISO: correlación < 0,9: resultado poco fiable (giros pequeños, marcador perdido o eje equivocado).")
    if c < 0:
        print("  AVISO: correlación negativa: la visión gira al revés que el giróscopo: revisar el eje.")

    s = ruido(imu, visv)
    if s:
        print(f"\nVelocidad de la visión (VISV, {s['hz']:.1f} Hz, N/E/D en m/s):")
        if "std_quieto" in s:
            print(f"  Quieto ({s['n_quieto']} muestras): desviación {np.round(s['std_quieto'], 3)}")
        else:
            print("  Sin tramos quietos suficientes.")
        print(f"  Parte rápida (toda la sesión): desviación {np.round(s['std_rapida'], 3)}")
        print(f"  |V| percentil 99: {np.round(s['p99'], 2)}")


if __name__ == "__main__":
    main()
