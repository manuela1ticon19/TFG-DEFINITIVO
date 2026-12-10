# -*- coding: utf-8 -*-
"""Fase 5 — Comparación de leyes de control P / PI / PD / PID sobre el mismo modelo dinámico (SITL).

AUD-05 NO se modifica. Este módulo define:
  1. LeyControl: la ley que f4_aud05_sitl.py --ley sustituye SOLO dentro del proceso del SITL.
     Mantiene lo que hace AUD-05 alrededor de la ley: solo actúa en CONTROL_ACTIVO con medida
     válida, satura a ±MAX_VELOCIDAD (0,30 m/s) y ordena 0 en los huecos (D-1).
       u = Kp·e + I + Kd·de/dt,  e = z − 80 cm (positivo = lejos de la pared → avanzar).
       - I: integral de Ki·e·dt con Δt real y anti-windup (integración condicional: no integra si
         la salida está saturada en el sentido del error; |I| ≤ I_MAX).
       - de/dt = dz/dt = velocidad del filtro de Kalman de percepcion.py (derivada filtrada, no la
         diferencia de dos medidas con ruido).
  2. Modelo del SITL identificado con los vuelos de la Fase 4 (registro de AUD-05):
       orden v_c → retardo d → primer orden τ → velocidad real v → dz/dt = −100·v (cm/s).
       Intento 12 (14:18:46): d = 0,45 s, τ = 0,20 s (RMS 1,25 cm, 29 s).
       4.1c-5     (17:06:40): d = 0,20 s, τ = 0,45 s (RMS 1,74 cm, 25 s).
     Los dos modelos (A y B) se usan a la vez para que el ajuste no dependa de uno solo.
  3. ajustar: busca, con el MISMO criterio para todas las leyes, la mejor ganancia de cada una:
       mínimo IAE (∫|e|dt, 30 s desde 122 cm) en el peor de los dos modelos,
       con distancia mínima ≥ 75 cm (sobrepaso ≤ 5 cm) en ambos y medida con ruido σ 0,3 cm.
  4. analizar: métricas de los vuelos SITL a partir de los CSV de f4_aud05_sitl.py --ley.

Uso:
  python herramientas/f5_leyes_control.py ajustar
  python herramientas/f5_leyes_control.py analizar resultados/fase5/leyes_*.csv
  python herramientas/f5_leyes_control.py --prueba          (comprobaciones de la ley, sin SITL)
"""
import csv
import math
import sys

import numpy as np

OBJETIVO_CM = 80.0
MAX_VELOCIDAD = 0.30      # m/s, igual que AUD-05 (MAX_VELOCIDAD)
I_MAX = 0.10              # m/s, tope de la acción integral
DT_MAX = 0.2              # s, Δt máximo admitido para integrar (pausas del bucle)

# Ganancias de cada ley. P = AUD-05 (Kp_z 0,008, sin cambios). PI/PD/PID: resultado de «ajustar»
# del 10/12/2026 con el criterio común (AUDITORIA_05 §5.10). Unidades: kp (m/s)/cm,
# ki (m/s)/(cm·s), kd (m/s)/(cm/s).
GANANCIAS = {
    "P":   {"kp": 0.008, "ki": 0.0,    "kd": 0.0},
    "PI":  {"kp": 0.008, "ki": 0.0001, "kd": 0.0},
    "PD":  {"kp": 0.011, "ki": 0.0,    "kd": 0.0025},
    "PID": {"kp": 0.014, "ki": 0.0002, "kd": 0.004},
}


class LeyControl:
    """Ley de control longitudinal con Δt real, anti-windup y derivada filtrada."""

    def __init__(self, nombre, kp, ki=0.0, kd=0.0, vmax=MAX_VELOCIDAD, i_max=I_MAX):
        self.nombre, self.kp, self.ki, self.kd = nombre, kp, ki, kd
        self.vmax, self.i_max = vmax, i_max
        self.reiniciar()

    def reiniciar(self):
        self.integral = 0.0
        self.t_prev = None

    def calcular(self, z_cm, v_cm_s, t):
        """Devuelve (u_saturada, términos) con u en m/s. v_cm_s = dz/dt del filtro (None → 0)."""
        e = z_cm - OBJETIVO_CM
        dedt = 0.0 if v_cm_s is None else v_cm_s
        termino_p = self.kp * e
        termino_d = self.kd * dedt
        if self.ki > 0.0 and self.t_prev is not None:
            dt = t - self.t_prev
            if 0.0 < dt <= DT_MAX:
                u_previa = termino_p + self.integral + termino_d
                saturada_mismo_sentido = abs(u_previa) >= self.vmax and math.copysign(1, u_previa) == math.copysign(1, e)
                if not saturada_mismo_sentido:
                    self.integral += self.ki * e * dt
                    self.integral = max(min(self.integral, self.i_max), -self.i_max)
        self.t_prev = t
        u = termino_p + self.integral + termino_d
        u_sat = max(min(u, self.vmax), -self.vmax)
        return u_sat, {"e": e, "p": termino_p, "i": self.integral, "d": termino_d, "u": u}

    def congelar(self, t):
        """Hueco de visión (orden 0 en AUD-05): no se integra y el próximo Δt no cuenta el hueco."""
        self.t_prev = None


# ---------------------------------------------------------------- modelo del SITL
MODELOS = {"A": (0.45, 0.20), "B": (0.20, 0.45)}     # (retardo s, τ s), identificados [SITL]


def simular(ley, retardo, tau, z0=122.0, duracion=30.0, ruido_cm=0.3, semilla=1, fps=15.0):
    """Lazo cerrado en el modelo. Devuelve t, z real (cm), u (m/s). AUD-05 funciona a ~15 Hz [SITL]."""
    rng = np.random.default_rng(semilla)
    dt = 0.005
    n = int(duracion / dt)
    paso_ctrl = max(1, int(round(1.0 / fps / dt)))
    cola = [0.0] * max(1, int(round(retardo / dt)))
    v = 0.0
    z = z0
    u = 0.0
    z_f, v_f = z0, 0.0          # filtro sencillo que imita al Kalman de percepcion.py
    ley.reiniciar()
    ts, zs, us = [], [], []
    for k in range(n):
        t = k * dt
        if k % paso_ctrl == 0:
            medida = z + rng.normal(0.0, ruido_cm)
            alfa = min(1.0, paso_ctrl * dt / 0.10)
            z_prev = z_f
            z_f += alfa * (medida - z_f)
            v_f += min(1.0, paso_ctrl * dt / 0.15) * ((z_f - z_prev) / (paso_ctrl * dt) - v_f)
            u, _ = ley.calcular(z_f, v_f, t)
        cola.append(u)
        v_c = cola.pop(0)
        v += (v_c - v) * dt / tau
        z -= 100.0 * v * dt
        ts.append(t); zs.append(z); us.append(u)
    return np.array(ts), np.array(zs), np.array(us)


def metricas(t, z, u, t_regimen=10.0):
    e = z - OBJETIVO_CM
    dentro = np.where(np.abs(e) <= 5.0)[0]
    t80 = t[dentro[0]] - t[0] if len(dentro) else float("nan")
    r = t >= t[0] + t_regimen
    du = np.diff(u[r]) if r.sum() > 2 else np.array([0.0])
    return {
        "t_80pm5_s": t80,
        "z_min_cm": float(np.min(z)),
        "sobrepaso_cm": float(max(0.0, OBJETIVO_CM - np.min(z))),
        "iae_cm_s": float(np.trapz(np.abs(e), t)),
        "media_regimen_cm": float(np.mean(z[r])) if r.any() else float("nan"),
        "desv_regimen_cm": float(np.std(z[r])) if r.any() else float("nan"),
        "rango_regimen_cm": float(np.ptp(z[r])) if r.any() else float("nan"),
        "actividad_orden_m_s": float(np.std(du)),
        "saturado_pct": float(100.0 * np.mean(np.abs(u) >= MAX_VELOCIDAD - 1e-9)),
    }


def evaluar(nombre, kp, ki, kd):
    """Peor caso de los dos modelos: (IAE, z_min, métricas por modelo)."""
    res = {}
    for m, (d, tau) in MODELOS.items():
        t, z, u = simular(LeyControl(nombre, kp, ki, kd), d, tau)
        res[m] = metricas(t, z, u)
    iae = max(r["iae_cm_s"] for r in res.values())
    zmin = min(r["z_min_cm"] for r in res.values())
    return iae, zmin, res


def ajustar():
    rejillas = {
        "P":   [(kp, 0.0, 0.0) for kp in np.arange(0.004, 0.0201, 0.0005)],
        "PI":  [(kp, ki, 0.0) for kp in np.arange(0.004, 0.0161, 0.001) for ki in (0.0001, 0.0002, 0.0005, 0.001, 0.002, 0.004)],
        "PD":  [(kp, 0.0, kd) for kp in np.arange(0.004, 0.0201, 0.001) for kd in np.arange(0.0005, 0.01001, 0.0005)],
        "PID": [(kp, ki, kd) for kp in np.arange(0.006, 0.0201, 0.002) for ki in (0.0002, 0.0005, 0.001, 0.002)
                for kd in np.arange(0.001, 0.01001, 0.001)],
    }
    print("Criterio: mínimo IAE (peor de los modelos A y B) con distancia mínima ≥ 75 cm en ambos.")
    print(f"Modelos: {MODELOS} (retardo, τ). Ruido de medida σ 0,3 cm, 15 Hz, saturación ±0,30 m/s.\n")
    mejores = {}
    for nombre, rejilla in rejillas.items():
        mejor = None
        for kp, ki, kd in rejilla:
            iae, zmin, res = evaluar(nombre, kp, ki, kd)
            if zmin >= 75.0 and (mejor is None or iae < mejor[0]):
                mejor = (iae, kp, ki, kd, res)
        mejores[nombre] = mejor
        if mejor is None:
            print(f"{nombre}: ninguna combinación cumple la distancia mínima")
            continue
        iae, kp, ki, kd, res = mejor
        print(f"{nombre:3s}  Kp {kp:.4f}  Ki {ki:.4f}  Kd {kd:.4f}  →  IAE {iae:6.1f} cm·s")
        for m, r in res.items():
            print(f"      modelo {m}: t(80±5) {r['t_80pm5_s']:4.1f} s  z_min {r['z_min_cm']:5.1f} cm  "
                  f"régimen {r['media_regimen_cm']:5.1f} ± {r['desv_regimen_cm']:.2f} cm  "
                  f"actividad {r['actividad_orden_m_s']:.4f} m/s  saturado {r['saturado_pct']:4.1f} %")
    iae, zmin, res = evaluar("P", 0.008, 0.0, 0.0)
    print(f"\nReferencia AUD-05 (P, Kp 0,008): IAE {iae:.1f} cm·s, z_min {zmin:.1f} cm")
    return mejores


# ---------------------------------------------------------------- análisis de vuelos SITL
def analizar(rutas):
    filas = []
    for ruta in rutas:
        with open(ruta, encoding="utf-8") as f:
            datos = [r for r in csv.DictReader(f) if r["estado"] == "CONTROL_ACTIVO"]
        if len(datos) < 10:
            print(f"{ruta}: sin tramo suficiente en CONTROL_ACTIVO")
            continue
        t = np.array([float(r["t_s"]) for r in datos])
        corte = np.where(np.diff(t) > 1.0)[0]           # primer tramo continuo
        n = corte[0] + 1 if len(corte) else len(t)
        datos, t = datos[:n], t[:n]
        z = np.array([float(r["dist_real_cm"]) if r["dist_real_cm"] else np.nan for r in datos])
        u = np.array([float(r["orden_m_s"]) if r["orden_m_s"] else 0.0 for r in datos])
        ok = ~np.isnan(z)
        m = metricas(t[ok], z[ok], u[ok])
        m.update({"archivo": ruta.split("/")[-1].split("\\")[-1], "ley": datos[0]["ley"],
                  "duracion_s": float(t[-1] - t[0])})
        filas.append(m)
    print(f"{'archivo':38s} {'ley':4s} {'dur':>5s} {'t80±5':>6s} {'z_min':>6s} {'sobrep':>6s} "
          f"{'media':>6s} {'desv':>5s} {'rango':>6s} {'activ':>7s} {'sat%':>5s}")
    for m in filas:
        print(f"{m['archivo']:38s} {m['ley']:4s} {m['duracion_s']:5.1f} {m['t_80pm5_s']:6.1f} {m['z_min_cm']:6.1f} "
              f"{m['sobrepaso_cm']:6.1f} {m['media_regimen_cm']:6.1f} {m['desv_regimen_cm']:5.2f} "
              f"{m['rango_regimen_cm']:6.1f} {m['actividad_orden_m_s']:7.4f} {m['saturado_pct']:5.1f}")
    return filas


# ---------------------------------------------------------------- comprobaciones sin SITL
def prueba():
    fallos = 0

    def comprobar(cond, texto):
        nonlocal fallos
        print(("OK    " if cond else "FALLO ") + texto)
        fallos += 0 if cond else 1

    p = LeyControl("P", 0.008)
    u, _ = p.calcular(100.0, 0.0, 0.0)
    comprobar(abs(u - 0.16) < 1e-9, "P: 100 cm → +0,16 m/s (igual que AUD-05, F1-DIST)")
    u, _ = p.calcular(200.0, 0.0, 0.1)
    comprobar(abs(u - 0.30) < 1e-9, "P: saturación a +0,30 m/s")
    u, _ = p.calcular(65.0, 0.0, 0.2)
    comprobar(abs(u + 0.12) < 1e-9, "P: 65 cm → −0,12 m/s")

    pi = LeyControl("PI", 0.008, ki=0.001)
    pi.calcular(90.0, 0.0, 0.0)
    _, tr = pi.calcular(90.0, 0.0, 0.1)
    comprobar(abs(tr["i"] - 0.001 * 10.0 * 0.1) < 1e-12, "PI: integra Ki·e·Δt con Δt real (0,1 s)")
    pi2 = LeyControl("PI", 0.008, ki=0.001)
    pi2.calcular(200.0, 0.0, 0.0)
    _, tr = pi2.calcular(200.0, 0.0, 0.1)
    comprobar(tr["i"] == 0.0, "PI: anti-windup, no integra saturado en el sentido del error")
    pi3 = LeyControl("PI", 0.008, ki=1.0)
    pi3.calcular(85.0, 0.0, 0.0)
    pi3.calcular(85.0, 0.0, 0.1)
    comprobar(abs(pi3.integral) <= I_MAX + 1e-12, "PI: |I| ≤ I_MAX")
    pi4 = LeyControl("PI", 0.008, ki=0.001)
    pi4.calcular(90.0, 0.0, 0.0)
    _, tr = pi4.calcular(90.0, 0.0, 5.0)
    comprobar(tr["i"] == 0.0, "PI: no integra un Δt mayor que DT_MAX (pausa o hueco)")
    pi4.congelar(5.1)
    _, tr = pi4.calcular(90.0, 0.0, 5.2)
    comprobar(tr["i"] == 0.0, "PI: tras un hueco, el primer Δt no cuenta")

    pd = LeyControl("PD", 0.008, kd=0.004)
    u, tr = pd.calcular(100.0, -20.0, 0.0)
    comprobar(abs(tr["d"] + 0.08) < 1e-12 and abs(u - 0.08) < 1e-12,
              "PD: acercándose a 20 cm/s frena (d = −0,08 m/s)")
    u, _ = pd.calcular(100.0, None, 0.1)
    comprobar(abs(u - 0.16) < 1e-12, "PD: sin estimación de velocidad, d = 0")

    t, z, u = simular(LeyControl("P", 0.008), *MODELOS["A"])
    mt = metricas(t, z, u)
    comprobar(abs(mt["media_regimen_cm"] - 80.0) < 1.0, f"Modelo A con P: régimen {mt['media_regimen_cm']:.1f} cm ≈ 80")
    print(f"\n{fallos} fallos")
    return fallos


if __name__ == "__main__":
    if "--prueba" in sys.argv:
        sys.exit(1 if prueba() else 0)
    if len(sys.argv) >= 2 and sys.argv[1] == "ajustar":
        ajustar()
    elif len(sys.argv) >= 3 and sys.argv[1] == "analizar":
        analizar(sys.argv[2:])
    else:
        print(__doc__)
