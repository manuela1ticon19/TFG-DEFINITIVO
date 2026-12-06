# -*- coding: utf-8 -*-
"""Fase 4, 4.1 — AUD-05, sin modificar, en lazo cerrado con el SITL 4.5.7 y la cámara virtual.

La herramienta:
  1. Comprueba por el puerto 5763 que el destino es un SITL (parámetro SIM_SPEEDUP) y
     empieza a recibir la pose real del dron simulado (SIM_STATE).
  2. Sustituye cv2.VideoCapture por la cámara virtual (f4_camara_virtual.py).
  3. Define, SOLO dentro de este proceso, las variables que AUD-05 exige para arrancar:
     confirmaciones (AUD05_*=1), conexión al SITL (tcp:<IP>:5762) y la geometría de la escena
     (rumbo de la pared, offset de la cámara y origen del EKF en el marco de la pared).
  4. Ejecuta AUD05.main(): la ventana de AUD-05 muestra la imagen virtual con su estado.

AUD-05 se comporta como con el dron: no da órdenes fuera de GUIDED, exige que la selección
de GUIDED se observe con el dron armado (A-8) y todas las condiciones de disponibilidad.
La autora pilota con la FS-i6X (Joystick de Mission Planner, puerto 5760).

Uso:  python herramientas/f4_aud05_sitl.py <IP de WSL> [--fallo TIPO:INICIO:DURACION ...]
Teclas en la ventana de AUD-05: q = salir.

4.2 — Inyección de fallos en la IMAGEN (nunca en MAVLink): --fallo TIPO:INICIO:DURACION, con
INICIO en segundos desde que el autopiloto entra en GUIDED (HEARTBEAT del puerto 5763, solo
lectura). Cada fallo se aplica una vez por sesión. Tipos:
  hueco      pared lisa sin marcador (oclusión / marcador perdido; D-1)
  negro      imagen negra (pérdida de vídeo por gris bajo; D-2)
  ruido      ruido gaussiano fuerte, σ 60 (interferencia analógica; D-2 por diferencia)
  congelada  repite el último fotograma anterior al fallo (captura colgada que sigue entregando)
  cerrada    cap.read() devuelve False (fallo de cámara)
  guinada    imagen con la guiñada del dron desviada +15° (valor atípico de pose)
Registro: resultados/fase4/fallos_<fecha>.csv (inicio y fin de cada fallo, hora del PC).
"""
import argparse
import csv
import importlib.util
import ipaddress
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RAIZ))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import percepcion as pc  # noqa: E402
import f4_camara_virtual as cam  # noqa: E402

TIPOS_FALLO = ("hueco", "negro", "ruido", "congelada", "cerrada", "guinada")
MODO_GUIDED = 4


def leer_fallo(texto):
    try:
        tipo, inicio, dur = texto.split(":")
        inicio, dur = float(inicio), float(dur)
    except ValueError:
        raise argparse.ArgumentTypeError(f"«{texto}»: formato TIPO:INICIO:DURACION")
    if tipo not in TIPOS_FALLO or inicio < 0 or dur <= 0:
        raise argparse.ArgumentTypeError(f"«{texto}»: tipo en {TIPOS_FALLO}, inicio ≥ 0, duración > 0")
    return {"tipo": tipo, "inicio": inicio, "dur": dur, "estado": "pendiente"}


class CapturaConFallos:
    """Envuelve CapturaVirtual y altera la imagen según el plan, contando desde la entrada en GUIDED."""

    def __init__(self, base, fuente, rend, plan, ruta_csv):
        self.base, self.fuente, self.rend, self.plan = base, fuente, rend, plan
        self.t_guided = None
        self.ultima_buena = None
        self.rng = np.random.default_rng(42)
        self.csv = open(ruta_csv, "w", newline="", encoding="utf-8")
        self.esc = csv.writer(self.csv)
        self.esc.writerow(["hora_pc", "t_desde_guided_s", "evento", "tipo", "inicio_s", "duracion_s"])

    def __getattr__(self, nombre):
        return getattr(self.base, nombre)

    def _evento(self, t, evento, f):
        self.esc.writerow([time.strftime("%H:%M:%S"), f"{t:.3f}", evento, f["tipo"], f["inicio"], f["dur"]])
        self.csv.flush()
        print(f"[F4-FALLO] {evento} {f['tipo']} (t = {t:.2f} s desde GUIDED)")

    def read(self):
        ok, img = self.base.read()
        ahora = time.perf_counter()
        if self.fuente.modo == MODO_GUIDED:
            if self.t_guided is None:
                self.t_guided = ahora
                print("[F4-FALLO] GUIDED detectado: empieza la cuenta del plan de fallos")
        else:
            self.t_guided = None
        activo = None
        if self.t_guided is not None:
            t = ahora - self.t_guided
            for f in self.plan:
                if f["estado"] == "pendiente" and t >= f["inicio"]:
                    f["estado"], f["t0"] = "activo", ahora
                    self._evento(t, "INICIO", f)
                if f["estado"] == "activo":
                    if ahora - f["t0"] >= f["dur"]:
                        f["estado"] = "hecho"
                        self._evento(t, "FIN", f)
                    elif activo is None:
                        activo = f
        for f in self.plan:                       # si se sale de GUIDED con un fallo activo, se cierra
            if f["estado"] == "activo" and self.t_guided is None:
                f["estado"] = "hecho"
                self._evento(float("nan"), "FIN_FUERA_DE_GUIDED", f)
        if activo is None:
            self.ultima_buena = img
            return ok, img
        tipo = activo["tipo"]
        if tipo == "cerrada":
            return False, None
        if tipo == "hueco":
            return True, np.full_like(img, cam.GRIS_PARED)
        if tipo == "negro":
            return True, np.zeros_like(img)
        if tipo == "ruido":
            r = img.astype(np.float32) + self.rng.normal(0.0, 60.0, img.shape)
            return True, np.clip(r, 0, 255).astype(np.uint8)
        if tipo == "congelada":
            return True, (self.ultima_buena if self.ultima_buena is not None else img).copy()
        pose = self.base.ultima_pose              # guinada
        if pose is None:
            return ok, img
        _, n, e, d, roll, pitch, yaw = pose
        return True, self.rend.render(n, e, d, roll, pitch, yaw + math.radians(15.0))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ip", help="IP de WSL que imprime f3_sitl_wsl.sh")
    ap.add_argument("--fps", type=float, default=30.0)
    # 1 nivel de gris por defecto, como el ruido de la cámara real: sin él, con el dron quieto,
    # la imagen virtual podría repetirse exacta y AUD-05 la tomaría por congelada (iguales_max=3).
    ap.add_argument("--ruido", type=float, default=1.0, help="ruido gaussiano de la imagen (niveles de gris)")
    ap.add_argument("--fallo", type=leer_fallo, action="append", default=[],
                    help="TIPO:INICIO:DURACION (s desde la entrada en GUIDED); se puede repetir")
    a = ap.parse_args()
    ip = ipaddress.ip_address(a.ip)
    if not (ip.is_private or ip.is_loopback):
        sys.exit("Solo se admite la IP privada del SITL en WSL (o 127.0.0.1).")

    print(f"[F4] Comprobando el SITL en {a.ip}:5763 ...")
    fuente = cam.FuenteVerdad(f"tcp:{a.ip}:5763")        # aborta si no es un SITL
    print("[F4] SITL confirmado (SIM_SPEEDUP). Pose real por SIM_STATE.")
    cal = pc.cargar_calibracion(RAIZ / "calibracion_runcam.npz")
    rend = cam.Renderizador(cal, ruido=a.ruido)
    if a.fallo:
        a.fallo.sort(key=lambda f: f["inicio"])
        dir_res = RAIZ / "resultados" / "fase4"
        dir_res.mkdir(parents=True, exist_ok=True)
        ruta_csv = dir_res / f"fallos_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        print("[F4-FALLO] Plan: " + ", ".join(f"{f['tipo']} a {f['inicio']:g} s durante {f['dur']:g} s"
                                              for f in a.fallo) + f"  → {ruta_csv.name}")
        cv2.VideoCapture = lambda *args, **kw: CapturaConFallos(
            cam.CapturaVirtual(fuente, rend, a.fps), fuente, rend, a.fallo, ruta_csv)
    else:
        cv2.VideoCapture = lambda *args, **kw: cam.CapturaVirtual(fuente, rend, a.fps)

    entorno = {
        # Confirmaciones que AUD-05 exige: aquí las acredita el SITL configurado con
        # f4_sitl_vision.parm. NUNCA se definen para el dron real desde esta herramienta.
        "AUD05_HABILITAR_VUELO_AUTONOMO": "1",
        "AUD05_MAVLINK_CONFIG_VALIDADA": "1",
        "AUD05_VISION_EKF_VALIDADA": "1",
        "AUD05_MARCO_NED_VALIDADO": "1",
        "AUD05_EXTRINSECOS_CAMARA_VALIDADOS": "1",
        "AUD05_EKF_FUSION_CONFIRMADA": "1",
        "AUD05_CONEXION": f"tcp:{a.ip}:5762",
        # Geometría de la escena virtual (f4_camara_virtual.py), en el marco de la pared de
        # AUD-05: +X de la pared hacia el dron = sur (180°); origen del EKF = despegue.
        "AUD05_RUMBO_NORMAL_PARED_DEG": "180",
        "AUD05_CAMARA_OFFSET_X_M": str(cam.OFFSET_CAMARA[0]),
        "AUD05_CAMARA_OFFSET_Y_M": str(cam.OFFSET_CAMARA[1]),
        "AUD05_CAMARA_OFFSET_Z_M": str(cam.OFFSET_CAMARA[2]),
        "AUD05_EKF_ORIGEN_X_WALL_M": str(cam.N_PARED),
        "AUD05_EKF_ORIGEN_Y_WALL_M": "0",
        "AUD05_EKF_ORIGEN_Z_WALL_M": "0",
    }
    os.environ.update(entorno)

    ruta = RAIZ / "AUD-05_v5.22_vision_externa_candidata.py"
    spec = importlib.util.spec_from_file_location("aud05", ruta)
    aud05 = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(aud05)
    if abs(aud05.ALTURA_CENTRO_ARUCO_M - cam.ALTURA_MARCADOR) > 1e-9:
        sys.exit("La altura del marcador de AUD-05 no coincide con la de la escena virtual.")
    print("[F4] Arrancando AUD-05 (sin modificar) contra el SITL ...")
    aud05.main()


if __name__ == "__main__":
    main()
