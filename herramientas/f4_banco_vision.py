# -*- coding: utf-8 -*-
"""Fase 4, 4.3 sesión B — Banco: la visión de AUD-05 hacia la Pixhawk real, SIN control.

Usa las mismas piezas que AUD-05 (sin modificarlo):
  - percepcion.ProcesadorVision con iguales_max=3 (como AUD-05);
  - AUD05.calcular_pose_externa_ned (pose del cuerpo en NED desde solvePnP);
  - AUD05.PublicadorVisionMavlink (VISION_POSITION_ESTIMATE y VISION_SPEED_ESTIMATE),
    publicando solo tras 10 medidas válidas seguidas, como AUD-05.
NUNCA envía órdenes de movimiento, de modo ni de armado. Además de la visión, solo pide
telemetría (REQUEST_DATA_STREAM, no se guarda en la placa). Si ve el dron ARMADO, se cierra.

Muestra la imagen y, de la placa: posición local del EKF, guiñada, estado del EKF y los
STATUSTEXT. Registro: resultados/fase4/banco_vision_<fecha>.csv.

Uso (placa por USB, Mission Planner DESCONECTADO del mismo puerto):
  python herramientas/f4_banco_vision.py --conexion COM3 --rumbo-pared 0
      --offset-camara 0.10 0 0 --origen 1.00 0 0 [--indice 0]
  --rumbo-pared: rumbo (°) del eje pared -> dron. Con EK3_SRC1_YAW=6 define el «norte» del EKF.
  --offset-camara: lente respecto al centro del dron, ejes del cuerpo (adelante, derecha, abajo), m.
  --origen: punto donde arrancó la placa (origen del EKF) en el marco de la pared:
      x = distancia a la pared, y = lateral, z = altura sobre el suelo, en m.
Teclas: q = salir.
"""
import argparse
import csv
import importlib.util
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RAIZ))
import percepcion as pc  # noqa: E402


class EnlacePymavlink:
    """Adaptador mínimo para PublicadorVisionMavlink (send_mavlink / flush)."""

    def __init__(self, mav):
        self.mav = mav

    def send_mavlink(self, msg):
        self.mav.mav.send(msg)

    def flush(self):
        pass


def cargar_aud05():
    ruta = RAIZ / "AUD-05_v5.22_vision_externa_candidata.py"
    spec = importlib.util.spec_from_file_location("aud05", ruta)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--conexion", default="COM3")
    ap.add_argument("--baudios", type=int, default=115200)
    ap.add_argument("--indice", type=int, default=0)
    ap.add_argument("--rumbo-pared", type=float, required=True)
    ap.add_argument("--offset-camara", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"))
    ap.add_argument("--origen", type=float, nargs=3, required=True, metavar=("X", "Y", "Z"))
    a = ap.parse_args()

    aud05 = cargar_aud05()
    from pymavlink import mavutil
    print(f"[BANCO] Conectando a {a.conexion} ...")
    mav = mavutil.mavlink_connection(a.conexion, baud=a.baudios, source_system=255, source_component=191)
    if mav.wait_heartbeat(timeout=15) is None:
        sys.exit("Sin HEARTBEAT de la placa.")
    if mav.motors_armed():
        sys.exit("La placa está ARMADA: esta herramienta solo funciona desarmada.")
    print(f"[BANCO] Placa {mav.target_system}, desarmada. Pidiendo telemetría (no se guarda).")
    mav.mav.request_data_stream_send(mav.target_system, mav.target_component,
                                     mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

    cal = pc.cargar_calibracion(RAIZ / "calibracion_runcam.npz")
    proc = pc.ProcesadorVision(cal, aud05.LADO_REAL_CM, aud05.ID_ARUCO_OBJETIVO, iguales_max=3)
    pub = aud05.PublicadorVisionMavlink()
    enlace = EnlacePymavlink(mav)
    cap = cv2.VideoCapture(a.indice)
    if not cap.isOpened():
        sys.exit(f"No se pudo abrir la cámara {a.indice}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    offset = np.array(a.offset_camara, dtype=np.float64)
    origen = np.array(a.origen, dtype=np.float64)

    dir_out = RAIZ / "resultados" / "fase4"
    dir_out.mkdir(parents=True, exist_ok=True)
    ruta = dir_out / f"banco_vision_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    fcsv = open(ruta, "w", newline="", encoding="utf-8")
    esc = csv.writer(fcsv)
    esc.writerow(["t_s", "motivo", "z_cm", "x_cm", "consecutivos", "publicada",
                  "vis_n", "vis_e", "vis_d", "vis_yaw_deg",
                  "ekf_n", "ekf_e", "ekf_d", "ekf_yaw_deg", "ekf_flags"])
    print(f"[BANCO] Registro: {ruta}")

    t0 = time.perf_counter()
    consecutivos = 0
    loc = att = None
    flags = None
    while True:
        ok, frame = cap.read()
        t = time.perf_counter() - t0
        while True:                               # telemetría pendiente, sin bloquear
            m = mav.recv_match(blocking=False)
            if m is None:
                break
            tipo = m.get_type()
            if tipo == "LOCAL_POSITION_NED":
                loc = m
            elif tipo == "ATTITUDE":
                att = m
            elif tipo == "EKF_STATUS_REPORT":
                flags = m.flags
            elif tipo == "STATUSTEXT":
                print(f"[PLACA {t:7.1f}s] {m.text}")
            elif tipo == "HEARTBEAT" and m.get_srcSystem() == mav.target_system and m.get_srcComponent() == 1:
                if m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                    print("[BANCO] La placa se ha ARMADO: se cierra la herramienta.")
                    fcsv.close()
                    return
        if not ok or frame is None:
            print("[BANCO] Fallo de cámara (read False)")
            pub.invalidar_historial()
            consecutivos = 0
            continue
        r = proc.procesar(frame, t)
        pose = None
        if r.valida:
            try:
                pose = aud05.calcular_pose_externa_ned(
                    r.rvec, np.array([r.x, r.y, r.z]), a.rumbo_pared, offset, origen)
                consecutivos += 1
            except Exception as e:
                r.motivo = f"RECHAZO_POSE_EXTERNA ({e})"
                consecutivos = 0
        else:
            consecutivos = 0
        publicada = ""
        if pose is not None and consecutivos >= aud05.FRAMES_VALIDACION_REQ:
            okp, publicada = pub.publicar(enlace, pose, t_monotonic=time.perf_counter())
        else:
            pub.invalidar_historial()
        fila = [f"{t:.3f}", r.motivo, "" if r.z is None else f"{r.z:.1f}", "" if r.x is None else f"{r.x:.1f}",
                consecutivos, publicada]
        fila += ([f"{pose['x_ned_m']:.3f}", f"{pose['y_ned_m']:.3f}", f"{pose['z_ned_m']:.3f}",
                  f"{math.degrees(pose['yaw_rad']):.1f}"] if pose else ["", "", "", ""])
        fila += ([f"{loc.x:.3f}", f"{loc.y:.3f}", f"{loc.z:.3f}"] if loc else ["", "", ""])
        fila += [f"{math.degrees(att.yaw):.1f}" if att else "", "" if flags is None else flags]
        esc.writerow(fila)

        lineas = [f"{r.motivo[:60]}",
                  f"Z {r.z:.1f} cm  validas seguidas {consecutivos}" if r.z is not None else "sin medida",
                  f"Vision publicada: {publicada or 'NO'}"]
        if pose:
            lineas.append(f"Vision N {pose['x_ned_m']:+.2f} E {pose['y_ned_m']:+.2f} D {pose['z_ned_m']:+.2f} "
                          f"guin {math.degrees(pose['yaw_rad']):+.0f}")
        if loc:
            lineas.append(f"EKF    N {loc.x:+.2f} E {loc.y:+.2f} D {loc.z:+.2f} "
                          f"guin {math.degrees(att.yaw):+.0f}" if att else "")
        else:
            lineas.append("EKF: sin posicion local")
        for i, txt in enumerate(lineas):
            cv2.putText(frame, txt, (10, 25 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
        cv2.imshow("Banco vision (q = salir)", frame)
        if (cv2.waitKey(1) & 0xFF) == ord("q"):
            break
    fcsv.close()
    cap.release()
    cv2.destroyAllWindows()
    print(f"[BANCO] Guardado: {ruta}")


if __name__ == "__main__":
    main()
