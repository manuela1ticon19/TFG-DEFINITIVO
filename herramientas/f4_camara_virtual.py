# -*- coding: utf-8 -*-
"""Fase 4, 4.1 — Cámara virtual: la imagen que vería la RunCam desde el dron simulado.

Escena (montaje de vuelo de la autora, 03/12/2026), en el marco local NED del SITL con
origen en el punto de despegue (home) y el dron mirando al norte:
  - pared vertical en N = N_PARED (1,30 m: lente a 1,20 m al despegar, con la cámara
    0,10 m por delante del centro del dron);
  - hoja DIN A2 vertical (42 × 59,4 cm) con el ArUco DICT_4X4_50 ID 0 de 35,8 cm centrado
    a 1,5 m del suelo (ALTURA_CENTRO_ARUCO_M de AUD-05);
  - suelo en D = 0 y techo a 3 m.
La pose es la VERDAD del simulador (mensaje SIM_STATE de ArduPilot SITL), no la estimación
del EKF. Cada píxel se traza como un rayo con la calibración D-0, incluida la distorsión:
la imagen tiene la geometría de la cámara real. No es la imagen real: sin ruido analógico,
brillos ni desenfoque de movimiento (se puede añadir ruido con --ruido).

Uso:
  python herramientas/f4_camara_virtual.py --prueba
      Comprobación sin SITL: genera vistas con poses conocidas y comprueba que percepcion.py
      mide la distancia y el desplazamiento esperados.
  python herramientas/f4_camara_virtual.py tcp:<IP de WSL>:5763
      Vista previa con el SITL: muestra la imagen y compara la Z medida con la verdad.
Solo transmite a la conexión dada (SITL): petición de SIM_STATE (SET_MESSAGE_INTERVAL) y
lectura del parámetro SIM_SPEEDUP para acreditar que es un simulador. Nunca órdenes.
"""
import argparse
import math
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RAIZ))
import percepcion as pc  # noqa: E402

# --- Escena (m) ---
N_PARED = 1.30                    # pared respecto al despegue (centro del dron)
OFFSET_CAMARA = np.array([0.10, 0.0, 0.0])   # lente en ejes del cuerpo FRD
ALTURA_MARCADOR = 1.5             # centro del ArUco sobre el suelo
LADO_M = pc.LADO_REAL_CM / 100.0
HOJA_ANCHO_M, HOJA_ALTO_M = 0.420, 0.594     # DIN A2 vertical
ALTURA_TECHO = 3.0
GRIS_PARED, GRIS_SUELO, GRIS_TECHO, GRIS_FONDO = 170, 95, 205, 60
HOME = (41.6523, -4.7245, 700.0)  # el mismo que herramientas/f3_sitl_wsl.sh


def rayos_camara(cal, ancho=640, alto=480):
    """Rayo (x derecha, y abajo, z delante; z = 1) de cada píxel, invirtiendo la distorsión."""
    u, v = np.meshgrid(np.arange(float(ancho)), np.arange(float(alto)))
    k1, k2, p1, p2, k3 = cal.dist.ravel()
    xd = (u - cal.mtx[0, 2]) / cal.mtx[0, 0]
    yd = (v - cal.mtx[1, 2]) / cal.mtx[1, 1]
    x, y = xd, yd
    with np.errstate(all="ignore"):
        for _ in range(100):
            r2 = x * x + y * y
            rad = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
            x, y = ((xd - 2 * p1 * x * y - p2 * (r2 + 2 * x * x)) / rad,
                    (yd - p1 * (r2 + 2 * y * y) - 2 * p2 * x * y) / rad)
        # Validación: el punto pasado por el modelo de distorsión debe volver al píxel. En
        # las esquinas extremas la inversión no converge; esos píxeles se marcan no válidos.
        r2 = x * x + y * y
        rad = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
        xr = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yr = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        err_px = np.hypot((xr - xd) * cal.mtx[0, 0], (yr - yd) * cal.mtx[1, 1])
        valido = np.isfinite(err_px) & (err_px < 0.05) & (rad > 0.2)
        # Con k1 < 0, r·(1 + k1 r² + k2 r⁴ + k3 r⁶) tiene un máximo: más allá (≈ 21 % exterior
        # de la imagen con la calibración D-0, > 58° del eje) el modelo no tiene inversa. Esos
        # píxeles reciben un rayo EXTRAPOLADO, continuo con el borde válido: solo estético,
        # para que la imagen ocupe todo el encuadre. El marcador cae siempre en la zona válida.
        ru = np.linspace(0.0, 3.0, 30001)
        rd = ru * (1 + k1 * ru ** 2 + k2 * ru ** 4 + k3 * ru ** 6)
        i_max = int(np.argmax(np.diff(rd) <= 0)) or len(rd) - 1
        ru_max, rd_max = ru[i_max] * 0.98, rd[int(i_max * 0.98)]
        r_d = np.hypot(xd, yd)
        r_u_ext = ru_max * (np.maximum(r_d, 1e-9) / rd_max) ** 3
        escala = np.where(r_d > 1e-9, r_u_ext / np.maximum(r_d, 1e-9), 0.0)
    x = np.where(valido, x, xd * escala)
    y = np.where(valido, y, yd * escala)
    return np.stack([x.ravel(), y.ravel(), np.ones(x.size)]), valido.ravel()   # 3 x N, N


def rotacion_ned_cuerpo(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                     [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                     [-sp, sr * cp, cr * cp]])


# Ejes de la cámara (derecha, abajo, delante) en el cuerpo FRD: los de AUD-05.
R_CUERPO_CAMARA = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


class Renderizador:
    def __init__(self, cal, ruido=0.0, semilla=0):
        self.ancho, self.alto = pc.RESOLUCION_CALIBRADA
        rayos, self.validos = rayos_camara(cal, self.ancho, self.alto)
        self.rayos_cam = R_CUERPO_CAMARA @ rayos                 # en el cuerpo
        self.ruido = float(ruido)
        self.rng = np.random.default_rng(semilla)
        # Textura de la hoja: marcador de n px centrado en una hoja A2 blanca.
        n = 400
        self.esc = n / LADO_M                                  # px por metro
        w, h = int(round(HOJA_ANCHO_M * self.esc)), int(round(HOJA_ALTO_M * self.esc))
        hoja = np.full((h, w), 245, np.uint8)
        dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marca = cv2.aruco.generateImageMarker(dic, pc.ID_ARUCO_OBJETIVO, n)
        x0, y0 = (w - n) // 2, (h - n) // 2
        hoja[y0:y0 + n, x0:x0 + n] = np.where(marca > 127, 245, 20).astype(np.uint8)
        self.hoja = hoja
        self.hoja_w, self.hoja_h = w, h

    def render(self, n, e, d, roll, pitch, yaw):
        """Imagen BGR 640x480 desde la pose del cuerpo (NED, m; ángulos en rad)."""
        R = rotacion_ned_cuerpo(roll, pitch, yaw)
        p = np.array([n, e, d]) + R @ OFFSET_CAMARA            # lente en NED
        dirs = R @ self.rayos_cam                              # 3 x N
        dn, de, dd = dirs
        with np.errstate(divide="ignore", invalid="ignore"):
            s_pared = np.where(dn > 1e-9, (N_PARED - p[0]) / dn, np.inf)
            s_suelo = np.where(dd > 1e-9, (0.0 - p[2]) / dd, np.inf)
            s_techo = np.where(dd < -1e-9, (-ALTURA_TECHO - p[2]) / dd, np.inf)
        s_pared[s_pared <= 0] = np.inf
        s_suelo[s_suelo <= 0] = np.inf
        s_techo[s_techo <= 0] = np.inf
        smin = np.minimum(np.minimum(s_pared, s_suelo), s_techo)
        img = np.full(dn.shape, GRIS_FONDO, np.float32)
        img[(smin == s_suelo) & np.isfinite(smin)] = GRIS_SUELO
        img[(smin == s_techo) & np.isfinite(smin)] = GRIS_TECHO
        pared = (smin == s_pared) & np.isfinite(smin)
        # Coordenadas en la pared: este (derecha vista desde el dron) y altura sobre el suelo.
        este = p[1] + s_pared * de
        altura = -(p[2] + s_pared * dd)
        col = (este + HOJA_ANCHO_M / 2) * self.esc - 0.5
        fila = (HOJA_ALTO_M / 2 - (altura - ALTURA_MARCADOR)) * self.esc - 0.5
        col = np.where(pared, col, -10.0).astype(np.float32).reshape(self.alto, self.ancho)
        fila = np.where(pared, fila, -10.0).astype(np.float32).reshape(self.alto, self.ancho)
        tex = cv2.remap(self.hoja, col, fila, cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=GRIS_PARED).astype(np.float32).ravel()
        img = np.where(pared, tex, img).reshape(self.alto, self.ancho)
        img = cv2.GaussianBlur(img, (3, 3), 0.6)               # óptica pequeña, ligera suavidad
        if self.ruido > 0:
            img = img + self.rng.normal(0.0, self.ruido, img.shape)
        gris = np.clip(img, 0, 255).astype(np.uint8)
        return cv2.cvtColor(gris, cv2.COLOR_GRAY2BGR)


class FuenteVerdad:
    """Pose real del dron simulado (SIM_STATE de ArduPilot SITL) en un hilo propio."""

    def __init__(self, conexion, home=HOME, hz=50.0):
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.home = home
        self.mav = mavutil.mavlink_connection(conexion, source_system=253, source_component=191)
        hb = self.mav.wait_heartbeat(timeout=20)
        if hb is None:
            raise RuntimeError(f"Sin HEARTBEAT en {conexion}")
        self.objetivo = (self.mav.target_system, 1)
        if not self._es_simulador():
            raise RuntimeError("El autopiloto no tiene SIM_SPEEDUP: no es un SITL. No se continúa.")
        self.mav.mav.command_long_send(self.objetivo[0], self.objetivo[1],
                                       mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                       108, int(1e6 / hz), 0, 0, 0, 0, 0)   # 108 = SIM_STATE
        self.cerrojo = threading.Lock()
        self.pose = None            # (t_recepcion, n, e, d, roll, pitch, yaw)
        self.modo = None            # custom_mode del HEARTBEAT del autopiloto (4 = GUIDED); solo lectura
        threading.Thread(target=self._bucle, daemon=True).start()

    def _es_simulador(self):
        self.mav.mav.param_request_read_send(self.objetivo[0], self.objetivo[1], b"SIM_SPEEDUP", -1)
        t_lim = time.time() + 5
        while time.time() < t_lim:
            m = self.mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if m is not None and m.param_id.rstrip("\x00") == "SIM_SPEEDUP":
                return True
        return False

    def _bucle(self):
        lat0, lon0, alt0 = self.home
        k = 111319.49
        while True:
            m = self.mav.recv_match(type=["SIM_STATE", "HEARTBEAT"], blocking=True, timeout=1)
            if m is None:
                continue
            if m.get_type() == "HEARTBEAT":
                if m.get_srcSystem() == self.objetivo[0] and m.get_srcComponent() == 1:
                    self.modo = m.custom_mode
                continue
            n = (m.lat_int * 1e-7 - lat0) * k
            e = (m.lon_int * 1e-7 - lon0) * k * math.cos(math.radians(lat0))
            d = -(m.alt - alt0)
            with self.cerrojo:
                self.pose = (time.perf_counter(), n, e, d, m.roll, m.pitch, m.yaw)

    def ultima(self):
        with self.cerrojo:
            return self.pose


class CapturaVirtual:
    """Sustituto de cv2.VideoCapture para AUD-05: entrega fotogramas a ritmo fijo."""

    def __init__(self, fuente, renderizador, fps=30.0):
        self.fuente, self.rend, self.periodo = fuente, renderizador, 1.0 / fps
        self.t_sig = None
        self.abierta = True
        self.ultima_pose = None

    def isOpened(self):
        return self.abierta

    def set(self, *_):
        return True

    def get(self, prop):
        return {cv2.CAP_PROP_FRAME_WIDTH: 640.0, cv2.CAP_PROP_FRAME_HEIGHT: 480.0,
                cv2.CAP_PROP_FPS: 1.0 / self.periodo}.get(prop, 0.0)

    def getBackendName(self):
        return "CAMARA_VIRTUAL_SITL"

    def release(self):
        self.abierta = False

    def read(self):
        ahora = time.perf_counter()
        self.t_sig = ahora if self.t_sig is None else max(self.t_sig + self.periodo, ahora)
        if self.t_sig > ahora:
            time.sleep(self.t_sig - ahora)
        pose = self.fuente.ultima()
        self.ultima_pose = pose
        if pose is None:
            img = np.full((480, 640, 3), GRIS_FONDO, np.uint8)
        else:
            img = self.rend.render(*pose[1:])
        return True, img


def prueba_sin_sitl():
    cal = pc.cargar_calibracion(RAIZ / "calibracion_runcam.npz")
    rend = Renderizador(cal)
    # (descripción, n, e, altura del centro del dron, guiñada°, z esperada cm, x esperada cm)
    casos = [("despegue a 1,5 m, 120 cm", 0.0, 0.0, 1.5, 0.0, 120.0, 0.0),
             ("objetivo 80 cm", 0.40, 0.0, 1.5, 0.0, 80.0, 0.0),
             ("100 cm, 20 cm a la derecha", 0.20, 0.20, 1.5, 0.0, 100.0, -20.0),
             ("100 cm, cámara 30 cm baja", 0.20, 0.0, 1.2, 0.0, 100.0, 0.0),
             ("en el suelo (no se ve)", 0.0, 0.0, 0.05, 0.0, None, None)]
    fallos = 0
    for desc, n, e, h, yaw, z_esp, x_esp in casos:
        img = rend.render(n, e, -h, 0.0, 0.0, math.radians(yaw))
        r = pc.ProcesadorVision(cal).procesar(img, 0.0)
        if z_esp is None:
            ok = r.z is None
            texto = f"sin medida ({r.motivo})"
        else:
            ok = r.valida and abs(r.z - z_esp) <= 0.02 * z_esp and abs(r.x - x_esp) <= 1.5
            texto = (f"z={r.z:.1f} cm (esperada {z_esp:.0f}), x={r.x:+.1f} cm (esperada {x_esp:+.0f}),"
                     f" MRE {r.mre:.2f} px, gris medio {img.mean():.0f}" if r.z is not None else r.motivo)
        print(f"[{'OK' if ok else 'FALLO'}] {desc}: {texto}")
        fallos += 0 if ok else 1
    print(f"Comprobación sin SITL: {len(casos) - fallos}/{len(casos)}")
    return fallos


def vista_previa(conexion, fps):
    cal = pc.cargar_calibracion(RAIZ / "calibracion_runcam.npz")
    fuente = FuenteVerdad(conexion)
    cap = CapturaVirtual(fuente, Renderizador(cal), fps)
    proc = pc.ProcesadorVision(cal)
    print("[CAMARA] Vista previa. q en la ventana para salir.")
    while True:
        _, img = cap.read()
        pose = cap.ultima_pose
        r = proc.procesar(img, time.perf_counter())
        vista = img.copy()
        if pose is not None:
            _, n, e, d, roll, pitch, yaw = pose
            dist = (N_PARED - (n + OFFSET_CAMARA[0])) * 100
            texto = (f"verdad: lente-pared {dist:5.1f} cm  E {e*100:+5.1f} cm  h {-d:4.2f} m"
                     f"  guin {math.degrees(yaw):+5.1f}")
            cv2.putText(vista, texto, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        medida = f"percepcion: z {r.z:5.1f} cm ({r.motivo})" if r.z is not None else f"percepcion: {r.motivo}"
        cv2.putText(vista, medida, (10, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imshow("Camara virtual (SITL)", vista)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("conexion", nargs="?")
    ap.add_argument("--prueba", action="store_true")
    ap.add_argument("--fps", type=float, default=30.0)
    a = ap.parse_args()
    if a.prueba:
        sys.exit(1 if prueba_sin_sitl() else 0)
    if not a.conexion:
        ap.error("indique la conexión del SITL o --prueba")
    vista_previa(a.conexion, a.fps)


if __name__ == "__main__":
    main()
