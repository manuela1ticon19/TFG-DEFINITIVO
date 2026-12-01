# -*- coding: utf-8 -*-
"""Procesa un vídeo, una imagen o una carpeta de imágenes sin hardware de vuelo.

Uso: python procesar_offline.py ENTRADA [--anotado] [--mostrar]
Genera registro.csv (una fila por frame) y resumen.json (configuración y totales).
"""
import argparse
import csv
import json
import re
import sys
import time
from collections import Counter
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

import percepcion as pc

RAIZ = Path(__file__).resolve().parent
EXT_IMAGEN = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}
COLUMNAS = [
    "frame", "fuente", "t_s", "dt_s", "ids", "valida", "motivo", "mre_px",
    "x_cm", "y_cm", "z_cm", "rx_rad", "ry_rad", "rz_rad", "z_est_cm", "v_est_cm_s",
    "var_z_cm2", "estado", "consecutivos", "referencia_valida",
    "origen_est", "edad_s", "transicion", "proceso_ms",
]


class FuenteImagenes:
    """Imágenes en orden natural, con timestamps nominales a los FPS indicados."""

    def __init__(self, ruta, fps):
        rutas = [ruta] if ruta.is_file() else [
            p for p in ruta.iterdir() if p.suffix.lower() in EXT_IMAGEN]
        self.rutas = sorted(rutas, key=lambda p: [
            (0, int(s), "") if s.isdecimal() else (1, 0, s)
            for s in re.findall(r"\d+|\D+", p.name.lower())])
        if not self.rutas:
            raise ValueError(f"No hay imágenes en '{ruta}'")
        self.fps = fps or 30.0
        self.info = {"tipo": "imagenes", "tiempos": f"nominales a {self.fps:g} FPS",
                     "frames_declarados": len(self.rutas)}

    def __iter__(self):
        for i, ruta in enumerate(self.rutas):
            # imdecode admite rutas con tildes en Windows; imread puede fallar.
            datos = np.fromfile(ruta, np.uint8)
            frame = cv2.imdecode(datos, cv2.IMREAD_COLOR) if datos.size else None
            yield ruta.name, frame, i / self.fps

    def cerrar(self):
        pass


class FuenteVideo:
    """Vídeo con los timestamps del contenedor, o con --fps si se indica.

    Los timestamps anómalos se entregan sin corregir: el procesador los rechaza.
    """

    def __init__(self, ruta, fps):
        self.nombre = ruta.name
        self.cap = cv2.VideoCapture(str(ruta))
        if not self.cap.isOpened():
            raise ValueError(f"No se puede abrir el vídeo '{ruta}'")
        self.forzado = fps
        fps_video = self.cap.get(cv2.CAP_PROP_FPS)
        self.fps = fps or (fps_video if np.isfinite(fps_video) and fps_video > 0 else None)
        if self.fps is None:
            self.cerrar()
            raise ValueError("El vídeo no declara sus FPS; indique --fps.")
        total = self.cap.get(cv2.CAP_PROP_FRAME_COUNT)
        self.info = {"tipo": "video", "fps": self.fps,
                     "tiempos": "--fps" if fps else "contenedor",
                     "frames_declarados": int(total) if np.isfinite(total) and total > 0 else None}

    def __iter__(self):
        i = 0
        while True:
            ok, frame = self.cap.read()
            if not ok:
                return
            t = i / self.fps if self.forzado else self.cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
            yield self.nombre, frame, t
            i += 1

    def cerrar(self):
        self.cap.release()


def abrir_fuente(ruta, fps=None):
    ruta = Path(ruta)
    if fps is not None:
        fps = pc.validar_escalar_real_finito(fps, "fps")
        if fps <= 0.0:
            raise ValueError("'fps' debe ser estrictamente positivo.")
    if not ruta.exists():
        raise ValueError(f"No existe la entrada '{ruta}'")
    if ruta.is_dir() or ruta.suffix.lower() in EXT_IMAGEN:
        return FuenteImagenes(ruta, fps)
    return FuenteVideo(ruta, fps)


def fila_csv(n, fuente, r, ms):
    def num(v, d=4):
        return "" if v is None else f"{v:.{d}f}"
    rot = [None] * 3 if r.rvec is None else r.rvec
    return [n, fuente, num(r.t, 6), num(r.dt, 6), " ".join(map(str, r.ids)), int(r.valida),
            r.motivo, num(r.mre), num(r.x), num(r.y), num(r.z), *map(num, rot),
            num(r.z_est), num(r.v_est), num(r.var_z), r.estado.name, r.consecutivos,
            int(r.referencia_valida), r.origen_est, num(r.edad), r.transicion, num(ms, 2)]


def anotar(frame, r):
    img = frame.copy()
    color = (0, 200, 0) if r.referencia_valida else (0, 165, 255) if r.valida else (0, 0, 255)
    if r.esquinas is not None:
        cv2.polylines(img, [np.int32(np.round(r.esquinas))], True, color, 2)
    z, ze = ("--" if v is None else f"{v:.1f} cm" for v in (r.z, r.z_est))
    t = "--" if r.t is None else f"{r.t:.2f}s"
    lineas = (f"{r.estado.name}  t={t}", f"Z={z}  Z est={ze} {r.origen_est}", r.motivo)
    for i, texto in enumerate(lineas):
        cv2.putText(img, texto, (10, 25 + 25 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    return img


def procesar(fuente, procesador, carpeta, anotado=False, mostrar=False):
    """Procesa la fuente completa y devuelve el resumen guardado en resumen.json."""
    carpeta = Path(carpeta)
    motivos, estados, transiciones = Counter(), Counter(), Counter()
    n, interrumpido, video = 0, False, None
    try:
        carpeta.mkdir(parents=True, exist_ok=False)  # nunca sobrescribe un registro previo
        with open(carpeta / "registro.csv", "w", newline="", encoding="utf-8") as f:
            escritor = csv.writer(f)
            escritor.writerow(COLUMNAS)
            for nombre, frame, t in fuente:
                t0 = time.perf_counter()
                r = procesador.procesar(frame, t)
                ms = (time.perf_counter() - t0) * 1000.0
                escritor.writerow(fila_csv(n, nombre, r, ms))
                n += 1
                motivos[r.motivo.split(" (")[0]] += 1
                estados[r.estado.name] += 1
                if r.transicion:
                    transiciones[r.transicion] += 1
                if not (anotado or mostrar):
                    continue
                if frame is None:
                    frame = np.zeros(pc.RESOLUCION_CALIBRADA[::-1] + (3,), np.uint8)
                img = anotar(frame, r)
                if anotado:
                    if video is None:
                        tam = img.shape[1::-1]
                        video = cv2.VideoWriter(str(carpeta / "anotado.avi"),
                                                cv2.VideoWriter_fourcc(*"MJPG"), fuente.fps, tam)
                        if not video.isOpened():
                            raise RuntimeError("No se puede crear el vídeo anotado.")
                    video.write(img if img.shape[1::-1] == tam else cv2.resize(img, tam))
                if mostrar:
                    cv2.imshow("Percepcion offline (q: salir)", img)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        interrumpido = True
                        break
    finally:
        fuente.cerrar()
        if video is not None:
            video.release()
        if mostrar:
            cv2.destroyAllWindows()
    if n == 0:
        raise ValueError("La entrada no contiene frames legibles.")

    v, k, g = procesador.validador, procesador.kalman, procesador.gestor
    resumen = {
        "fecha": datetime.now().isoformat(timespec="seconds"),
        "opencv": cv2.__version__, "paquetes_opencv": pc.paquetes_opencv(),
        "numpy": np.__version__,
        "fuente": fuente.info, "frames": n, "interrumpido": interrumpido,
        "lectura_incompleta": not interrumpido and n < (fuente.info["frames_declarados"] or 0),
        "validas": motivos["OK"], "motivos": dict(motivos),
        "estados": dict(estados), "transiciones": dict(transiciones),
        "config": {
            "calibracion_sha256": procesador.cal.sha256,
            "resolucion": pc.RESOLUCION_CALIBRADA,
            "lado_cm": float(2 * procesador.puntos_3d[1, 0]),
            "id_objetivo": procesador.id_objetivo,
            "mre_max_px": v.limite_mre, "z_min_cm": v.z_min, "z_max_cm": v.z_max,
            "vel_max_cm_s": v.vel_max_cm_s,
            "kalman_var": {"pos": k.vp, "vel": k.vv, "medida": float(k.R[0, 0]),
                           "vel_inicial": k.vv0},
            "kalman_dt_max_s": k.dt_max,
            "frames_req": g.frames_req, "timeout_s": g.timeout_s,
            "max_dt_validacion_s": g.max_dt_validacion_s,
        },
    }
    (carpeta / "resumen.json").write_text(
        json.dumps(resumen, indent=2, ensure_ascii=False), encoding="utf-8")
    return resumen


def main(argv=None):
    ap = argparse.ArgumentParser(description="Percepción ArUco offline")
    ap.add_argument("entrada", type=Path, help="vídeo, imagen o carpeta de imágenes")
    ap.add_argument("--salida", type=Path, help="carpeta nueva (por defecto, resultados/...)")
    ap.add_argument("--calibracion", type=Path, default=RAIZ / "calibracion_runcam.npz")
    ap.add_argument("--fps", type=float, help="FPS nominales; sustituye los tiempos del vídeo")
    ap.add_argument("--lado-cm", type=float, default=pc.LADO_REAL_CM)
    ap.add_argument("--id", type=int, default=pc.ID_ARUCO_OBJETIVO)
    ap.add_argument("--anotado", action="store_true", help="guarda anotado.avi")
    ap.add_argument("--mostrar", action="store_true", help="muestra los frames")
    a = ap.parse_args(argv)
    salida = a.salida or RAIZ / "resultados" / f"{a.entrada.stem}_{datetime.now():%Y%m%d_%H%M%S}"
    try:
        cal = pc.cargar_calibracion(a.calibracion)
        procesador = pc.ProcesadorVision(cal, a.lado_cm, a.id)
        resumen = procesar(abrir_fuente(a.entrada, a.fps), procesador, salida,
                           a.anotado, a.mostrar)
    except (ValueError, RuntimeError, OSError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1
    print(f"Frames: {resumen['frames']} | válidos: {resumen['validas']}")
    print(f"Motivos: {resumen['motivos']}\nEstados: {resumen['estados']}")
    if resumen["lectura_incompleta"]:
        print("AVISO: se leyeron menos frames de los que declara la entrada.", file=sys.stderr)
    if "RECHAZO_TIMESTAMP" in resumen["motivos"]:
        print(f"AVISO: {resumen['motivos']['RECHAZO_TIMESTAMP']} frames rechazados por "
              "timestamp anómalo; use --fps si la cadencia es conocida.", file=sys.stderr)
    if len(resumen["paquetes_opencv"]) > 1:
        print(f"AVISO: paquetes OpenCV en conflicto: {resumen['paquetes_opencv']}",
              file=sys.stderr)
    print(f"Registro: {salida}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
