# -*- coding: utf-8 -*-
"""Fase 4, 4.3c — Retardo de la cadena de vídeo (RunCam -> emisor -> receptor -> capturadora -> OpenCV).

La cámara apunta a la pantalla del PC. La herramienta pone la pantalla completa en blanco o en
negro, alternando a intervalos irregulares (0,7–1,3 s), y mide cuánto tarda el cambio en
aparecer en los fotogramas que entrega cv2.VideoCapture, abierta como en AUD-05 (índice,
640x480, buffer 1). La hora de cada fotograma se toma al volver read(), como en AUD-05.

Resultado: retardo = hora del fotograma que ya muestra el cambio - hora en que se pidió el
cambio en pantalla. Incluye el retardo propio del monitor (normalmente 1–2 refrescos,
~10–35 ms): el retardo de la cámara es algo MENOR que el medido (cota superior).

Solo usa la cámara y la pantalla: no se conecta al dron ni envía nada.

Uso:  python herramientas/f4_retardo_video.py [--indice 0] [--cambios 40]
Teclas: q = salir antes.  Salida: resultados/fase4/retardo_video_<fecha>.csv y resumen en consola.
"""
import argparse
import csv
import random
import statistics
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parent.parent


class Lector(threading.Thread):
    def __init__(self, indice):
        super().__init__(daemon=True)
        self.cap = cv2.VideoCapture(indice)
        if not self.cap.isOpened():
            raise SystemExit(f"No se pudo abrir la cámara {indice}")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.muestras = []            # (t_lectura, gris medio de la zona central)
        self.cerrojo = threading.Lock()
        self.activo = True
        self.ultimo = None

    def run(self):
        while self.activo:
            ok, f = self.cap.read()
            t = time.perf_counter()
            if not ok or f is None:
                continue
            g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            h, w = g.shape
            centro = float(g[h // 4: 3 * h // 4, w // 4: 3 * w // 4].mean())
            with self.cerrojo:
                self.muestras.append((t, centro))
                self.ultimo = f


def main():
    sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--indice", type=int, default=0)
    ap.add_argument("--cambios", type=int, default=40)
    a = ap.parse_args()

    lector = Lector(a.indice)
    lector.start()
    print("Coloque la cámara mirando a la pantalla (20-40 cm). Vista previa 20 s: el centro de la"
          " imagen debe quedar dentro de la pantalla. Pulse una tecla en la vista previa para empezar antes.")
    t_fin = time.perf_counter() + 20
    while time.perf_counter() < t_fin:
        with lector.cerrojo:
            f = None if lector.ultimo is None else lector.ultimo.copy()
        if f is not None:
            h, w = f.shape[:2]
            cv2.rectangle(f, (w // 4, h // 4), (3 * w // 4, 3 * h // 4), (0, 0, 255), 2)
            cv2.imshow("Vista previa (zona medida en rojo)", f)
        if cv2.waitKey(30) != -1:
            break
    cv2.destroyAllWindows()

    nombre = "RETARDO"
    cv2.namedWindow(nombre, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(nombre, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    blanco = np.full((480, 640), 255, np.uint8)
    negro = np.zeros((480, 640), np.uint8)
    cambios = []                      # (t_pedido, nivel)
    nivel = 0
    cv2.imshow(nombre, negro)
    cv2.waitKey(1000)
    for _ in range(a.cambios):
        nivel = 1 - nivel
        cv2.imshow(nombre, blanco if nivel else negro)
        cv2.waitKey(1)                # el cambio se pide aquí
        cambios.append((time.perf_counter(), nivel))
        espera = random.uniform(0.7, 1.3)
        t_sig = time.perf_counter() + espera
        salir = False
        while time.perf_counter() < t_sig:
            if (cv2.waitKey(5) & 0xFF) == ord("q"):
                salir = True
                break
        if salir:
            break
    lector.activo = False
    cv2.destroyAllWindows()
    time.sleep(0.2)

    with lector.cerrojo:
        m = np.array(lector.muestras)
    if len(m) < 10:
        raise SystemExit("Casi no llegaron fotogramas: revise la cámara.")
    bajo, alto = np.percentile(m[:, 1], 5), np.percentile(m[:, 1], 95)
    print(f"Gris medio de la zona: oscuro ~{bajo:.0f}, claro ~{alto:.0f}")
    if alto - bajo < 40:
        print("AVISO: poco contraste entre blanco y negro: acerque la cámara, apague la luz de la sala"
              " y suba el brillo de la pantalla.")

    fecha = time.strftime("%Y%m%d_%H%M%S")
    dir_out = RAIZ / "resultados" / "fase4"
    dir_out.mkdir(parents=True, exist_ok=True)
    ruta = dir_out / f"retardo_video_{fecha}.csv"
    np.savetxt(dir_out / f"retardo_video_{fecha}_muestras.csv", m, delimiter=",",
               header="t_lectura_s,gris_centro", comments="", fmt="%.5f")
    # Detección por ESCALÓN respecto a la referencia previa al cambio (la exposición automática
    # de la cámara hace que el nivel absoluto de blanco y negro no se mantenga): el cambio se da
    # por visto en el primer fotograma que recorre la mitad del salto máximo de los 0,5 s siguientes.
    retardos = []
    with open(ruta, "w", newline="", encoding="utf-8") as fcsv:
        esc = csv.writer(fcsv)
        esc.writerow(["cambio", "nivel", "t_pedido_s", "t_fotograma_s", "retardo_ms", "salto_gris"])
        for i, (t0, niv) in enumerate(cambios):
            antes = m[(m[:, 0] > t0 - 0.15) & (m[:, 0] <= t0)]
            despues = m[(m[:, 0] > t0) & (m[:, 0] <= t0 + 0.5)]
            if len(antes) == 0 or len(despues) == 0:
                esc.writerow([i, niv, f"{t0:.4f}", "", "", ""])
                continue
            signo = 1.0 if niv else -1.0
            paso = signo * (despues[:, 1] - float(np.median(antes[:, 1])))
            pico = float(paso.max())
            if pico < 15.0:
                esc.writerow([i, niv, f"{t0:.4f}", "", "", f"{pico:.1f}"])
                continue
            k = int(np.argmax(paso >= 0.5 * pico))
            r = (despues[k, 0] - t0) * 1000
            retardos.append(r)
            esc.writerow([i, niv, f"{t0:.4f}", f"{despues[k, 0]:.4f}", f"{r:.1f}", f"{pico:.1f}"])
    dt = np.diff(m[:, 0])
    print(f"Fotogramas: {len(m)}, intervalo mediano {np.median(dt) * 1000:.1f} ms "
          f"({1 / np.median(dt):.1f} FPS)")
    if retardos:
        r = sorted(retardos)
        p = lambda q: r[min(len(r) - 1, int(q * len(r)))]
        print(f"Retardo (cota superior, incluye el monitor), {len(r)} de {len(cambios)} cambios: mediana "
              f"{statistics.median(r):.0f} ms, p10 {p(0.1):.0f}, p90 {p(0.9):.0f}, "
              f"mín {r[0]:.0f}, máx {r[-1]:.0f} ms")
    else:
        print("No se detectó ningún cambio: la cámara no ve la pantalla.")
    print(f"Guardado: {ruta}")


if __name__ == "__main__":
    main()
