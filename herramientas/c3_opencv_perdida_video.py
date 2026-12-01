"""C3 - Que entrega OpenCV cuando se pierde el video analogico (R-57).

Abre la camara como AUD-05 (VideoCapture(indice), 640x480, buffer 1) y
registra, fotograma a fotograma, lo que devuelve cap.read(). No se conecta
al dron, no envia nada y no importa AUD-05.

Uso:   python -u herramientas/c3_opencv_perdida_video.py [indice] [duracion_s]
Teclas en la ventana:  e = marcar evento (apagado/encendido)   q = terminar

Salida en resultados/:
  c3_opencv_<fecha>.csv     una fila por llamada a cap.read()
  c3_frames_<fecha>/        un JPG cada 5 s y en cada evento
"""
import csv, os, sys, time
import cv2
import numpy as np

INDICE = int(sys.argv[1]) if len(sys.argv) > 1 else 0          # AUD-05 usa 0
DURACION_S = float(sys.argv[2]) if len(sys.argv) > 2 else 240.0
RESOLUCION = (640, 480)                                        # RESOLUCION_CALIBRADA de AUD-05
CADA_JPG_S = 5.0

base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "resultados")
fecha = time.strftime("%Y%m%d_%H%M%S")
ruta_csv = os.path.abspath(os.path.join(base, f"c3_opencv_{fecha}.csv"))
dir_jpg = os.path.abspath(os.path.join(base, f"c3_frames_{fecha}"))
os.makedirs(dir_jpg, exist_ok=True)

# Detector igual que AUD-05 (DICT_4X4_50, parametros por defecto)
dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
if hasattr(cv2.aruco, "ArucoDetector"):
    _det = cv2.aruco.ArucoDetector(dic, cv2.aruco.DetectorParameters())
    detectar = lambda g: _det.detectMarkers(g)
else:
    _par = cv2.aruco.DetectorParameters_create()
    detectar = lambda g: cv2.aruco.detectMarkers(g, dic, parameters=_par)

cap = cv2.VideoCapture(INDICE)
if not cap.isOpened():
    sys.exit(f"No se pudo abrir la camara con indice {INDICE}")
cap.set(cv2.CAP_PROP_FRAME_WIDTH, RESOLUCION[0])
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, RESOLUCION[1])
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
print(f"Camara {INDICE}: backend {cap.getBackendName()}, "
      f"{cap.get(cv2.CAP_PROP_FRAME_WIDTH):.0f}x{cap.get(cv2.CAP_PROP_FRAME_HEIGHT):.0f}, "
      f"FPS declarados {cap.get(cv2.CAP_PROP_FPS):.1f}")
print(f"Registrando {DURACION_S:.0f} s en {ruta_csv}\n  e = marcar evento, q = terminar")

cab = ["t_s", "ret", "dt_lectura_s", "ancho", "alto", "media_gris", "desv_gris",
       "dif_media_prev", "identico_prev", "n_aruco", "ids", "evento"]
f = open(ruta_csv, "w", newline="", encoding="utf-8")
w = csv.writer(f); w.writerow(cab); f.flush()

t0 = time.monotonic(); prev = None; ult_jpg = -CADA_JPG_S; n_ev = 0
try:
    while True:
        ta = time.monotonic()
        ret, frame = cap.read()                       # puede bloquear: dt_lectura lo mide
        t = time.monotonic() - t0
        dt = time.monotonic() - ta
        fila = [f"{t:.3f}", int(bool(ret)), f"{dt:.3f}"]
        evento = ""
        if ret and frame is not None:
            gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            dif = float(np.mean(cv2.absdiff(gris, prev))) if prev is not None and prev.shape == gris.shape else ""
            ident = int(dif == 0.0) if dif != "" else ""
            esq, ids, _ = detectar(gris)
            ids_l = [] if ids is None else sorted(int(i) for i in ids.flatten())
            fila += [gris.shape[1], gris.shape[0], f"{gris.mean():.1f}", f"{gris.std():.1f}",
                     "" if dif == "" else f"{dif:.2f}", ident, len(ids_l), " ".join(map(str, ids_l))]
            prev = gris
            vista = frame.copy()
            cv2.putText(vista, f"t={t:6.1f} s  aruco={len(ids_l)}  eventos={n_ev}", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow("C3 - e: evento, q: salir", vista)
        else:
            fila += ["", "", "", "", "", "", "", ""]
        tecla = cv2.waitKey(1) & 0xFF
        if tecla == ord("e"):
            n_ev += 1; evento = f"E{n_ev}"
            print(f"[t={t:6.1f} s] evento {evento}")
        if ret and frame is not None and (t - ult_jpg >= CADA_JPG_S or evento):
            cv2.imwrite(os.path.join(dir_jpg, f"t{t:07.2f}{'_' + evento if evento else ''}.jpg"), frame)
            ult_jpg = t
        w.writerow(fila + [evento]); f.flush()
        if tecla == ord("q") or t >= DURACION_S:
            break
except KeyboardInterrupt:
    print("Interrumpido")
finally:
    cap.release(); cv2.destroyAllWindows(); f.close()
    print(f"CSV: {ruta_csv}\nJPG: {dir_jpg}")
