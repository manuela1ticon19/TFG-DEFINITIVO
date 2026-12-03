"""C3 - Que entrega OpenCV cuando se pierde el video analogico (R-57).

Abre la camara como AUD-05 (VideoCapture(indice), 640x480, buffer 1) y
registra, fotograma a fotograma, lo que devuelve cap.read(). No se conecta
al dron, no envia nada y no importa AUD-05.

Uso:   python -u herramientas/c3_opencv_perdida_video.py [indice] [duracion_s]
Teclas en la ventana:  e = marcar evento (apagado/encendido)   q = terminar

Salida en resultados/:
  c3_opencv_<fecha>.csv     una fila por llamada a cap.read()
  c3_frames_<fecha>/        un JPG cada 5 s y en cada evento
  c3_bloqueos_<fecha>.txt   vigilante de bloqueos y resumen final

Fase 3, P7 (R-06, 03/12/2026): un hilo vigilante avisa cuando una llamada a cap.read()
lleva mas de 0,5 s sin volver (el bucle principal no puede, porque esta dentro de ella),
lo registra y, si el bloqueo supera BLOQUEO_MAX_S (20 s), escribe el resumen y termina
el proceso. Las excepciones de cap.read() se registran en vez de abortar.
"""
import csv, os, sys, threading, time
import cv2
import numpy as np

INDICE = int(sys.argv[1]) if len(sys.argv) > 1 else 0          # AUD-05 usa 0
DURACION_S = float(sys.argv[2]) if len(sys.argv) > 2 else 240.0
RESOLUCION = (640, 480)                                        # RESOLUCION_CALIBRADA de AUD-05
CADA_JPG_S = 5.0
AVISO_BLOQUEO_S = 0.5      # = TIMEOUT_EMERGENCIA_S de AUD-05
BLOQUEO_MAX_S = 20.0

base = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "resultados")
fecha = time.strftime("%Y%m%d_%H%M%S")
ruta_csv = os.path.abspath(os.path.join(base, f"c3_opencv_{fecha}.csv"))
dir_jpg = os.path.abspath(os.path.join(base, f"c3_frames_{fecha}"))
ruta_bloq = os.path.abspath(os.path.join(base, f"c3_bloqueos_{fecha}.txt"))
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

# --- Vigilante de bloqueos de cap.read() (P7) ---
estado = {"lectura_desde": None, "bloqueos": [], "n_lecturas": 0, "n_false": 0, "n_exc": 0,
          "dt_max": 0.0, "primer_false": None, "primer_true_tras_false": None}
cerrojo = threading.Lock()
fb = open(ruta_bloq, "w", encoding="utf-8")

def anotar(texto):
    print(texto, flush=True)
    fb.write(texto + "\n"); fb.flush()

def resumen():
    with cerrojo:
        e = dict(estado)
    lineas = [f"Lecturas: {e['n_lecturas']} | ret=False: {e['n_false']} | excepciones: {e['n_exc']} | "
              f"dt_lectura max: {e['dt_max']:.3f} s",
              f"Primer ret=False en t={e['primer_false']} s | primer ret=True posterior en "
              f"t={e['primer_true_tras_false']} s",
              f"Lecturas de mas de {AVISO_BLOQUEO_S} s (inicio t, duracion s): "
              + (", ".join(f"({a:.1f}, {d:.2f})" for a, d in e['bloqueos']) or "ninguna")]
    for l in lineas:
        anotar("[RESUMEN] " + l)

def vigilante():
    avisado = None
    while True:
        time.sleep(0.1)
        with cerrojo:
            desde = estado["lectura_desde"]
        if desde is None:
            avisado = None
            continue
        bloq = time.monotonic() - desde
        if bloq > AVISO_BLOQUEO_S and (avisado is None or bloq - avisado >= 1.0):
            anotar(f"[VIGILANTE t={desde - t0:7.2f} s] cap.read() lleva {bloq:5.1f} s sin volver")
            avisado = bloq
        if bloq > BLOQUEO_MAX_S:
            with cerrojo:
                estado["bloqueos"].append((desde - t0, bloq))
            anotar(f"[VIGILANTE] cap.read() BLOQUEADO mas de {BLOQUEO_MAX_S:.0f} s: se termina el proceso.")
            resumen()
            fb.close(); f.flush()
            os._exit(3)

threading.Thread(target=vigilante, daemon=True).start()
try:
    while True:
        ta = time.monotonic()
        with cerrojo:
            estado["lectura_desde"] = ta
        try:
            ret, frame = cap.read()                   # puede bloquear: dt_lectura y el vigilante lo miden
        except Exception as exc:                      # se registra; no aborta la prueba
            ret, frame = False, None
            anotar(f"[t={time.monotonic() - t0:7.2f} s] EXCEPCION en cap.read(): {type(exc).__name__}: {exc}")
            with cerrojo:
                estado["n_exc"] += 1
        t = time.monotonic() - t0
        dt = time.monotonic() - ta
        with cerrojo:
            estado["lectura_desde"] = None
            estado["n_lecturas"] += 1
            estado["dt_max"] = max(estado["dt_max"], dt)
            if dt > AVISO_BLOQUEO_S:
                estado["bloqueos"].append((ta - t0, dt))
            if not ret:
                estado["n_false"] += 1
                if estado["primer_false"] is None:
                    estado["primer_false"] = round(t, 2)
            elif estado["primer_false"] is not None and estado["primer_true_tras_false"] is None:
                estado["primer_true_tras_false"] = round(t, 2)
        if dt > AVISO_BLOQUEO_S:
            anotar(f"[t={t:7.2f} s] cap.read() volvio tras {dt:.2f} s (ret={int(bool(ret))})")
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
            if not ret:
                time.sleep(0.01)                      # ret=False inmediato: no saturar el registro
        tecla = cv2.waitKey(1) & 0xFF
        if tecla == ord("e"):
            n_ev += 1; evento = f"E{n_ev}"
            anotar(f"[t={t:6.1f} s] evento {evento}")
        if ret and frame is not None and (t - ult_jpg >= CADA_JPG_S or evento):
            cv2.imwrite(os.path.join(dir_jpg, f"t{t:07.2f}{'_' + evento if evento else ''}.jpg"), frame)
            ult_jpg = t
        w.writerow(fila + [evento]); f.flush()
        if tecla == ord("q") or t >= DURACION_S:
            break
except KeyboardInterrupt:
    print("Interrumpido")
finally:
    resumen()
    cap.release(); cv2.destroyAllWindows(); f.close(); fb.close()
    print(f"CSV: {ruta_csv}\nJPG: {dir_jpg}\nBloqueos: {ruta_bloq}")
