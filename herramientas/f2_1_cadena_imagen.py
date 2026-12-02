"""Fase 2.1 - Que entrega realmente el receptor de video a OpenCV.

Solo lee la camara; no se conecta al dron ni modifica nada.
1. Tamano por defecto (sin fijar resolucion, como calibracion.py).
2. Tamano con 640x480 forzado (como AUD-05 y percepcion.py).
3. Que resoluciones habituales acepta de verdad.
4. FPS reales medidos durante 10 s a 640x480.
Guarda un JPG de cada caso para comparar el encuadre (recorte o escalado).

Uso:  python -u herramientas/f2_1_cadena_imagen.py [indice]
Salida: resultados/fase2/f2_1_<fecha>.txt y JPG en la misma carpeta.
"""
import os, sys, time
import cv2

INDICE = int(sys.argv[1]) if len(sys.argv) > 1 else 0
fecha = time.strftime("%Y%m%d_%H%M%S")
dir_out = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "resultados", "fase2"))
os.makedirs(dir_out, exist_ok=True)
ruta_txt = os.path.join(dir_out, f"f2_1_{fecha}.txt")
salida = open(ruta_txt, "w", encoding="utf-8")


def log(texto):
    print(texto)
    salida.write(texto + "\n")
    salida.flush()


def abrir(ancho=None, alto=None):
    cap = cv2.VideoCapture(INDICE)
    if not cap.isOpened():
        sys.exit(f"No se pudo abrir la camara {INDICE}")
    if ancho:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    for _ in range(15):                       # descartar los primeros fotogramas
        ret, frame = cap.read()
    return cap, ret, frame


for s in range(5, 0, -1):                     # tiempo para colocarse antes de capturar
    print(f"Empieza en {s} s...")
    time.sleep(1)
log(f"Camara {INDICE}  fecha {fecha}  OpenCV {cv2.__version__}")

cap, ret, f = abrir()
log(f"1. Por defecto (sin fijar): backend {cap.getBackendName()}, "
    f"frame {f.shape[1]}x{f.shape[0] if ret else '?'}, FPS declarados {cap.get(cv2.CAP_PROP_FPS):.2f}")
if ret:
    cv2.imwrite(os.path.join(dir_out, f"f2_1_{fecha}_defecto_{f.shape[1]}x{f.shape[0]}.jpg"), f)
cap.release()

cap, ret, f = abrir(640, 480)
log(f"2. Forzado 640x480: frame {f.shape[1]}x{f.shape[0] if ret else '?'}")
if ret:
    cv2.imwrite(os.path.join(dir_out, f"f2_1_{fecha}_forzado_640x480.jpg"), f)
cap.release()

log("3. Resoluciones aceptadas (pedida -> obtenida):")
for w, h in [(320, 240), (640, 480), (720, 480), (720, 576), (800, 600), (1280, 720), (1920, 1080)]:
    cap, ret, f = abrir(w, h)
    obt = f"{f.shape[1]}x{f.shape[0]}" if ret else "sin imagen"
    log(f"   {w}x{h} -> {obt}  (FPS declarados {cap.get(cv2.CAP_PROP_FPS):.2f})")
    cap.release()

cap, ret, f = abrir(640, 480)
n, t0, dts, tl = 0, time.monotonic(), [], time.monotonic()
while time.monotonic() - t0 < 10.0:
    ret, f = cap.read()
    ahora = time.monotonic()
    if ret:
        n += 1
        dts.append(ahora - tl)
    tl = ahora
cap.release()
dur = time.monotonic() - t0
dts.sort()
log(f"4. FPS reales a 640x480 durante {dur:.1f} s: {n / dur:.2f}  "
    f"(intervalo mediano {1000 * dts[len(dts) // 2]:.1f} ms, maximo {1000 * dts[-1]:.1f} ms)")
log(f"Resultados en {dir_out}")
salida.close()
