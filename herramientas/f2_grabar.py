"""Fase 2 - Graba la imagen limpia de la camara, sin anotaciones, para analizarla despues.

Abre la camara como AUD-05 (indice, 640x480, buffer 1). Guarda video sin perdidas
(FFV1) y un CSV con el instante de cada fotograma. No se conecta al dron.

Uso:  python -u herramientas/f2_grabar.py ETIQUETA [duracion_s] [indice]
      ETIQUETA describe la toma, p. ej. d093  (distancia medida 93 cm)
Salida: resultados/fase2/grab_<ETIQUETA>_<fecha>.avi y .csv
Analisis: python procesar_offline.py resultados/fase2/grab_....avi
"""
import csv, os, sys, time
import cv2

if len(sys.argv) < 2:
    sys.exit(__doc__)
ETIQUETA = sys.argv[1]
DURACION_S = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
INDICE = int(sys.argv[3]) if len(sys.argv) > 3 else 0

dir_out = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "resultados", "fase2"))
os.makedirs(dir_out, exist_ok=True)
base = os.path.join(dir_out, f"grab_{ETIQUETA}_{time.strftime('%Y%m%d_%H%M%S')}")

cap = cv2.VideoCapture(INDICE)
if not cap.isOpened():
    sys.exit(f"No se pudo abrir la camara {INDICE}")
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

for s in range(5, 0, -1):                      # tiempo para apartarse de la escena
    print(f"Graba en {s} s...")
    t_fin = time.monotonic() + 1.0
    while time.monotonic() < t_fin:             # leer mientras tanto: vista previa y buffer vacio
        ret, f = cap.read()
        if ret:
            cv2.imshow("Vista previa (no se graba)", f)
        cv2.waitKey(1)
cv2.destroyAllWindows()

ret, f = cap.read()
if not ret:
    sys.exit("La camara no entrega imagen")
alto, ancho = f.shape[:2]
video = cv2.VideoWriter(base + ".avi", cv2.VideoWriter_fourcc(*"FFV1"), 30.0, (ancho, alto))
if not video.isOpened():
    sys.exit("No se pudo crear el video FFV1")

print(f"GRABANDO {DURACION_S:.0f} s  ({ancho}x{alto})  - no te pongas delante")
n, fallos, t0 = 0, 0, time.monotonic()
with open(base + ".csv", "w", newline="", encoding="utf-8") as fcsv:
    w = csv.writer(fcsv)
    w.writerow(["frame", "t_s", "ret"])
    while time.monotonic() - t0 < DURACION_S:
        ret, f = cap.read()
        t = time.monotonic() - t0
        if ret:
            video.write(f)
            w.writerow([n, f"{t:.4f}", 1])
            n += 1
        else:
            fallos += 1
            w.writerow(["", f"{t:.4f}", 0])
cap.release()
video.release()
print(f"Fin: {n} fotogramas ({n / DURACION_S:.1f} FPS), lecturas fallidas {fallos}")
print(f"Video: {base}.avi")
