"""Fase 2 - Calibracion de la camara comprobable y repetible.

- Abre la camara como AUD-05 (indice, 640x480, buffer 1).
- Tablero de 9x6 esquinas interiores (10x7 cuadros) de 2,5 cm de lado.
- Captura AUTOMATICA cuando el tablero esta quieto ~1 s y en una posicion nueva
  (tambien manual con la tecla c). Guarda cada foto LIMPIA en PNG.
- Muestra una cuadricula 3x3 con las fotos que han cubierto cada zona.
- q = terminar y calcular. NO toca calibracion_runcam.npz: guarda una
  calibracion nueva en su propia carpeta.

Uso:
  python -u herramientas/f2_calibrar.py                 captura y calcula
  python -u herramientas/f2_calibrar.py --desde CARPETA recalcula con las fotos guardadas
Salida: resultados/fase2/calib_<fecha>/  (img_XX.png, calibracion_nueva.npz, resumen.txt)
"""
import os, sys, time, glob
import cv2
import numpy as np

PATRON = (9, 6)          # esquinas interiores
CUADRO_CM = 2.5
INDICE = 0
QUIETO_PX = 3.0          # desplazamiento MEDIO maximo de las esquinas para considerar el tablero quieto
QUIETO_FRAMES = 15       # ~0,5 s a 30 FPS
NUEVA_PX = 60            # desplazamiento medio minimo respecto a fotos anteriores
CRIT = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK

objp = np.zeros((PATRON[0] * PATRON[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:PATRON[0], 0:PATRON[1]].T.reshape(-1, 2) * CUADRO_CM


def esquinas(gris):
    ok, c = cv2.findChessboardCorners(gris, PATRON, FLAGS)
    if not ok:
        return None
    # ventana de refinado menor que medio cuadro: con (11,11) fijo, en tableros pequenos
    # la busqueda abarcaba cuadros vecinos y las esquinas se iban al centro de los cuadros
    p = c.reshape(PATRON[1], PATRON[0], 2)
    lado = min(np.linalg.norm(np.diff(p, axis=1), axis=2).min(),
               np.linalg.norm(np.diff(p, axis=0), axis=2).min())
    w = int(max(2, min(11, lado * 0.4)))
    return cv2.cornerSubPix(gris, c, (w, w), (-1, -1), CRIT)


def celdas(c, ancho=640, alto=480):
    """Celdas 3x3 que contienen alguna esquina del tablero."""
    p = c.reshape(-1, 2)
    cx = np.clip((p[:, 0] * 3 // ancho).astype(int), 0, 2)
    cy = np.clip((p[:, 1] * 3 // alto).astype(int), 0, 2)
    return set(zip(cy, cx))


def calcular(lista_c, tam, carpeta, nombres):
    rms, mtx, dist, rv, tv = cv2.calibrateCamera([objp] * len(lista_c), lista_c, tam, None, None)
    errores = []
    for c, r, t in zip(lista_c, rv, tv):
        p, _ = cv2.projectPoints(objp, r, t, mtx, dist)
        errores.append(float(np.linalg.norm(p.reshape(-1, 2) - c.reshape(-1, 2), axis=1).mean()))
    np.savez(os.path.join(carpeta, "calibracion_nueva.npz"), mtx=mtx, dist=dist, rms=rms,
             tam=np.array(tam), n=len(lista_c), cuadro_cm=CUADRO_CM)
    cob = np.zeros((3, 3), int)
    for c in lista_c:
        for (f, k) in celdas(c, *tam):
            cob[f, k] += 1
    lineas = [
        f"Fotos: {len(lista_c)}  tamano {tam[0]}x{tam[1]}  cuadro {CUADRO_CM} cm  patron {PATRON}",
        f"RMS de calibrateCamera: {rms:.4f} px   MRE medio por foto: {np.mean(errores):.4f} px",
        f"fx {mtx[0,0]:.2f}  fy {mtx[1,1]:.2f}  cx {mtx[0,2]:.2f}  cy {mtx[1,2]:.2f}",
        f"dist {np.array2string(dist.ravel(), precision=5)}",
        "Cobertura 3x3 (fotos por zona, fila superior primero):",
        *["   " + "  ".join(f"{v:3d}" for v in fila) for fila in cob],
        "Error por foto (px):",
        *[f"   {n}: {e:.3f}" for n, e in zip(nombres, errores)],
    ]
    texto = "\n".join(lineas)
    print(texto)
    with open(os.path.join(carpeta, "resumen.txt"), "w", encoding="utf-8") as f:
        f.write(texto + "\n")
    print(f"\nGuardado en {carpeta}  (calibracion_runcam.npz NO se ha modificado)")


# --- Recalcular desde fotos guardadas ---
if len(sys.argv) > 2 and sys.argv[1] == "--desde":
    carpeta = os.path.abspath(sys.argv[2])
    nombres, lista = [], []
    for ruta in sorted(glob.glob(os.path.join(carpeta, "img_*.png"))):
        g = cv2.imread(ruta, cv2.IMREAD_GRAYSCALE)
        c = esquinas(g)
        if c is None:
            print(f"Sin tablero: {os.path.basename(ruta)} (se omite)")
            continue
        nombres.append(os.path.basename(ruta))
        lista.append(c)
        tam = g.shape[::-1]
    if len(lista) < 10:
        sys.exit("Menos de 10 fotos validas")
    calcular(lista, tam, carpeta, nombres)
    sys.exit(0)

# --- Captura ---
carpeta = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "resultados", "fase2",
                                       f"calib_{time.strftime('%Y%m%d_%H%M%S')}"))
os.makedirs(carpeta, exist_ok=True)
cap = cv2.VideoCapture(INDICE)
if not cap.isOpened():
    sys.exit("No se pudo abrir la camara")
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

lista, nombres = [], []
cob = np.zeros((3, 3), int)
historial = []           # esquinas de los ultimos fotogramas para medir quietud
flash = 0
print("Captura automatica al quedar quieto el tablero ~1 s en una posicion nueva. c = foto manual, q = terminar")
while True:
    ret, frame = cap.read()
    if not ret:
        print("Sin imagen de la camara")
        break
    alto, ancho = frame.shape[:2]
    gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    c = esquinas(gris)
    vista = frame.copy()

    quieto, nueva = False, False
    if c is not None:
        historial.append(c.reshape(-1, 2))
        historial = historial[-QUIETO_FRAMES:]
        quieto = (len(historial) == QUIETO_FRAMES and
                  max(np.linalg.norm(h - historial[-1], axis=1).mean() for h in historial) < QUIETO_PX)
        nueva = all(np.linalg.norm(c.reshape(-1, 2) - p.reshape(-1, 2), axis=1).mean() > NUEVA_PX
                    for p in lista)
        cv2.drawChessboardCorners(vista, PATRON, c, True)
    else:
        historial = []

    tecla = cv2.waitKey(1) & 0xFF
    if c is not None and ((quieto and nueva) or tecla == ord("c")):
        nombre = f"img_{len(lista) + 1:02d}.png"
        cv2.imwrite(os.path.join(carpeta, nombre), frame)        # foto limpia, sin dibujos
        lista.append(c)
        nombres.append(nombre)
        for (f, k) in celdas(c, ancho, alto):
            cob[f, k] += 1
        historial = []
        flash = 8
        print(f"Foto {len(lista)} guardada ({nombre})  zonas {sorted(celdas(c, ancho, alto))}")

    # cuadricula 3x3: verde >= 3 fotos, amarillo 1-2, rojo 0
    for f in range(3):
        for k in range(3):
            x0, y0 = k * ancho // 3, f * alto // 3
            col = (0, 200, 0) if cob[f, k] >= 3 else (0, 220, 220) if cob[f, k] else (0, 0, 255)
            cv2.rectangle(vista, (x0, y0), (x0 + ancho // 3 - 1, y0 + alto // 3 - 1), col, 1)
            cv2.putText(vista, str(cob[f, k]), (x0 + 6, y0 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
    estado = ("TABLERO NO DETECTADO" if c is None else
              "QUIETO - foto" if quieto and nueva else
              "mueve a otra posicion" if not nueva else "manten quieto...")
    cv2.putText(vista, f"Fotos {len(lista)}  {estado}", (10, alto - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    if flash:
        cv2.rectangle(vista, (0, 0), (ancho - 1, alto - 1), (255, 255, 255), 12)
        flash -= 1
    cv2.imshow("Calibracion F2 (q = terminar)", vista)
    if tecla == ord("q"):
        break

cap.release()
cv2.destroyAllWindows()
if len(lista) < 15:
    sys.exit(f"Solo {len(lista)} fotos; hacen falta al menos 15. Las fotos quedan en {carpeta}")
calcular(lista, (ancho, alto), carpeta, nombres)
