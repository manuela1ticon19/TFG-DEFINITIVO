# -*- coding: utf-8 -*-
"""
Script actualizado para la Fase 1.3: Calibración Óptica Certificada
"""
import cv2
import numpy as np

# --- CONFIGURACIÓN DEL TABLERO ---
columnas = 9
filas = 6
criterios = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

objp = np.zeros((filas * columnas, 3), np.float32)
objp[:, :2] = np.mgrid[0:columnas, 0:filas].T.reshape(-1, 2)

puntos_3d = [] 
puntos_2d = [] 

num_camara = 0 
cap = cv2.VideoCapture(num_camara)
# BLINDAJE CONTRA EL LAG APLICADO A LA CALIBRACIÓN
cap.set(cv2.CAP_PROP_BUFFERSIZE, 1) 

capturas = 0
print("--- INICIANDO CALIBRACIÓN CERTIFICADA ---")
print("1. Usa un tablero impreso y PEGADO A UNA SUPERFICIE RÍGIDA (madera, cartón grueso).")
print("2. Pulsa 'c' para sacar fotos. Mueve el tablero cubriendo bordes y varíale la inclinación.")
print("3. Se requieren al menos 20 fotos válidas.")

while True:
    ret, frame = cap.read()
    if not ret: 
        print("Error: Pérdida de señal de vídeo.")
        break
        
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    ret_tablero, esquinas = cv2.findChessboardCorners(gray, (columnas, filas), None)
    
    frame_dibujado = frame.copy()
    
    if ret_tablero == True:
        cv2.drawChessboardCorners(frame_dibujado, (columnas, filas), esquinas, ret_tablero)
        cv2.putText(frame_dibujado, "TABLERO OK - Pulsa 'c' para FOTO", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    else:
        cv2.putText(frame_dibujado, "Buscando tablero...", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        
    cv2.putText(frame_dibujado, f"Fotos: {capturas}/20", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
    cv2.imshow('Calibracion RunCam (MRE)', frame_dibujado)
    
    tecla = cv2.waitKey(1) & 0xFF
    
    if tecla == ord('c') and ret_tablero == True:
        esquinas_refinadas = cv2.cornerSubPix(gray, esquinas, (11, 11), (-1, -1), criterios)
        puntos_3d.append(objp)
        puntos_2d.append(esquinas_refinadas)
        capturas += 1
        print(f"Foto {capturas} guardada. Varía la posición y el ángulo del tablero...")
        
    elif tecla == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()

# --- CÁLCULO FINAL Y AUDITORÍA MATEMÁTICA ---
if capturas >= 15: 
    print("\nProcesando fotogramas y calculando matrices...")
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(puntos_3d, puntos_2d, gray.shape[::-1], None, None)
    
    # Validación Científica: Error de Reproyección (MRE)
    mean_error = 0
    for i in range(len(puntos_3d)):
        imgpoints2, _ = cv2.projectPoints(puntos_3d[i], rvecs[i], tvecs[i], mtx, dist)
        
        # BLINDAJE DE DATOS PARA OPENCV 5.x
        pts_reales = puntos_2d[i].reshape(-1, 2).astype(np.float32)
        pts_proyectados = imgpoints2.reshape(-1, 2).astype(np.float32)
        
        # Cálculo de distancia euclidiana L2
        error = cv2.norm(pts_reales, pts_proyectados, cv2.NORM_L2) / len(pts_proyectados)
        mean_error += error

    MRE = mean_error / len(puntos_3d)
    
    print("\n================ RESULTADOS ================")
    print(f"Error de Reproyección Medio (MRE): {MRE:.4f} píxeles")
    
    if MRE < 0.5:
        np.savez("calibracion_runcam.npz", mtx=mtx, dist=dist)
        print("¡CERTIFICACIÓN EXITOSA! MRE inferior a 0.5.")
        print("El archivo 'calibracion_runcam.npz' ha sido reemplazado y blindado matemáticamente.")
    else:
        print("ADVERTENCIA CRÍTICA: Error superior a 0.5. El modelo matemático NO ES VÁLIDO.")
        print("Causa probable: Tablero ondulado, desenfoque o destellos de luz.")
        print("Por seguridad, el archivo .npz defectuoso NO se ha guardado. Repite la prueba.")
else:
    print(f"\nCalibración cancelada. Se tomaron {capturas} fotos, el mínimo analítico exigido es 15.")