# -*- coding: utf-8 -*-
"""Percepción visual ArUco: calibración, detección, validación y estimación temporal.

Extraído y adaptado de AUD-05_v5.22_vision_externa_candidata.py. Solo depende de
OpenCV y NumPy: no contiene comunicación con el autopiloto ni órdenes de control.
Unidades: cm, segundos y píxeles. Umbrales: valores de diseño preliminares.

Fase 3, P3 (2026-12-02): D-2, pérdida de vídeo (gris medio < 60 o diferencia media con el
fotograma anterior > 20 → PERDIDA_VIDEO, sin detección) y D-5, Z válida solo con el centro
del marcador a <= 25° del eje óptico en horizontal (RECHAZO_ANGULO). Ambos cuentan como
observación no válida.

Fase 4, 4.2 (2026-12-04): imagen congelada (iguales_max; AUD-05 usa 3): el 5.º fotograma
idéntico seguido es PERDIDA_VIDEO (congelada). Desactivado por defecto.
"""
import hashlib
from dataclasses import dataclass, field
from enum import Enum
from importlib import metadata

import cv2
import numpy as np

RESOLUCION_CALIBRADA = (640, 480)  # (ancho, alto)
LADO_REAL_CM = 35.8
ID_ARUCO_OBJETIVO = 0


def validar_escalar_real_finito(valor, nombre):
    if isinstance(valor, (bool, np.bool_)) or not isinstance(
            valor, (int, float, np.integer, np.floating)):
        raise ValueError(f"'{nombre}' debe ser un número real.")
    try:
        valor = float(valor)
    except OverflowError:
        raise ValueError(f"'{nombre}' está fuera de rango.") from None
    if not np.isfinite(valor):
        raise ValueError(f"'{nombre}' debe ser finito.")
    return valor


def _positivo(valor, nombre):
    valor = validar_escalar_real_finito(valor, nombre)
    if valor <= 0.0:
        raise ValueError(f"'{nombre}' debe ser estrictamente positivo.")
    return valor


def _entero(valor, nombre, minimo, maximo=None):
    if isinstance(valor, (bool, np.bool_)) or not isinstance(valor, (int, np.integer)):
        raise ValueError(f"'{nombre}' debe ser un entero.")
    if valor < minimo or (maximo is not None and valor > maximo):
        raise ValueError(f"'{nombre}' está fuera de rango.")
    return int(valor)


# ---------------------------------------------------------------- Calibración
@dataclass(frozen=True)
class Calibracion:
    mtx: np.ndarray
    dist: np.ndarray
    sha256: str


def cargar_calibracion(ruta):
    """Carga el .npz real. Sin matriz de respaldo: si falta o no es válido, falla."""
    try:
        with open(ruta, "rb") as f:
            sha = hashlib.sha256(f.read()).hexdigest()
        with np.load(ruta, allow_pickle=False) as datos:
            mtx = np.asarray(datos["mtx"], dtype=np.float64)
            dist = np.asarray(datos["dist"], dtype=np.float64)
    except Exception as e:
        raise ValueError(f"No se puede leer la calibración '{ruta}': {e}") from e
    ancho, alto = RESOLUCION_CALIBRADA
    if not (
        mtx.shape == (3, 3) and dist.size == 5
        and np.all(np.isfinite(mtx)) and np.all(np.isfinite(dist))
        and np.allclose(mtx[2], [0.0, 0.0, 1.0], rtol=0.0, atol=1e-6)
        and mtx[0, 0] > 50.0 and mtx[1, 1] > 50.0
        and 0.2 * ancho <= mtx[0, 2] <= 0.8 * ancho
        and 0.2 * alto <= mtx[1, 2] <= 0.8 * alto
    ):
        raise ValueError(f"Calibración no válida: '{ruta}'")
    return Calibracion(mtx, dist, sha)


# ------------------------------------------------------------------ Detección
def paquetes_opencv():
    """Distribuciones de OpenCV instaladas; más de una comparten cv2 y entran en conflicto."""
    nombres = ("opencv-python", "opencv-contrib-python",
               "opencv-python-headless", "opencv-contrib-python-headless")
    encontrados = []
    for nombre in nombres:
        try:
            encontrados.append(f"{nombre}=={metadata.version(nombre)}")
        except metadata.PackageNotFoundError:
            pass
    return encontrados


def crear_detector_aruco():
    if not hasattr(getattr(cv2, "aruco", None), "ArucoDetector"):
        raise RuntimeError(
            "OpenCV sin cv2.aruco.ArucoDetector; instale requirements.txt en un entorno "
            f"limpio (paquetes OpenCV detectados: {paquetes_opencv() or 'ninguno'}).")
    parametros = cv2.aruco.DetectorParameters()
    # Sin refinado, las esquinas a resolución de píxel sobreestiman Z a larga distancia.
    parametros.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), parametros)


def puntos_marcador(lado_cm):
    m = _positivo(lado_cm, "lado_cm") / 2.0
    return np.array([[-m, m, 0], [m, m, 0], [m, -m, 0], [-m, -m, 0]], dtype=np.float32)


def seleccionar_marcador_objetivo(esquinas, ids, id_objetivo):
    """Devuelve (esquinas 4x2 | None, motivo)."""
    if ids is None or len(ids) == 0:
        return None, "ARUCO_NO_DETECTADO"
    coincidencias = np.flatnonzero(np.asarray(ids).reshape(-1) == id_objetivo)
    if coincidencias.size == 0:
        return None, f"ID_OBJETIVO_NO_DETECTADO ({id_objetivo})"
    try:
        objetivo = np.asarray(esquinas[coincidencias[0]], np.float32).reshape(4, 2)
    except (IndexError, TypeError, ValueError):
        return None, "RECHAZO_ESQUINAS_INVALIDAS"
    if not np.all(np.isfinite(objetivo)):
        return None, "RECHAZO_ESQUINAS_INVALIDAS"
    return objetivo, "OK"


def validar_frame(frame):
    if not isinstance(frame, np.ndarray) or frame.size == 0:
        return "FRAME_NO_DISPONIBLE"
    if frame.ndim != 3 or frame.shape[2] != 3 or frame.dtype != np.uint8:
        return "FRAME_NO_ES_BGR_UINT8"
    alto, ancho = frame.shape[:2]
    if (ancho, alto) != RESOLUCION_CALIBRADA:
        return f"RESOLUCION_INCORRECTA ({ancho}x{alto})"
    return "OK"


# ----------------------------------------------------------------- Validación
class ValidadorVisual:
    """Tres capas: geometría (MRE), rango y cinemática con el dt real.

    El MRE mide la consistencia entre las cuatro esquinas y la pose ajustada a esas
    mismas esquinas. Un valor bajo no garantiza que la detección, el ID, el lado del
    marcador o la distancia sean correctos (un lado erróneo escala Z sin cambiar el
    MRE). Es una condición necesaria, no suficiente.
    """

    def __init__(self, limite_mre=8.0, z_min=20.0, z_max=250.0, vel_max_cm_s=1200.0,
                 angulo_max_deg=25.0):
        # 1200 cm/s equivale a los 40 cm por frame a 30 FPS del diseño original.
        # D-5 (Fase 2): Z válida solo con el centro del marcador a <= 25° del eje óptico
        # en horizontal; fuera, la Z se sobreestima (+4 % a 45°, +8,6 % a 49°).
        self.limite_mre = _positivo(limite_mre, "limite_mre")
        self.z_min = _positivo(z_min, "z_min")
        self.z_max = _positivo(z_max, "z_max")
        self.vel_max_cm_s = _positivo(vel_max_cm_s, "vel_max_cm_s")
        self.angulo_max_deg = _positivo(angulo_max_deg, "angulo_max_deg")
        if self.z_min >= self.z_max:
            raise ValueError("Se requiere z_min < z_max.")
        if self.angulo_max_deg >= 90.0:
            raise ValueError("Se requiere angulo_max_deg < 90.")

    def auditar(self, z, mre, z_anterior=None, dt=None, x=None):
        """x: desplazamiento horizontal del centro del marcador en la cámara (cm), para D-5.
        Si es None no se comprueba el ángulo (uso aislado del validador)."""
        try:
            z = validar_escalar_real_finito(z, "z")
            mre = validar_escalar_real_finito(mre, "mre")
            if x is not None:
                x = validar_escalar_real_finito(x, "x")
        except ValueError as e:
            return False, f"RECHAZO_MEDIDA_INVALIDA ({e})"
        if mre < 0.0:
            return False, "RECHAZO_MEDIDA_INVALIDA ('mre' negativo)"
        if mre > self.limite_mre:
            return False, f"RECHAZO_MRE ({mre:.1f}px)"
        if not self.z_min <= z <= self.z_max:
            return False, f"RECHAZO_RANGO ({z:.1f}cm)"
        if x is not None:
            angulo = float(np.degrees(np.arctan2(abs(x), z)))
            if angulo > self.angulo_max_deg:
                return False, f"RECHAZO_ANGULO ({angulo:.1f}deg)"
        if z_anterior is not None:
            try:
                salto = abs(z - validar_escalar_real_finito(z_anterior, "z_anterior"))
                dt = _positivo(dt, "dt")
            except ValueError as e:
                return False, f"RECHAZO_REFERENCIA_INVALIDA ({e})"
            if salto > self.vel_max_cm_s * dt + 1e-9:
                return False, f"RECHAZO_CINEMATICO ({salto:.1f}cm en {dt:.3f}s)"
        return True, "OK"


# ----------------------------------------------------------------- Estimación
class FiltroKalmanCinematico:
    """Posición-velocidad en Z, con actualización de covarianza de Joseph.

    Tras reiniciar, la posición tiene la varianza de la medida y la velocidad es
    desconocida: var_vel_inicial = (30 cm/s)^2, valor preliminar. Q integra ambos ruidos
    en dt, de modo que predecir un intervalo entero o troceado da el mismo resultado.
    Una operación inválida lanza ValueError sin modificar el estado.
    var_vel = 20 (Fase 4, intento 9 en SITL): con 0.05, tras un tramo quieto el filtro
    iba ~0,7 s y hasta 29 cm por detrás al arrancar la aproximación y el lazo oscilaba
    entre 54 y 122 cm. En los vídeos de Fase 2 el ruido de Z_Est sube como mucho 0,013 cm.
    """

    def __init__(self, var_pos=0.1, var_vel=20.0, var_medida=8.0, var_vel_inicial=900.0,
                 dt_max=0.5):
        self.vp = validar_escalar_real_finito(var_pos, "var_pos")
        self.vv = validar_escalar_real_finito(var_vel, "var_vel")
        if self.vp < 0.0 or self.vv < 0.0:
            raise ValueError("Las varianzas de proceso no pueden ser negativas.")
        self.R = np.array([[_positivo(var_medida, "var_medida")]])
        self.vv0 = _positivo(var_vel_inicial, "var_vel_inicial")
        self.dt_max = _positivo(dt_max, "dt_max")
        self.H = np.array([[1.0, 0.0]])
        self.descartar()

    @property
    def activo(self):
        return self.X is not None

    def descartar(self):
        self.X = self.P = None

    def reiniciar(self, z):
        self._asignar(np.array([[_positivo(z, "z")], [0.0]]),
                      np.diag([self.R[0, 0], self.vv0]))

    def predecir(self, dt):
        self._exigir_activo()
        dt = _positivo(dt, "dt")
        if dt >= self.dt_max:
            raise ValueError(f"dt={dt:.3f}s alcanza el máximo de {self.dt_max:.3f}s.")
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = np.array([[self.vp * dt + self.vv * dt**3 / 3, self.vv * dt**2 / 2],
                      [self.vv * dt**2 / 2, self.vv * dt]])
        self._asignar(F @ self.X, F @ self.P @ F.T + Q)

    def corregir(self, z):
        self._exigir_activo()
        z = _positivo(z, "z")
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T / S[0, 0]
        X = self.X + K @ (np.array([[z]]) - self.H @ self.X)
        A = np.eye(2) - K @ self.H
        self._asignar(X, A @ self.P @ A.T + K @ self.R @ K.T)

    def _exigir_activo(self):
        if not self.activo:
            raise ValueError("El filtro no está inicializado.")

    def _asignar(self, X, P):
        if not (np.all(np.isfinite(X)) and np.all(np.isfinite(P)) and X[0, 0] > 0.0):
            raise ValueError("Estado estimado no físico o no finito.")
        self.X, self.P = X, 0.5 * (P + P.T)


# --------------------------------------------------------- Estado de percepción
class EstadoPercepcion(Enum):
    BUSQUEDA = 1    # sin referencia
    VALIDACION = 2  # acumulando observaciones válidas (inicial o tras una pérdida)
    ESTABLE = 3     # referencia visual validada
    DEGRADADA = 4   # pérdida breve: solo predicción hasta agotar el watchdog


class GestorPercepcion:
    """Calidad de la referencia visual; no representa modos ni órdenes de vuelo.

    Criterio único: solo ESTABLE es referencia validada, y siempre se llega a ella con
    frames_req observaciones válidas consecutivas. Desde DEGRADADA, la primera válida
    inicia una VALIDACION nueva; si se interrumpe, se vuelve a BUSQUEDA.
    """

    def __init__(self, frames_req=10, timeout_s=0.5, max_dt_validacion_s=0.25):
        # Mínimo 2: una única detección nunca puede validar la referencia.
        self.frames_req = _entero(frames_req, "frames_req", 2)
        self.timeout_s = _positivo(timeout_s, "timeout_s")
        self.max_dt_validacion_s = _positivo(max_dt_validacion_s, "max_dt_validacion_s")
        self.descartar()

    @property
    def referencia_valida(self):
        return self.estado == EstadoPercepcion.ESTABLE

    def descartar(self):
        self.estado = EstadoPercepcion.BUSQUEDA
        self.consecutivos = 0
        self.t_ultima = None

    def comprobar_tiempo(self, t):
        """Antes de observar: caduca la referencia anterior si es demasiado antigua."""
        if self.t_ultima is None:
            return
        edad = t - self.t_ultima
        if edad + 1e-6 >= self.timeout_s or (
                self.estado == EstadoPercepcion.VALIDACION
                and edad > self.max_dt_validacion_s + 1e-6):
            self.descartar()

    def registrar(self, valida, t):
        if valida:
            self.t_ultima = validar_escalar_real_finito(t, "t")
            self.consecutivos += 1
            self.estado = (EstadoPercepcion.ESTABLE if self.consecutivos >= self.frames_req
                           else EstadoPercepcion.VALIDACION)
        else:
            self.consecutivos = 0
            if self.estado == EstadoPercepcion.VALIDACION:
                self.descartar()
            elif self.estado == EstadoPercepcion.ESTABLE:
                self.estado = EstadoPercepcion.DEGRADADA


# ------------------------------------------------------------------- Procesador
@dataclass
class Resultado:
    t: float = None          # None si el timestamp se rechaza
    dt: float = None
    valida: bool = False
    motivo: str = "OK"
    ids: list = field(default_factory=list)
    esquinas: np.ndarray = None
    x: float = None          # pose del marcador en el marco de la cámara
    y: float = None
    z: float = None          # también se conserva en las medidas rechazadas
    rvec: np.ndarray = None
    mre: float = None
    estado: EstadoPercepcion = EstadoPercepcion.BUSQUEDA
    referencia_valida: bool = False  # solo ESTABLE con medida válida en este frame
    transicion: str = ""
    consecutivos: int = 0
    edad: float = None       # tiempo desde la última observación válida
    origen_est: str = ""     # MEDIDA (reinicio), CORREGIDA o PREDICHA (sin medida)
    z_est: float = None
    v_est: float = None
    var_z: float = None


class ProcesadorVision:
    def __init__(self, calibracion, lado_cm=LADO_REAL_CM, id_objetivo=ID_ARUCO_OBJETIVO,
                 validador=None, kalman=None, gestor=None, detector=None,
                 gris_min=60.0, dif_max=20.0, iguales_max=None):
        # D-2 (Fase 2, C3): el ruido de pérdida de vídeo llega con ret=True. Imagen real:
        # gris medio 123-125, diferencia con el anterior 2,5-7; ruido: 25-30 y 30-33.
        # Imagen congelada (Fase 4, vuelo C en SITL): la captura sigue entregando el mismo
        # fotograma y la medida parece válida. En las 20 grabaciones de Fase 2, el 4,5 % de
        # los fotogramas es idéntico al anterior, como mucho 2 seguidos. Con iguales_max = 3
        # (lo que usa AUD-05), el 4.º idéntico seguido (5 fotogramas iguales, ~0,17 s) es
        # pérdida. None (por defecto) lo desactiva: las pruebas sintéticas repiten imágenes.
        self.gris_min = _positivo(gris_min, "gris_min")
        self.dif_max = _positivo(dif_max, "dif_max")
        self.iguales_max = None if iguales_max is None else _entero(iguales_max, "iguales_max", 1, 1000)
        self.iguales_seguidos = 0
        self.gris_anterior = None
        self.cal = calibracion
        self.puntos_3d = puntos_marcador(lado_cm)
        self.id_objetivo = _entero(id_objetivo, "id_objetivo", 0, 49)
        self.validador = validador or ValidadorVisual()
        self.kalman = kalman or FiltroKalmanCinematico()
        self.gestor = gestor or GestorPercepcion()
        self.detector = detector or crear_detector_aruco()
        self.t_anterior = None
        self.z_anterior = None

    def procesar(self, frame, t):
        """Procesa un frame. Nunca lanza por datos inválidos: los rechaza con un motivo.

        Un timestamp inválido o no creciente no actualiza el reloj ni produce estimación
        y cuenta como observación no válida (interrumpe la racha de validación).
        """
        estados = [self.gestor.estado]
        try:
            t = validar_escalar_real_finito(t, "t")
            if self.t_anterior is not None and t <= self.t_anterior:
                raise ValueError("no creciente")
        except ValueError as e:
            r = Resultado(motivo=f"RECHAZO_TIMESTAMP ({e})")
            self.gestor.registrar(False, None)
            self._limpiar_si_busqueda()
            return self._cerrar(r, estados)

        r = Resultado(t=t, dt=None if self.t_anterior is None else t - self.t_anterior)
        self.t_anterior = t
        self.gestor.comprobar_tiempo(t)
        estados.append(self.gestor.estado)
        self._limpiar_si_busqueda()
        try:
            self._observar(frame, r)
        except Exception as e:  # cualquier fallo de visión cuenta como pérdida
            r.valida = False
            r.motivo = f"EXCEPCION_VISION ({type(e).__name__}: {' '.join(str(e).split())})"
        self.gestor.registrar(r.valida, t)
        self._limpiar_si_busqueda()
        try:
            self._estimar(r)
        except ValueError as e:
            # Estimación inutilizable: se descarta la referencia completa.
            if r.valida:
                r.valida, r.motivo = False, f"RECHAZO_ESTIMACION ({e})"
            r.origen_est, r.z_est, r.v_est, r.var_z = "", None, None, None
            self.gestor.descartar()
            self._limpiar_si_busqueda()
        if self.gestor.t_ultima is not None:
            r.edad = t - self.gestor.t_ultima
        return self._cerrar(r, estados)

    def _cerrar(self, r, estados):
        r.estado = self.gestor.estado
        r.consecutivos = self.gestor.consecutivos
        r.referencia_valida = self.gestor.referencia_valida and r.valida
        camino = []
        for e in [*estados, r.estado]:
            if not camino or camino[-1] != e.name:
                camino.append(e.name)
        r.transicion = "->".join(camino) if len(camino) > 1 else ""
        return r

    def _limpiar_si_busqueda(self):
        if self.gestor.estado == EstadoPercepcion.BUSQUEDA:
            self.z_anterior = None
            self.kalman.descartar()

    def _observar(self, frame, r):
        r.motivo = validar_frame(frame)
        if r.motivo != "OK":
            return
        gris = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # D-2: pérdida de vídeo (gris medio bajo o cambio brusco respecto al anterior).
        # Se descartan las detecciones del fotograma y cuenta como pérdida (D-1).
        anterior, self.gris_anterior = self.gris_anterior, gris
        media = float(gris.mean())
        dif = (float(cv2.absdiff(gris, anterior).mean())
               if anterior is not None and anterior.shape == gris.shape else None)
        if media < self.gris_min or (dif is not None and dif > self.dif_max):
            texto_dif = "-" if dif is None else f"{dif:.1f}"
            r.motivo = f"PERDIDA_VIDEO (gris {media:.1f}, dif {texto_dif})"
            return
        self.iguales_seguidos = self.iguales_seguidos + 1 if dif == 0.0 else 0
        if self.iguales_max is not None and self.iguales_seguidos > self.iguales_max:
            r.motivo = f"PERDIDA_VIDEO (congelada, {self.iguales_seguidos + 1} fotogramas iguales)"
            return
        esquinas, ids, _ = self.detector.detectMarkers(gris)
        r.ids = [] if ids is None else [int(i) for i in np.asarray(ids).reshape(-1)]
        r.esquinas, r.motivo = seleccionar_marcador_objetivo(esquinas, ids, self.id_objetivo)
        if r.esquinas is None:
            return
        ok, rvec, tvec = cv2.solvePnP(self.puntos_3d, r.esquinas, self.cal.mtx, self.cal.dist)
        if not ok or not (np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
            r.motivo = "RECHAZO_SOLVEPNP"
            return
        proyectados, _ = cv2.projectPoints(
            self.puntos_3d, rvec, tvec, self.cal.mtx, self.cal.dist)
        r.mre = float(np.mean(np.linalg.norm(
            r.esquinas - proyectados.reshape(4, 2), axis=1)))
        r.rvec = rvec.reshape(3)
        r.x, r.y, r.z = (float(v) for v in tvec.reshape(3))
        dt = None if self.z_anterior is None else r.t - self.gestor.t_ultima
        r.valida, r.motivo = self.validador.auditar(r.z, r.mre, self.z_anterior, dt, x=r.x)

    def _estimar(self, r):
        if r.valida:
            self.z_anterior = r.z
            if self.gestor.consecutivos == 1:
                # Inicio de validación, también tras DEGRADADA: no se mezcla la predicción
                # anterior a la pérdida con una medida aún sin confirmar.
                self.kalman.reiniciar(r.z)
                r.origen_est = "MEDIDA"
            else:
                self.kalman.predecir(r.dt)
                self.kalman.corregir(r.z)
                r.origen_est = "CORREGIDA"
        elif self.kalman.activo:
            self.kalman.predecir(r.dt)
            r.origen_est = "PREDICHA"
        if self.kalman.activo:
            r.z_est, r.v_est = (float(v) for v in self.kalman.X[:, 0])
            r.var_z = float(self.kalman.P[0, 0])
