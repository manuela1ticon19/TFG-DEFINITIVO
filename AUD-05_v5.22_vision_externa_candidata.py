# -*- coding: utf-8 -*-
"""
AUD-05 v5.22 — CANDIDATA DE VISIÓN EXTERNA (NO CERTIFICADA PARA VUELO)
Documento anexo perteneciente al Trabajo de Fin de Grado: "Vuelo autónomo
y estable de dron en interiores mediante Pixhawk y visión artificial con
marcadores ARUCO".
Autora: Manuela Posada Londoño.
Grado en Ingeniería en Electrónica Industrial y Automática (UVa).

Implementa la corrección rigurosa de todas las incidencias detectadas en la
auditoría estática e integración:
- Eliminación y prevención de espacios no separables (\xa0).
- Propagación determinista y completa del motivo de rechazo visual/óptico.
- Política fail-closed estricta en verificación de rearme ante vehículo ausente.
- Control defensivo de excepciones en llamadas a OpenCV (cvtColor, detectMarkers, solvePnP).
- Sincronización coherente de estado, velocidad segura y órdenes tras fallo o emergencia.
- Validación formal de dimensiones y tipos antes de estimación de pose.

Revisión Fase 1 (2026-11-26): estados, intervención del piloto, disponibilidad y recuperación.
Mismos cuatro estados; sin autorizaciones ni interruptores nuevos.
- GUIDED -> ALT_HOLD/STABILIZE (SWC) es intervención voluntaria: retira el control sin
  enclavar y, en modo piloto, libera una emergencia que no sea de transporte. El control
  solo vuelve con una nueva selección de GUIDED y todas las condiciones de disponibilidad.
  La salida de GUIDED a otro modo (LAND, RTL, desconocido) sigue enclavando, con causa.
- Los cambios de modo ya no reinician la validación visual (cortaban la publicación y
  acababan en fallo de transporte al entrar en GUIDED o al salir en VALIDACION).
- evaluar_disponibilidad_control(): GUIDED, selección observada en la sesión, armado,
  system_status ACTIVE, configuración EKF/heartbeat/ekf_ok/posición y 10 poses. Se
  evalúa en cada ciclo y su pérdida en CONTROL_ACTIVO enclava; recuperarla no reanuda.
- En EMERGENCIA sin fallo de transporte se sigue procesando y publicando visión validada
  (navegación externa), nunca control.
- Un hueco de publicación reinicia el historial en vez de enclavar transporte.
- Tras un fallo de publicación se intenta la orden cero (antes se bloqueaba).
- Causa de emergencia conservada y registrada; 'r' sin enclavamiento no altera el estado;
  disponibilidad por defecto cerrada; primer ciclo sin medida de pausa; cero de cierre
  solo si el programa envió órdenes en la sesión.
Verificado solo con pruebas de software (--test) y main() con vehículo y cámara
simulados. No validado para vuelo; requiere SITL y banco sin hélices.

Revisión 2026-11-26 (b):
- R-01: máscara de la consigna 3559 -> 3527 (Vz activa a 0). Verificar en SITL con
  herramientas/sitl_consigna_aud05.py antes de cualquier prueba con el dron.
- actualizar_seleccion_guided(): la selección de GUIDED solo cuenta armado y se pierde al
  desarmar (rearmar en GUIDED, o 'r' en tierra, no reanudan sin nueva selección).
- El programa no ordena cambios de modo (sin LAND/RTL automáticos; VehicleMode retirado).
- AUD05_CONEXION permite conectar al SITL; por defecto udpin:0.0.0.0:14550.

Revisión Fase 3, P2 (D-4, 2026-12-02): la percepción se toma de percepcion.py, la
implementación de referencia medida en la Fase 2. Se retiran las copias locales del
detector, la selección de ID, el validador, el filtro de Kalman y la calibración antigua
escrita en el código (MTX/DIST_RUNCAM_CALIBRADA). AUD-05 usa de cada fotograma la medida
validada (r.valida, r.z) y la estimación filtrada (r.z_est); la FSM, la publicación al
EKF y el control siguen siendo de AUD-05. Efectos: refinado subpíxel de esquinas, filtro
cinemático con el dt real (1200 cm/s·dt; 40 cm a 30 FPS) y Kalman con predicción por
tiempo real. Sin calibración .npz válida no hay respaldo: el programa no arranca.
"""

# --- PARCHE DE COMPATIBILIDAD PARA PYTHON 3.10+ (DRONEKIT) ---
import collections
import collections.abc
collections.MutableMapping = collections.abc.MutableMapping
# -------------------------------------------------------------

import sys
import os
import tempfile
import time
from enum import Enum
import cv2
import numpy as np

import percepcion as pc  # D-4: implementación de referencia de la percepción

# Importación defensiva de librerías de vuelo (permite ejecutar --test sin hardware ni enlace)
try:
    from dronekit import connect  # El programa nunca cambia de modo (ni LAND ni RTL).
    from pymavlink import mavutil
    DRONEKIT_DISPONIBLE = True
except ImportError:
    DRONEKIT_DISPONIBLE = False

# ==========================================
# 1. CONSTANTES DE SEGURIDAD Y CONTROL
# ==========================================
DISTANCIA_OBJETIVO_CM = 80.0
MAX_VELOCIDAD = 0.30             # Límite máximo de velocidad longitudinal (m/s)
Kp_z = 0.008                     # Ganancia proporcional longitudinal ((m/s)/cm)
# Fase 4 (SITL, intento 11b): con 0.015 y ~0,7 s de retardo entre la orden y el movimiento,
# oscilación mantenida de 72-88 cm; 0.008 es estable en simulación. Hay que revisarla con el
# retardo medido en el dron real.
# Marcador, resolución e ID: los de percepcion.py (D-4), sin copias locales.
LADO_REAL_CM = pc.LADO_REAL_CM                # Lado real medido del marcador ArUco (cm)
RESOLUCION_CALIBRADA = pc.RESOLUCION_CALIBRADA  # (ancho, alto) de la calibración óptica
ID_ARUCO_OBJETIVO = pc.ID_ARUCO_OBJETIVO      # ID fijo autorizado
# Calibración: solo calibracion_runcam.npz (D-0), sin matriz de respaldo en el código.
NOMBRE_CALIBRACION = "calibracion_runcam.npz"

# --- PARÁMETROS DE LA MÁQUINA DE ESTADOS ---
FRAMES_VALIDACION_REQ = 10         # Fotogramas consecutivos válidos para validar visión
TIMEOUT_EMERGENCIA_S = 0.5         # D-1: pérdida de visión tolerada en CONTROL_ACTIVO (15 fotogramas)
MAX_DT_VALIDACION_S = 0.25         # Intervalo máximo admisible entre frames en VALIDACION
EPSILON_TIEMPO_S = 1e-6            # Tolerancia numérica IEEE 754
MAX_DT_CICLO_S = TIMEOUT_EMERGENCIA_S  # Pausa de ciclo inadmisible: enclavar emergencia

# Modos que el piloto selecciona con SWC (CH5: arriba STABILIZE, centro ALT_HOLD,
# abajo GUIDED). Pasar a uno de ellos es intervención voluntaria, no avería: retira
# el control externo sin enclavar. Los failsafes del .param de referencia llevan a
# otros modos (LAND/RTL), que siguen tratándose como incidencia.
MODOS_PILOTO = ("ALT_HOLD", "STABILIZE")
MODOS_NO_CONOCIDOS = (None, "", "DESCONOCIDO", "UNKNOWN")

# MAVLink SET_POSITION_TARGET_LOCAL_NED type_mask: consigna de VELOCIDAD (Vx, Vy, Vz).
# Ignora posición (bits 0-2), aceleración (bits 6-8), yaw (bit 10) y yaw-rate (bit 11);
# FORCE_SET (bit 9) desactivado. Vz NO se ignora: se ordena Vz = 0.
# ArduCopter 4.5.7 trata la velocidad como ignorada si CUALQUIERA de los bits 3-5 está
# activo; la máscara anterior (3559, Vz ignorada) llevaba a "input is not valid so stop"
# y la consigna no actuaba (R-01). 3527 equivale a la 4039 usada en el SITL del TFG
# anterior sin el bit FORCE_SET. Pendiente de verificar en SITL con este programa.
MAVLINK_TYPE_MASK_VELOCIDAD = 0b0000110111000111
MAVLINK_FRAME_VELOCIDAD = "MAV_FRAME_BODY_OFFSET_NED"

# Geometría y frecuencia de la visión externa. El rumbo y los offsets se leen del entorno.
ALTURA_CENTRO_ARUCO_M = 1.5
FRECUENCIA_VISION_MIN_HZ = 4.0
FRECUENCIA_VISION_OBJETIVO_HZ = 30.0
# D-1: el hueco de publicación tolerado es el mismo que la tolerancia a la pérdida de
# visión en CONTROL_ACTIVO (0,5 s); con 0,25 s la disponibilidad caía antes que la visión.
TIMEOUT_POSE_EXTERNA_S = TIMEOUT_EMERGENCIA_S
EKF_EXTERNAL_NAV_VALUE = 6


# ==========================================
# 2. FUNCIONES AUXILIARES DE VALIDACIÓN DEFENSIVA
# ==========================================
def validar_escalar_real_finito(valor, nombre_parametro):
    """Valida estrictamente que un valor sea un escalar real, finito y no booleano."""
    if isinstance(valor, (bool, np.bool_)):
        raise ValueError(f"Parámetro '{nombre_parametro}': no se admite tipo booleano.")
    if not isinstance(valor, (int, float, np.integer, np.floating)):
        raise ValueError(f"Parámetro '{nombre_parametro}': se requiere un tipo numérico real.")
    
    resultado = float(valor)
    if not np.isfinite(resultado):
        raise ValueError(f"Parámetro '{nombre_parametro}': el valor debe ser finito (recibido {valor}).")
    return resultado


def verificar_condiciones_rearme(vehiculo, calibracion_autorizada_ok, modo_simulacion=False):
    """
    Verifica de manera conservadora las condiciones externas de seguridad antes de autorizar el rearme.
    Aplica principio fail-closed estricto si el vehículo es None y no existe modo simulación explícito.
    """
    if vehiculo is None:
        if modo_simulacion:
            return {
                "enlace_verificado": True,
                "vehiculo_desarmado": True,
                "modo_verificado": True,
                "calibracion_autorizada": bool(calibracion_autorizada_ok),
                "autorizacion_operador": False,
                "transporte_verificado": False,
            }
        else:
            return {
                "enlace_verificado": False,
                "vehiculo_desarmado": False,
                "modo_verificado": False,
                "calibracion_autorizada": False,
                "autorizacion_operador": False,
                "transporte_verificado": False,
            }
    try:
        modo = vehiculo.mode.name if vehiculo.mode is not None else None
        heartbeat_reciente = (
            vehiculo.last_heartbeat is not None
            and float(vehiculo.last_heartbeat) < 2.0
        )
        return {
            "enlace_verificado": heartbeat_reciente,
            "vehiculo_desarmado": vehiculo.armed is False,
            "modo_verificado": modo is not None and modo != "UNKNOWN",
            "calibracion_autorizada": bool(calibracion_autorizada_ok),
            "autorizacion_operador": False,
            "transporte_verificado": False,
        }
    except Exception:
        return {
            "enlace_verificado": False,
            "vehiculo_desarmado": False,
            "modo_verificado": False,
            "calibracion_autorizada": False,
            "autorizacion_operador": False,
            "transporte_verificado": False,
        }


# ==========================================
# 3. MÁQUINA DE ESTADOS (FSM) Y ENUMS
# ==========================================
class EstadoVuelo(Enum):
    BUSQUEDA = 1        # Ascenso manual / espera inicial sin referencia previa
    VALIDACION = 2      # Marcador detectado, exigiendo 10 fotogramas consecutivos
    CONTROL_ACTIVO = 3  # Referencia visual validada (10 frames consecutivos superados)
    EMERGENCIA = 4      # Failsafe por pérdida de visión, bloqueo dt, cámara, óptica o transporte


class FSM_Seguridad:
    def __init__(self, frames_req=FRAMES_VALIDACION_REQ, timeout_s=TIMEOUT_EMERGENCIA_S,
                 max_dt_val_s=MAX_DT_VALIDACION_S):
        f_req = validar_escalar_real_finito(frames_req, "frames_req")
        t_out = validar_escalar_real_finito(timeout_s, "timeout_s")
        dt_v = validar_escalar_real_finito(max_dt_val_s, "max_dt_val_s")

        if f_req <= 0 or not float(f_req).is_integer():
            raise ValueError("frames_req debe ser un entero positivo.")
        if t_out <= 0.0:
            raise ValueError("timeout_s debe ser estrictamente positivo.")
        if dt_v <= 0.0:
            raise ValueError("max_dt_val_s debe ser estrictamente positivo.")

        self.estado = EstadoVuelo.BUSQUEDA
        self.frames_consecutivos = 0
        self.timeout_s = t_out
        self.frames_req = int(f_req)
        self.max_dt_val_s = dt_v
        self.ultimo_tiempo_visto = None
        self.tiempo_ciego = 0.0
        self.en_emergencia_latched = False
        self.en_fallo_transporte_latched = False  # Enclavamiento crítico de bus MAVLink
        self.causa_emergencia = None   # Causa conservada mientras dure el enclavamiento
        self.ultimo_evento = None      # Evento de modo del último paso (registro)

    @property
    def referencia_visual_validada(self):
        return self.estado == EstadoVuelo.CONTROL_ACTIVO and not self.en_fallo_transporte_latched and not self.en_emergencia_latched

    @property
    def en_hueco_vision(self):
        """D-1: en CONTROL_ACTIVO sin medida válida en este ciclo, dentro de la tolerancia."""
        return self.estado == EstadoVuelo.CONTROL_ACTIVO and self.tiempo_ciego > 0.0

    def reiniciar_a_busqueda(self):
        """Rearme operativo por cambio de modo. Preserva enclavamientos críticos."""
        self.frames_consecutivos = 0
        self.ultimo_tiempo_visto = None
        self.tiempo_ciego = 0.0
        if self.en_fallo_transporte_latched or self.en_emergencia_latched:
            self.estado = EstadoVuelo.EMERGENCIA
        else:
            self.estado = EstadoVuelo.BUSQUEDA
            self.en_emergencia_latched = False

    def rearmar_sistema_supervisado(self, *, autorizacion_operador, enlace_verificado, vehiculo_desarmado, modo_verificado, calibracion_autorizada, transporte_verificado):
        """
        Libera el enclavamiento únicamente si todas las condiciones de rearme han sido comprobadas.
        """
        condiciones = (
            autorizacion_operador,
            enlace_verificado,
            vehiculo_desarmado,
            modo_verificado,
            calibracion_autorizada,
            transporte_verificado,
        )
        # Rechazar valores truthy no booleanos (p. ej. 1, objetos o strings).
        if not all(valor is True for valor in condiciones):
            return False
        # Sin enclavamiento no hay nada que liberar: 'r' no debe reiniciar
        # VALIDACION ni CONTROL_ACTIVO (dejaba el publicador desincronizado).
        if not self.en_emergencia_latched:
            return False
        # Un fallo del transporte invalida la confianza en el canal de mando.
        # No se permite borrar ese enclavamiento desde el mismo proceso con
        # simples booleanos: requiere cerrar el proceso, reconectar y verificar
        # el enlace mediante procedimiento externo supervisado.
        if self.en_fallo_transporte_latched:
            return False
        self.en_fallo_transporte_latched = False
        self.en_emergencia_latched = False
        self.causa_emergencia = None
        self.estado = EstadoVuelo.BUSQUEDA
        self.frames_consecutivos = 0
        self.ultimo_tiempo_visto = None
        self.tiempo_ciego = 0.0
        return True

    def ceder_al_piloto(self):
        """
        Intervención voluntaria del piloto (modo de MODOS_PILOTO): retira el control
        externo sin tratarlo como avería y libera un enclavamiento de emergencia que
        no sea de transporte. No reanuda nada: el control solo puede volver tras una
        nueva selección de GUIDED y con todas las condiciones de disponibilidad.
        La validación visual en curso se conserva (es independiente del modo).
        Devuelve la causa liberada, o None si no había nada que ceder.
        """
        if self.en_fallo_transporte_latched:
            return None
        if not self.en_emergencia_latched and self.estado != EstadoVuelo.CONTROL_ACTIVO:
            return None
        causa_previa = self.causa_emergencia if self.en_emergencia_latched else "CONTROL_ACTIVO"
        self.en_emergencia_latched = False
        self.causa_emergencia = None
        self.estado = (
            EstadoVuelo.VALIDACION if self.frames_consecutivos > 0 else EstadoVuelo.BUSQUEDA
        )
        return causa_previa or "SIN_CAUSA_REGISTRADA"

    def forzar_emergencia(self, transporte_roto=False, causa=None):
        self.estado = EstadoVuelo.EMERGENCIA
        self.frames_consecutivos = 0
        transporte_previo = self.en_fallo_transporte_latched
        if not self.en_emergencia_latched or self.causa_emergencia is None:
            self.causa_emergencia = causa or "NO_ESPECIFICADA"
        elif transporte_roto and not transporte_previo and causa:
            self.causa_emergencia = f"{self.causa_emergencia}; {causa}"
        self.en_emergencia_latched = True
        if transporte_roto:
            self.en_fallo_transporte_latched = True
        return self.estado

    def _enclavar_desde_control(self, causa, dt_previo):
        self.forzar_emergencia(transporte_roto=False, causa=causa)
        self.tiempo_ciego = dt_previo
        return self.estado

    def _contar_medida(self, vision_valida, tiempo_actual, dt_previo):
        """Cuenta medidas válidas consecutivas (misma regla de huecos que VALIDACION)."""
        if vision_valida:
            self.ultimo_tiempo_visto = tiempo_actual
            self.tiempo_ciego = 0.0
            if self.frames_consecutivos == 0 or dt_previo > self.max_dt_val_s + EPSILON_TIEMPO_S:
                self.frames_consecutivos = 1
            else:
                self.frames_consecutivos = min(self.frames_req, self.frames_consecutivos + 1)
        else:
            self.frames_consecutivos = 0
            self.tiempo_ciego = dt_previo if self.ultimo_tiempo_visto is not None else 0.0

    def actualizar(self, vision_valida, tiempo_actual=None, navegacion_ekf_valida=False):
        """
        navegacion_ekf_valida representa la disponibilidad completa del sistema
        (modo, selección, armado, estado, EKF, enlace y poses publicadas). Por defecto
        es False: una llamada que no la proporcione no puede iniciar ni mantener control.
        """
        if self.en_fallo_transporte_latched:
            self.estado = EstadoVuelo.EMERGENCIA
            self.frames_consecutivos = 0
            return self.estado

        if tiempo_actual is None:
            tiempo_actual = time.monotonic()

        dt_previo = (
            max(0.0, tiempo_actual - self.ultimo_tiempo_visto)
            if self.ultimo_tiempo_visto is not None
            else 0.0
        )

        if self.en_emergencia_latched:
            # Enclavado: no hay control, pero se sigue contando la visión válida para
            # poder publicar navegación externa al EKF (la emergencia no debe retirar
            # la fuente de posición de la que depende mantener la consigna cero).
            self.estado = EstadoVuelo.EMERGENCIA
            self._contar_medida(vision_valida, tiempo_actual, dt_previo)
            return self.estado

        if (
            self.estado == EstadoVuelo.CONTROL_ACTIVO
            and self.ultimo_tiempo_visto is not None
            and dt_previo + EPSILON_TIEMPO_S >= self.timeout_s
        ):
            # D-1: 0,5 s sin medida válida (mismo criterio que percepcion, que a esa edad
            # descarta la referencia). Si venía de un hueco o este fotograma tampoco es
            # válido, es pérdida de visión; si no, una pausa del ciclo (watchdog).
            if not vision_valida or self.tiempo_ciego > 0.0:
                return self._enclavar_desde_control(
                    f"PERDIDA_VISION_EN_CONTROL ({dt_previo:.3f}s)", dt_previo)
            return self._enclavar_desde_control(f"WATCHDOG_FSM ({dt_previo:.3f}s)", dt_previo)

        if self.estado == EstadoVuelo.CONTROL_ACTIVO and not vision_valida:
            # D-1: pérdida breve tolerada. Se sigue en control con orden 0 (la decide
            # ejecutar_paso_logico); no se usa pose antigua. La disponibilidad se sigue
            # vigilando durante el hueco.
            self.tiempo_ciego = dt_previo
            if navegacion_ekf_valida is not True:
                return self._enclavar_desde_control("DISPONIBILIDAD_PERDIDA_EN_CONTROL", dt_previo)
            return self.estado

        if self.estado == EstadoVuelo.CONTROL_ACTIVO and navegacion_ekf_valida is not True:
            # La disponibilidad se vigila durante todo el control, no solo al entrar.
            return self._enclavar_desde_control("DISPONIBILIDAD_PERDIDA_EN_CONTROL", dt_previo)

        if vision_valida:
            self.ultimo_tiempo_visto = tiempo_actual
            self.tiempo_ciego = 0.0

            if self.estado in [EstadoVuelo.BUSQUEDA, EstadoVuelo.EMERGENCIA]:
                self.estado = EstadoVuelo.VALIDACION
                self.frames_consecutivos = 1
            elif self.estado == EstadoVuelo.VALIDACION:
                if dt_previo > self.max_dt_val_s + EPSILON_TIEMPO_S:
                    self.frames_consecutivos = 1
                else:
                    self.frames_consecutivos += 1
                if self.frames_consecutivos >= self.frames_req:
                    self.frames_consecutivos = self.frames_req
                    if navegacion_ekf_valida is True:
                        self.estado = EstadoVuelo.CONTROL_ACTIVO
                        self.en_emergencia_latched = False
            elif self.estado == EstadoVuelo.CONTROL_ACTIVO:
                self.frames_consecutivos = min(self.frames_req, self.frames_consecutivos + 1)
        else:
            self.frames_consecutivos = 0
            self.tiempo_ciego = dt_previo if self.ultimo_tiempo_visto is not None else 0.0
            if self.estado == EstadoVuelo.VALIDACION:
                self.estado = EstadoVuelo.BUSQUEDA

        return self.estado


# ==========================================
# 4-5. VALIDACIÓN Y ESTIMACIÓN: percepcion.ValidadorVisual y
#      percepcion.FiltroKalmanCinematico, a través de percepcion.ProcesadorVision (D-4).
# ==========================================


def enviar_velocidad_mavlink(vehiculo, vel_x, vel_y, vel_z):
    if not DRONEKIT_DISPONIBLE or vehiculo is None:
        raise RuntimeError("Conexión con vehículo no disponible o DroneKit inactivo.")
    frame_mavlink = getattr(mavutil.mavlink, MAVLINK_FRAME_VELOCIDAD, None)
    if frame_mavlink is None:
        raise RuntimeError(f"Marco MAVLink no disponible: {MAVLINK_FRAME_VELOCIDAD}")
    msg = vehiculo.message_factory.set_position_target_local_ned_encode(
        0, 0, 0, frame_mavlink,
        MAVLINK_TYPE_MASK_VELOCIDAD, 0, 0, 0, vel_x, vel_y, vel_z, 0, 0, 0, 0, 0)
    vehiculo.send_mavlink(msg)
    vehiculo.flush()


def despachar_orden_mavlink(transmisor, vehiculo, orden_mavlink, limite_max=MAX_VELOCIDAD, fsm=None):
    """
    Pasarela MAVLink robusta y defensiva con contrato inequívoco.
    Retorna: (enviado_ok: bool, estado_transporte: str)
    """
    if orden_mavlink is None:
        return False, "NULO"
    
    try:
        val_orden = validar_escalar_real_finito(orden_mavlink, "orden_mavlink")
        lim_val = validar_escalar_real_finito(limite_max, "limite_max_despacho")
    except ValueError as e:
        return False, f"RECHAZO_VALIDACION ({e})"

    if lim_val <= 0.0:
        return False, "LIMITE_MAX_INVALIDO"

    orden_acotada = float(np.clip(val_orden, -lim_val, lim_val))

    # Barrera en la propia pasarela, no solo en el ciclo de visión: una orden
    # no nula nunca atraviesa el transporte si hay un enclavamiento activo.
    if (fsm is not None and
            (fsm.en_fallo_transporte_latched or fsm.en_emergencia_latched) and
            abs(orden_acotada) > 1e-12):
        return False, "BLOQUEADO_POR_ENCLAVAMIENTO_ACTIVO"
    
    try:
        transmisor(vehiculo, orden_acotada, 0.0, 0.0)
        return True, "OK"
    except Exception as e:
        return False, f"EXCEPCION_TRANSPORTE ({type(e).__name__}: {e})"


# ==========================================
# 6. CALIBRACIÓN ÓPTICA Y VERIFICACIÓN DE RESOLUCIÓN
# ==========================================
def verificar_integridad_calibracion(mtx, dist, resolucion_esperada=RESOLUCION_CALIBRADA):
    """Comprueba forma, tipo numérico, finitud y plausibilidad de la calibración en uso.

    No la compara con valores escritos en el código: la única calibración autorizada es
    el .npz cargado con percepcion.cargar_calibracion (D-0, D-4).
    """
    try:
        if mtx is None or dist is None:
            return False
        if not isinstance(mtx, np.ndarray) or not isinstance(dist, np.ndarray):
            return False
        if mtx.shape != (3, 3) or dist.size != 5:
            return False
        if not (np.issubdtype(mtx.dtype, np.number) and np.issubdtype(dist.dtype, np.number)):
            return False
        mtx64 = np.asarray(mtx, dtype=np.float64)
        dist64 = np.asarray(dist, dtype=np.float64)
        if not (np.all(np.isfinite(mtx64)) and np.all(np.isfinite(dist64))):
            return False
        if not np.allclose(mtx64[2], np.array([0.0, 0.0, 1.0]), rtol=0.0, atol=1e-6):
            return False
        fx, fy = float(mtx64[0, 0]), float(mtx64[1, 1])
        cx, cy = float(mtx64[0, 2]), float(mtx64[1, 2])
        ancho, alto = resolucion_esperada
        if fx <= 50.0 or fy <= 50.0:
            return False
        if not (0.2 * ancho <= cx <= 0.8 * ancho and 0.2 * alto <= cy <= 0.8 * alto):
            return False
        return True
    except (TypeError, ValueError, IndexError):
        return False


def validar_frame_y_calibracion(frame, cal_matriz_ok, resolucion_esperada=RESOLUCION_CALIBRADA,
                                mtx=None, dist=None):
    """Valida estructura, tipo, canales, resolución y calibración antes de OpenCV."""
    if not isinstance(frame, np.ndarray):
        return False, "FRAME_NO_ES_NUMPY_NDARRAY"
    if frame.ndim != 3:
        return False, "FRAME_DIMENSIONES_INVALIDAS"
    if frame.shape[2] != 3:
        return False, "FRAME_NO_ES_BGR_DE_TRES_CANALES"
    if frame.dtype not in (np.dtype(np.uint8), np.dtype(np.uint16), np.dtype(np.float32)):
        return False, f"FRAME_DTYPE_NO_COMPATIBLE ({frame.dtype})"
    if frame.size == 0:
        return False, "FRAME_VACIO"
    alto_f, ancho_f = frame.shape[:2]
    if (ancho_f, alto_f) != tuple(resolucion_esperada):
        return False, (
            f"RESOLUCION_INCORRECTA ({ancho_f}x{alto_f} != "
            f"{resolucion_esperada[0]}x{resolucion_esperada[1]})"
        )
    if cal_matriz_ok is not True:
        return False, "BLOQUEO_SIN_NPZ_VERIFICADO"
    if not verificar_integridad_calibracion(mtx, dist, resolucion_esperada=resolucion_esperada):
        return False, "BLOQUEO_MATRICES_OPTICAS_NO_VERIFICADAS"
    return True, "OK"


def cargar_calibracion_optica(rutas_busqueda=None):
    """Carga la calibración con percepcion.cargar_calibracion (D-4). Sin respaldo.

    Devuelve (calibracion: percepcion.Calibracion | None, motivo). Se usa la primera ruta
    existente; si no es válida, no se prueba otra ni se sustituye por valores por defecto.
    """
    if rutas_busqueda is None:
        rutas_busqueda = []
        if "__file__" in globals():
            rutas_busqueda.append(
                os.path.join(os.path.dirname(os.path.abspath(__file__)), NOMBRE_CALIBRACION)
            )
        rutas_busqueda.append(NOMBRE_CALIBRACION)

    for ruta in rutas_busqueda:
        if os.path.exists(ruta):
            try:
                cal = pc.cargar_calibracion(ruta)
            except ValueError as exc:
                return None, f"BLOQUEADO_NPZ_INVALIDO ({ruta}: {exc})"
            return cal, f"NPZ_VERIFICADO ({ruta}; SHA-256 {cal.sha256[:8]}…)"
    return None, "BLOQUEADO_FALTA_NPZ"


# ==========================================
# 6B. POSE EXTERNA Y VALIDACIÓN EKF3
# ==========================================
def leer_configuracion_geometrica_entorno():
    """Lee geometría explícita; no inventa rumbo de pared ni extrínsecos de cámara."""
    nombres = {
        "rumbo_pared_deg": "AUD05_RUMBO_NORMAL_PARED_DEG",
        "offset_x_m": "AUD05_CAMARA_OFFSET_X_M",
        "offset_y_m": "AUD05_CAMARA_OFFSET_Y_M",
        "offset_z_m": "AUD05_CAMARA_OFFSET_Z_M",
        "origen_ekf_x_wall_m": "AUD05_EKF_ORIGEN_X_WALL_M",
        "origen_ekf_y_wall_m": "AUD05_EKF_ORIGEN_Y_WALL_M",
        "origen_ekf_z_wall_m": "AUD05_EKF_ORIGEN_Z_WALL_M",
    }
    valores = {}
    faltantes = []
    for clave, variable in nombres.items():
        texto = os.environ.get(variable)
        if texto is None or not texto.strip():
            faltantes.append(variable)
            continue
        try:
            valores[clave] = validar_escalar_real_finito(float(texto), variable)
        except (TypeError, ValueError):
            raise ValueError(f"Variable geométrica inválida: {variable}={texto!r}")
    if faltantes:
        raise ValueError("Faltan parámetros geométricos medidos: " + ", ".join(faltantes))
    if not (-360.0 <= valores["rumbo_pared_deg"] <= 360.0):
        raise ValueError("AUD05_RUMBO_NORMAL_PARED_DEG debe estar entre -360 y 360 grados.")
    offset_camara = np.array(
        [valores["offset_x_m"], valores["offset_y_m"], valores["offset_z_m"]], dtype=np.float64
    )
    origen_ekf_wall = np.array(
        [valores["origen_ekf_x_wall_m"], valores["origen_ekf_y_wall_m"], valores["origen_ekf_z_wall_m"]],
        dtype=np.float64
    )
    return valores["rumbo_pared_deg"], offset_camara, origen_ekf_wall


def rotacion_a_euler_zyx(R):
    """Convierte una matriz de rotación válida a roll/pitch/yaw en radianes."""
    R = np.asarray(R, dtype=np.float64)
    if R.shape != (3, 3) or not np.all(np.isfinite(R)):
        raise ValueError("Matriz de rotación inválida.")
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-3) or not np.isclose(np.linalg.det(R), 1.0, atol=1e-3):
        raise ValueError("La matriz no es una rotación ortonormal válida.")
    pitch = float(np.arcsin(np.clip(-R[2, 0], -1.0, 1.0)))
    if abs(np.cos(pitch)) > 1e-6:
        roll = float(np.arctan2(R[2, 1], R[2, 2]))
        yaw = float(np.arctan2(R[1, 0], R[0, 0]))
    else:
        roll = float(np.arctan2(-R[1, 2], R[1, 1]))
        yaw = 0.0
    return roll, pitch, yaw


def calcular_pose_externa_ned(rvec, tvec_cm, rumbo_normal_pared_deg, offset_camara_cuerpo_m, origen_ekf_en_pared_m=None):
    """Calcula pose del origen del cuerpo en NED a partir de solvePnP.

    Suposiciones explícitas: marcador vertical y frontal; marco de pared +X desde pared
    hacia el dron, +Z arriba; rumbo de +X medido horario desde el norte; cuerpo FRD;
    cámara frontal con ejes ópticos (derecha, abajo, delante). El offset debe medirse.
    Los puntos 3D de solvePnP están en centímetros y se convierten aquí a metros.
    origen_ekf_en_pared_m es la posición del origen local EKF expresada en el marco de pared;
    sin ese levantamiento no se puede alinear una pose local con la Pixhawk.
    """
    if rvec is None or tvec_cm is None:
        raise ValueError("Pose solvePnP ausente.")
    rumbo = np.deg2rad(validar_escalar_real_finito(rumbo_normal_pared_deg, "rumbo_normal_pared_deg"))
    offset = np.asarray(offset_camara_cuerpo_m, dtype=np.float64).reshape(-1)
    if offset.shape != (3,) or not np.all(np.isfinite(offset)):
        raise ValueError("offset_camara_cuerpo_m debe contener tres valores finitos en metros.")
    if origen_ekf_en_pared_m is None:
        raise ValueError("Falta la posición medida del origen EKF en el marco de pared.")
    origen_ekf_wall = np.asarray(origen_ekf_en_pared_m, dtype=np.float64).reshape(-1)
    if origen_ekf_wall.shape != (3,) or not np.all(np.isfinite(origen_ekf_wall)):
        raise ValueError("origen_ekf_en_pared_m debe contener tres valores finitos en metros.")
    R_camera_marker, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    t_camera_marker = np.asarray(tvec_cm, dtype=np.float64).reshape(3) / 100.0
    if not np.all(np.isfinite(t_camera_marker)) or t_camera_marker[2] <= 0.0:
        raise ValueError("La pose del marcador está detrás de la cámara o no es finita.")
    # El marcador se ha definido vertical y mirando a la cámara: su normal +Z local
    # debe apuntar aproximadamente hacia -Z óptico. Rechazar poses volteadas/oblicuas.
    if float(R_camera_marker[2, 2]) > -0.5:
        raise ValueError("Orientación ArUco incompatible con marcador frontal vertical.")

    T_camera_marker = np.eye(4, dtype=np.float64)
    T_camera_marker[:3, :3] = R_camera_marker
    T_camera_marker[:3, 3] = t_camera_marker

    # Ejes del marcador: +x horizontal, +y hacia arriba, +z saliendo hacia la cámara.
    # En el marco de pared: +x_wall hacia el dron, +y_wall paralelo a pared, +z_wall arriba.
    R_wall_marker = np.array([[0.0, 0.0, 1.0],
                              [1.0, 0.0, 0.0],
                              [0.0, 1.0, 0.0]], dtype=np.float64)
    T_wall_marker = np.eye(4, dtype=np.float64)
    T_wall_marker[:3, :3] = R_wall_marker
    T_wall_marker[:3, 3] = np.array([0.0, 0.0, ALTURA_CENTRO_ARUCO_M], dtype=np.float64)
    T_wall_camera = T_wall_marker @ np.linalg.inv(T_camera_marker)

    # Convierte marco local de pared (X hacia fuera, Y paralelo a pared, Z arriba)
    # a NED usando el rumbo medido del eje +X_wall.
    c, si = float(np.cos(rumbo)), float(np.sin(rumbo))
    R_ned_wall = np.array([[c, si, 0.0],
                           [si, -c, 0.0],
                           [0.0, 0.0, -1.0]], dtype=np.float64)
    T_ned_wall = np.eye(4, dtype=np.float64)
    T_ned_wall[:3, :3] = R_ned_wall
    # La posición se expresa respecto al origen EKF medido, no se asume que coincida
    # automáticamente con la proyección del marcador sobre el suelo.
    T_ned_wall[:3, 3] = -R_ned_wall @ origen_ekf_wall
    T_ned_camera = T_ned_wall @ T_wall_camera

    # R_body_camera: ejes de cámara expresados en cuerpo FRD; cámara alineada al frente.
    R_body_camera = np.array([[0.0, 0.0, 1.0],
                              [1.0, 0.0, 0.0],
                              [0.0, 1.0, 0.0]], dtype=np.float64)
    T_body_camera = np.eye(4, dtype=np.float64)
    T_body_camera[:3, :3] = R_body_camera
    T_body_camera[:3, 3] = offset  # posición de la lente expresada en el cuerpo, metros
    T_ned_body = T_ned_camera @ np.linalg.inv(T_body_camera)

    roll, pitch, yaw = rotacion_a_euler_zyx(T_ned_body[:3, :3])
    pos = T_ned_body[:3, 3]
    if not np.all(np.isfinite(pos)):
        raise ValueError("La pose transformada contiene valores no finitos.")
    return {
        "x_ned_m": float(pos[0]), "y_ned_m": float(pos[1]), "z_ned_m": float(pos[2]),
        "roll_rad": roll, "pitch_rad": pitch, "yaw_rad": yaw,
        "frame": "LOCAL_NED", "units": "m_rad",
    }


def verificar_configuracion_ekf_externa(vehiculo, exigir_confirmacion=True):
    """Chequea parámetros y estado EKF; la evidencia de fusión debe confirmarse en Mission Planner/logs."""
    if vehiculo is None:
        return False, "VEHICULO_AUSENTE"
    if exigir_confirmacion and os.environ.get("AUD05_EKF_FUSION_CONFIRMADA") != "1":
        return False, "FALTA_CONFIRMACION_BANCO_EKF_FUSION"
    try:
        parametros = vehiculo.parameters
        esperados = {
            # R-10 (Fase 3, P5): 1 = MAVLink. En Copter-4.5.7, 3 es VOXL(ModalAI) y usa el
            # controlador de la IntelT265, que realinea guiñada y posición con el AHRS: no
            # corresponde a una pose NED ya calculada como la de AUD-05.
            "VISO_TYPE": (1.0,),
            "VISO_POS_X": (0.0,), "VISO_POS_Y": (0.0,), "VISO_POS_Z": (0.0,),
            "EK3_SRC1_POSXY": (6.0,),
            "EK3_SRC1_VELXY": (6.0,),
            # A-12 [DEC 03/12/2026]: altura del barómetro (disponible desde el suelo; la
            # visión solo la daría con el marcador a la vista). Guiñada: brújula (1) o
            # visión (6), se decide tras probar ambas en SITL (Fase 4): el marcador no se
            # ve desde el punto de despegue, así que la visión no da guiñada al despegar.
            "EK3_SRC1_POSZ": (1.0,),
            "EK3_SRC1_VELZ": (6.0,),
            "EK3_SRC1_YAW": (1.0, 6.0),
        }
        for nombre, permitidos in esperados.items():
            try:
                valor = float(parametros[nombre])
            except Exception:
                return False, f"PARAMETRO_EKF_NO_DISPONIBLE:{nombre}"
            if not np.isfinite(valor) or not any(abs(valor - permitido) < 1e-6 for permitido in permitidos):
                return False, f"PARAMETRO_EKF_INCOMPATIBLE:{nombre}={valor}"
        if getattr(vehiculo, "last_heartbeat", None) is None or float(vehiculo.last_heartbeat) >= 2.0:
            return False, "HEARTBEAT_ANTIGUO"
        if not bool(getattr(vehiculo, "ekf_ok", False)):
            return False, "EKF_NO_REPORTA_ESTADO_OK"
        local = getattr(getattr(vehiculo, "location", None), "local_frame", None)
        if local is None or not all(np.isfinite(float(getattr(local, eje, np.nan))) for eje in ("north", "east", "down")):
            return False, "POSICION_LOCAL_NO_DISPONIBLE"
        return True, "EKF_CONFIGURADO_Y_ESTADO_OK; FUSION_REQUIERE_EVIDENCIA_MISSION_PLANNER"
    except Exception as exc:
        return False, f"ERROR_COMPROBACION_EKF:{type(exc).__name__}:{exc}"


def actualizar_seleccion_guided(seleccion_previa, modo_anterior, modo_actual, armado):
    """
    Intención del piloto de iniciar el automático: paso a GUIDED observado en esta sesión,
    con el vehículo armado. Se pierde al salir de GUIDED o al desarmar, de modo que ni un
    GUIDED ya activo al arrancar, ni un rearme en tierra, ni volver a armar sin cambiar de
    modo reanudan el control sin una nueva selección.
    """
    if modo_actual != "GUIDED" or armado is not True:
        return False
    if modo_anterior != "GUIDED" and modo_anterior not in MODOS_NO_CONOCIDOS:
        return True
    return seleccion_previa is True


def evaluar_disponibilidad_control(vehiculo, modo_pixhawk, seleccion_guided_observada,
                                   poses_publicadas, exigir_confirmacion=True):
    """
    Condiciones técnicas para iniciar y para mantener CONTROL_ACTIVO; se evalúa en cada
    ciclo. Disponibilidad no es garantía de seguridad: solo resume lo que el programa
    puede comprobar (datos en caché de DroneKit, sin acuse ni prueba de fusión real).
    Devuelve (disponible: bool, motivo: str).
    """
    if modo_pixhawk != "GUIDED":
        return False, "MODO_NO_GUIDED"
    if vehiculo is None:
        return False, "VEHICULO_AUSENTE"
    try:
        if getattr(vehiculo, "armed", None) is not True:
            return False, "VEHICULO_NO_ARMADO"
        estado_sistema = getattr(getattr(vehiculo, "system_status", None), "state", None)
        if estado_sistema != "ACTIVE":
            # ArduCopter informa CRITICAL/EMERGENCY con failsafes activos (verificar en SITL).
            return False, f"ESTADO_SISTEMA_{estado_sistema}"
    except Exception as exc:
        return False, f"ERROR_LECTURA_ESTADO:{type(exc).__name__}"
    if seleccion_guided_observada is not True:
        # La intención es la selección de GUIDED por el piloto (armado); un GUIDED ya
        # activo al arrancar, o mantenido tras desarmar, no se ha observado como selección.
        return False, "SELECCION_GUIDED_NO_OBSERVADA_EN_ESTA_SESION"
    ok_ekf, motivo_ekf = verificar_configuracion_ekf_externa(vehiculo, exigir_confirmacion=exigir_confirmacion)
    if not ok_ekf:
        return False, motivo_ekf
    try:
        n_poses = int(poses_publicadas)
    except (TypeError, ValueError):
        return False, "POSES_PUBLICADAS_INVALIDAS"
    if n_poses < FRAMES_VALIDACION_REQ:
        return False, f"POSES_VISION_INSUFICIENTES ({n_poses}/{FRAMES_VALIDACION_REQ})"
    return True, "DISPONIBLE"


class PublicadorVisionMavlink:
    """Publica VISION_POSITION_ESTIMATE y velocidad derivada, separado del control de movimiento."""
    def __init__(self, frecuencia_max_hz=FRECUENCIA_VISION_OBJETIVO_HZ):
        self.frecuencia_max_hz = validar_escalar_real_finito(frecuencia_max_hz, "frecuencia_max_hz")
        if self.frecuencia_max_hz < FRECUENCIA_VISION_MIN_HZ:
            raise ValueError("La frecuencia máxima de visión debe ser >= 4 Hz.")
        self.ultima_pose = None
        self.ultimo_t = None
        self.ultimo_envio = None
        self.poses_publicadas = 0

    def publicar(self, vehiculo, pose, t_monotonic=None):
        if not DRONEKIT_DISPONIBLE or vehiculo is None:
            raise RuntimeError("No hay enlace MAVLink disponible para publicar visión externa.")
        requerido = ("x_ned_m", "y_ned_m", "z_ned_m", "roll_rad", "pitch_rad", "yaw_rad")
        valores = [validar_escalar_real_finito(pose[k], k) for k in requerido]
        ahora = time.monotonic() if t_monotonic is None else validar_escalar_real_finito(t_monotonic, "t_monotonic")
        reinicio_por_hueco = False
        if self.ultimo_envio is not None:
            dt_envio = ahora - self.ultimo_envio
            if dt_envio > TIMEOUT_POSE_EXTERNA_S:
                # Un hueco de cadencia es una interrupción de la fuente visual, no un fallo
                # del enlace: se reinicia el historial (sin velocidad a través del hueco y
                # con el recuento de poses a cero, que retira la disponibilidad del control).
                self.invalidar_historial()
                reinicio_por_hueco = True
            elif dt_envio < 1.0 / self.frecuencia_max_hz:
                return False, "LIMITADO_FRECUENCIA"
        usec = int(time.time_ns() // 1000)  # timestamp absoluto permitido por MAVLink; mantener sincronía del PC.
        x, y, z, roll, pitch, yaw = valores
        cov_pos = [float("nan")] * 21  # incertidumbre no caracterizada: no fingir covarianza nula.
        try:
            msg_pos = mavutil.mavlink.MAVLink_vision_position_estimate_message(
                usec, x, y, z, roll, pitch, yaw, cov_pos, 0
            )
        except TypeError:
            msg_pos = mavutil.mavlink.MAVLink_vision_position_estimate_message(
                usec, x, y, z, roll, pitch, yaw
            )
        vehiculo.send_mavlink(msg_pos)

        # Derivar velocidad solo de dos poses reales recientes; nunca generar velocidad a partir de pose ausente.
        if self.ultima_pose is not None and self.ultimo_t is not None:
            dt = ahora - self.ultimo_t
            if 0.0 < dt <= TIMEOUT_POSE_EXTERNA_S:
                vel = [(pose[k] - self.ultima_pose[k]) / dt for k in ("x_ned_m", "y_ned_m", "z_ned_m")]
                if np.all(np.isfinite(vel)):
                    cov_vel = [float("nan")] * 9
                    try:
                        msg_vel = mavutil.mavlink.MAVLink_vision_speed_estimate_message(
                            usec, float(vel[0]), float(vel[1]), float(vel[2]), cov_vel
                        )
                    except TypeError:
                        msg_vel = mavutil.mavlink.MAVLink_vision_speed_estimate_message(
                            usec, float(vel[0]), float(vel[1]), float(vel[2])
                        )
                    vehiculo.send_mavlink(msg_vel)
        vehiculo.flush()
        self.ultima_pose = {k: pose[k] for k in ("x_ned_m", "y_ned_m", "z_ned_m")}
        self.ultimo_t = ahora
        self.ultimo_envio = ahora
        self.poses_publicadas += 1
        if reinicio_por_hueco:
            return True, "POSE_PUBLICADA_TRAS_HUECO_HISTORIAL_REINICIADO"
        return True, "POSE_Y_VELOCIDAD_PUBLICADAS"

    def invalidar_historial(self):
        self.ultima_pose = None
        self.ultimo_t = None
        self.ultimo_envio = None
        self.poses_publicadas = 0


# ==========================================
# 7. PASO LÓGICO INTEGRADO Y CICLO DE CONTROL
# ==========================================
def hay_transicion_guided(modo_anterior, modo_pixhawk):
    return (modo_anterior == "GUIDED") != (modo_pixhawk == "GUIDED")


def ejecutar_paso_logico(fsm, z_estimada, modo_anterior, modo_pixhawk,
                         aruco_valido_en_frame, t_actual, calibracion_valida=True,
                         navegacion_ekf_valida=False):
    """Decide estado, consigna y orden a partir de la medida del fotograma.

    aruco_valido_en_frame y z_estimada vienen de percepcion.ProcesadorVision (D-4): el
    filtrado y la validación de la medida no se hacen aquí. z_estimada es la Z filtrada
    (cm) o None si el filtro no tiene estimación.
    Devuelve (estado, distancia_filtrada, velocidad_segura, orden_mavlink, transicion).
    """
    estado_previo = fsm.estado
    fsm.ultimo_evento = None
    # El control exige GUIDED además de la disponibilidad calculada por el llamador.
    disponible = (navegacion_ekf_valida is True) and modo_pixhawk == "GUIDED"

    if modo_pixhawk in MODOS_PILOTO:
        # Intervención voluntaria del piloto: retira el control (CONTROL_ACTIVO ->
        # VALIDACION) o libera una emergencia no de transporte. No es una avería.
        causa_liberada = fsm.ceder_al_piloto()
        if causa_liberada is not None:
            fsm.ultimo_evento = f"INTERVENCION_PILOTO ({modo_pixhawk}); liberado: {causa_liberada}"
    elif (modo_anterior == "GUIDED" and modo_pixhawk != "GUIDED"
          and fsm.estado == EstadoVuelo.CONTROL_ACTIVO):
        # Salida de GUIDED hacia un modo que no es de piloto (failsafe, GCS o desconocido):
        # incidencia, se enclava.
        fsm.forzar_emergencia(transporte_roto=False, causa=f"SALIDA_DE_GUIDED_A_{modo_pixhawk}")
        aruco_valido_en_frame = False
    # Entrar en GUIDED, o salir de él fuera de CONTROL_ACTIVO, no reinicia la validación
    # visual: la visión es independiente del modo y reiniciarla cortaba la publicación
    # al EKF y acababa en fallo de transporte (R-02, R-44).

    if not calibracion_valida and fsm.estado == EstadoVuelo.CONTROL_ACTIVO:
        fsm.forzar_emergencia(transporte_roto=False, causa="CALIBRACION_O_FRAME_INVALIDOS")
        aruco_valido_en_frame = False

    estado_actual = fsm.actualizar(aruco_valido_en_frame, t_actual, navegacion_ekf_valida=disponible)
    velocidad_segura = 0.0
    distancia_filtrada = z_estimada  # solo informativa fuera de CONTROL_ACTIVO

    if estado_actual == EstadoVuelo.CONTROL_ACTIVO:
        # D-1: solo hay consigna con una medida válida en este fotograma. Durante el hueco
        # tolerado se ordena 0 (frenar y mantenerse), nunca la predicción ni una pose antigua.
        if aruco_valido_en_frame and z_estimada is not None:
            error_z = z_estimada - DISTANCIA_OBJETIVO_CM
            velocidad_comandada = Kp_z * error_z
            velocidad_segura = max(min(velocidad_comandada, MAX_VELOCIDAD), -MAX_VELOCIDAD)

    control_autonomo_autorizado = (
        (modo_pixhawk == "GUIDED")
        and fsm.referencia_visual_validada
        and bool(calibracion_valida)
    )
    if modo_pixhawk == "GUIDED":
        if control_autonomo_autorizado:
            orden_mavlink = velocidad_segura
        elif estado_actual == EstadoVuelo.EMERGENCIA:
            # Intento de cero en estado de seguridad; no significa parada física confirmada.
            orden_mavlink = 0.0
        else:
            # En BUSQUEDA/VALIDACION no se envían consignas de movimiento.
            orden_mavlink = None
    else:
        orden_mavlink = None

    transicion_str = f"{estado_previo.name}->{estado_actual.name}" if estado_actual != estado_previo else "-"
    return estado_actual, distancia_filtrada, velocidad_segura, orden_mavlink, transicion_str


def formatear_cm(valor, unidad="cm"):
    """Texto de registro para una magnitud que puede no existir (filtro sin estimación)."""
    return f"{valor:6.1f}{unidad}" if valor is not None else f"{'N/D':>6s}{unidad}"


def estimacion_actual(procesador):
    """(z, v) del filtro de percepcion en cm y cm/s, o (None, None) si no hay estimación."""
    if procesador is None or not procesador.kalman.activo:
        return None, None
    return float(procesador.kalman.X[0, 0]), float(procesador.kalman.X[1, 0])


def ejecutar_ciclo_control_integrado(
    fsm,
    procesador,
    frame,
    modo_pixhawk,
    modo_anterior,
    t_actual,
    calibracion_autorizada_ok,
    dt_medidas_in,
    transmisor_mavlink,
    vehiculo_ref,
    rumbo_normal_pared_deg=None,
    offset_camara_cuerpo_m=None,
    origen_ekf_en_pared_m=None,
    publicador_vision=None,
    navegacion_ekf_valida=False,
):
    """Procesa una iteración y registra por separado orden solicitada, parada y resultado de transporte.

    procesador es un percepcion.ProcesadorVision con la calibración cargada (D-4): detecta,
    valida (MRE, rango, cinemática con dt real) y filtra. AUD-05 solo usa su resultado.
    """
    estado_previo_ciclo = fsm.estado
    motivo_rechazo = "OK"

    dt_valido = True
    try:
        dt_ciclo = validar_escalar_real_finito(dt_medidas_in, "dt_medidas_in")
        if dt_ciclo <= 0.0:
            raise ValueError("dt_medidas_in debe ser estrictamente positivo.")
    except (ValueError, TypeError) as exc:
        dt_valido = False
        dt_ciclo = None
        motivo_rechazo = f"DT_INVALIDO ({type(exc).__name__}: {exc})"

    if not dt_valido:
        # Fail-closed: no conversión, detección, filtrado ni control normal.
        fsm.forzar_emergencia(transporte_roto=False, causa=motivo_rechazo)
        calibracion_valida = False
    elif dt_ciclo >= MAX_DT_CICLO_S:
        motivo_rechazo = (
            f"PAUSA_CICLO_EXCESIVA ({dt_ciclo:.3f}s >= {MAX_DT_CICLO_S:.3f}s)"
        )
        fsm.forzar_emergencia(transporte_roto=False, causa=motivo_rechazo)
        calibracion_valida = False
    else:
        calibracion_valida, motivo_cal_frame = validar_frame_y_calibracion(
            frame, calibracion_autorizada_ok, mtx=procesador.cal.mtx, dist=procesador.cal.dist
        )
        if not calibracion_valida:
            motivo_rechazo = f"RECHAZO_CALIBRACION_OR_FRAME ({motivo_cal_frame})"

    aruco_valido = False
    z_cruda = None
    pose_externa_ned = None

    # En EMERGENCIA sin fallo de transporte se sigue procesando la imagen: no para
    # controlar, sino para seguir publicando navegación externa validada.
    if calibracion_valida and not fsm.en_fallo_transporte_latched:
        r = procesador.procesar(frame, t_actual)  # no lanza: rechaza con motivo
        motivo_rechazo = r.motivo
        if r.valida:
            try:
                if (rumbo_normal_pared_deg is not None and offset_camara_cuerpo_m is not None
                        and origen_ekf_en_pared_m is not None):
                    pose_externa_ned = calcular_pose_externa_ned(
                        r.rvec, np.array([r.x, r.y, r.z], dtype=np.float64),
                        rumbo_normal_pared_deg, offset_camara_cuerpo_m, origen_ekf_en_pared_m
                    )
                aruco_valido = True
                z_cruda = r.z
                motivo_rechazo = f"OK (MRE: {r.mre:.1f}px)"
            except Exception as exc_pose:
                motivo_rechazo = f"RECHAZO_POSE_EXTERNA ({type(exc_pose).__name__}: {exc_pose})"

    z_estimada, v_estimada = estimacion_actual(procesador)

    estado_actual, dist_filt, vel_seg, orden_mav_solicitada, trans_str = ejecutar_paso_logico(
        fsm=fsm, z_estimada=z_estimada,
        modo_anterior=modo_anterior, modo_pixhawk=modo_pixhawk,
        aruco_valido_en_frame=aruco_valido,
        t_actual=t_actual, calibracion_valida=calibracion_valida,
        navegacion_ekf_valida=navegacion_ekf_valida
    )

    # Publicar visión externa solo tras 10 observaciones consecutivas válidas.
    # Es un canal separado del control de velocidad y no se publican poses inventadas.
    # También en EMERGENCIA (sin fallo de transporte): la navegación no depende del control.
    estado_vision_tx = "NO_PUBLICADA"
    publicacion_habilitada = (
        aruco_valido and pose_externa_ned is not None
        and fsm.frames_consecutivos >= FRAMES_VALIDACION_REQ
        and not fsm.en_fallo_transporte_latched
        and fsm.estado in (EstadoVuelo.VALIDACION, EstadoVuelo.CONTROL_ACTIVO, EstadoVuelo.EMERGENCIA)
    )
    if publicador_vision is not None and not publicacion_habilitada and not fsm.en_hueco_vision:
        # Sin publicación en este ciclo: el historial se reinicia para que la reanudación
        # no derive velocidad a través del hueco ni cuente poses antiguas.
        # D-1: en el hueco tolerado de CONTROL_ACTIVO se conserva (no se publica nada en
        # el hueco; al volver la medida real se publica sin exigir 10 nuevas, y el propio
        # publicador reinicia el historial si el hueco supera TIMEOUT_POSE_EXTERNA_S).
        publicador_vision.invalidar_historial()
    if publicador_vision is not None and publicacion_habilitada:
        try:
            ok_vision, estado_vision_tx = publicador_vision.publicar(vehiculo_ref, pose_externa_ned, t_monotonic=t_actual)
            if not ok_vision and estado_vision_tx != "LIMITADO_FRECUENCIA":
                raise RuntimeError(estado_vision_tx)
        except Exception as exc_vision:
            motivo_rechazo = f"FALLO_PUBLICACION_VISION ({type(exc_vision).__name__}: {exc_vision})"
            fsm.forzar_emergencia(transporte_roto=True, causa=motivo_rechazo)
            estado_actual = EstadoVuelo.EMERGENCIA
            vel_seg = 0.0
            orden_mav_solicitada = 0.0 if modo_pixhawk == "GUIDED" else None
            trans_str = f"{estado_previo_ciclo.name}->{EstadoVuelo.EMERGENCIA.name}"
            if publicador_vision is not None:
                publicador_vision.invalidar_historial()

    fallo_transporte_previo = fsm.en_fallo_transporte_latched
    orden_no_nula = orden_mav_solicitada is not None and abs(float(orden_mav_solicitada)) > 1e-12
    if fallo_transporte_previo and orden_no_nula:
        # Barrera independiente de la FSM: no emitir movimiento tras fallo enclavado.
        # La orden cero sí se intenta (antes también se bloqueaba y la última consigna
        # no nula quedaba vigente hasta GUID_TIMEOUT).
        ok_envio, estado_trans = False, "BLOQUEADO_POR_ENCLAVAMIENTO_PREVIO"
    else:
        ok_envio, estado_trans = despachar_orden_mavlink(
            transmisor_mavlink, vehiculo_ref, orden_mav_solicitada, fsm=fsm
        )
    ok_compensacion = None
    estado_compensacion = "NO_REQUERIDA"
    orden_mav_efectiva = orden_mav_solicitada

    if orden_mav_solicitada is not None and not ok_envio:
        if not fallo_transporte_previo:
            fsm.forzar_emergencia(transporte_roto=True, causa=f"FALLO_ENVIO_ORDEN ({estado_trans})")
            if modo_pixhawk == "GUIDED":
                ok_compensacion, estado_compensacion = despachar_orden_mavlink(
                    transmisor_mavlink, vehiculo_ref, 0.0, fsm=fsm
                )
            else:
                estado_compensacion = "NO_GUIDED"
        elif fallo_transporte_previo:
            estado_compensacion = "BLOQUEADO_POR_ENCLAVAMIENTO_PREVIO"

        estado_actual = fsm.estado
        vel_seg = 0.0
        orden_mav_efectiva = 0.0 if modo_pixhawk == "GUIDED" else None
        trans_str = (
            f"{estado_previo_ciclo.name}->{estado_actual.name}"
            if estado_actual != estado_previo_ciclo else "-"
        )

    if not ok_envio and orden_mav_solicitada is not None and not fallo_transporte_previo:
        resultado_transporte = "ERROR_TRANSPORTE_ACTUAL"
    elif ok_envio and fsm.en_fallo_transporte_latched:
        resultado_transporte = "CERO_ENVIADO_CON_TRANSPORTE_ENCLAVADO"
    elif fallo_transporte_previo or fsm.en_fallo_transporte_latched:
        resultado_transporte = "BLOQUEADO_POR_FALLO_PREVIO"
    elif ok_envio:
        resultado_transporte = "OK_ENVIADO"
    else:
        resultado_transporte = "NO_ENVIADO"

    if fsm.estado == EstadoVuelo.EMERGENCIA:
        estado_actual = EstadoVuelo.EMERGENCIA
        vel_seg = 0.0
        if modo_pixhawk == "GUIDED":
            orden_mav_efectiva = 0.0
        trans_str = (
            f"{estado_previo_ciclo.name}->{EstadoVuelo.EMERGENCIA.name}"
            if estado_previo_ciclo != EstadoVuelo.EMERGENCIA else "-"
        )

    return {
        "estado_final": estado_actual,
        "distancia_filtrada": dist_filt,
        "velocidad_segura": vel_seg,
        "orden_mavlink": orden_mav_efectiva,
        "orden_mavlink_solicitada": orden_mav_solicitada,
        "ok_envio": ok_envio,
        "estado_transporte": estado_trans,
        "resultado_transporte": resultado_transporte,
        "ok_compensacion": ok_compensacion,
        "estado_compensacion": estado_compensacion,
        "z_candidata": z_cruda,
        "z_estimada": z_estimada,
        "v_estimada": v_estimada,
        "motivo_rechazo": motivo_rechazo,
        "pose_externa_ned": pose_externa_ned,
        "estado_vision_tx": estado_vision_tx,
        "transicion": trans_str,
        "causa_emergencia": fsm.causa_emergencia,
        "evento_modo": fsm.ultimo_evento,
    }


# ==========================================
# 8. BATERÍA DE PRUEBAS AUTOMATIZADAS
# ==========================================
def ejecutar_pruebas_unitarias():
    print("=" * 80)
    print("EJECUTANDO BATERÍA DE PRUEBAS AUTOMATIZADAS - AUD-05 v5.22")
    print("=" * 80)

    # D-4: las pruebas usan la calibración oficial (.npz) y percepcion.ProcesadorVision.
    cal_t = pc.cargar_calibracion(os.path.join(os.path.dirname(os.path.abspath(__file__)), NOMBRE_CALIBRACION))
    mtx_t, dist_t = cal_t.mtx, cal_t.dist
    pts_3d = pc.puntos_marcador(LADO_REAL_CM)
    R_frontal, _ = cv2.Rodrigues(np.diag([1.0, -1.0, -1.0]))
    # Fondo gris 128, como en test_percepcion.py: un fotograma negro es PERDIDA_VIDEO (D-2).
    FRAME_T = np.full((480, 640, 3), 128, dtype=np.uint8)

    class DetectorZ:
        """Detector sintético: marcador frontal a la distancia z (None = sin marcador).
        deformacion_px desplaza una esquina para provocar un MRE alto."""
        def __init__(self, id_marcador=ID_ARUCO_OBJETIVO):
            self.z = 100.0
            self.deformacion_px = 0.0
            self.id_marcador = id_marcador
        def detectMarkers(self, gray):
            if self.z is None:
                return [], None, []
            pts, _ = cv2.projectPoints(pts_3d, R_frontal.astype(np.float32),
                                       np.array([[0.0], [0.0], [self.z]], dtype=np.float32), mtx_t, dist_t)
            esq = pts.reshape(1, 4, 2).astype(np.float32)
            esq[0, 0, 0] += self.deformacion_px
            return [esq], np.array([[self.id_marcador]], dtype=np.int32), []

    def nuevo_contexto():
        """(FSM de AUD-05, ProcesadorVision de percepcion con detector sintético)."""
        return FSM_Seguridad(), pc.ProcesadorVision(cal_t, detector=DetectorZ())

    def paso_sim(fsm, proc, modo_ant, modo_pix, ret_cam, z_sim, deformacion_px, t_now, cal_ok=True, nav=True):
        if not ret_cam:
            est = fsm.forzar_emergencia(transporte_roto=False, causa="FALLO_CAMARA")
            ord_m = 0.0 if modo_pix == "GUIDED" else None
            return est, estimacion_actual(proc)[0], 0.0, ord_m, "FALLO_CAMARA", modo_pix
        valido = False
        motivo = "SIN_PROCESAR (calibración no válida)"
        if cal_ok:
            proc.detector.z = z_sim
            proc.detector.deformacion_px = deformacion_px
            r = proc.procesar(FRAME_T, t_now)
            valido, motivo = r.valida, r.motivo
        est, z_f, v_seg, ord_m, _ = ejecutar_paso_logico(
            fsm, estimacion_actual(proc)[0], modo_ant, modo_pix, valido, t_now, calibracion_valida=cal_ok,
            navegacion_ekf_valida=nav
        )
        return est, z_f, v_seg, ord_m, motivo, modo_pix

    def ut_01():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, z_f, _, _, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        z_ref = z_f
        t += 0.033
        est, z_ciego, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t)
        # Sin medida el filtro de percepcion solo predice (velocidad ~0): no se inventa Z.
        # D-1: hueco tolerado, se sigue en control con orden 0.
        assert est == EstadoVuelo.CONTROL_ACTIVO and fsm.en_hueco_vision, "UT-01b"
        assert abs(z_ciego - z_ref) < 0.5 and ord_m == 0.0, ("UT-01c", z_ciego, z_ref, ord_m)
        while est == EstadoVuelo.CONTROL_ACTIVO:
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0, "UT-01d"
        assert fsm.causa_emergencia.startswith("PERDIDA_VISION_EN_CONTROL"), fsm.causa_emergencia
        return "UT-01 [Aislada]: sin marcador no hay corrección del filtro; hueco con orden 0 y EMERGENCIA al agotar 0,5 s"

    def ut_02():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, _, _, _, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        for _ in range(16):   # 16 x 33 ms > 0,5 s sin marcador (D-1 agotada)
            t += 0.033
            est, _, _, ord_m, mot, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0, "UT-02"
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0, "UT-02b"
        return "UT-02 [Aislada]: La visión no recupera automáticamente un estado de seguridad enclavado"

    def ut_03():
        fsm, proc = nuevo_contexto()
        est, _, _, _, _, modo_ant = paso_sim(fsm, proc, "GUIDED", "GUIDED", True, 90.0, 0.0, 1.0)
        assert est == EstadoVuelo.VALIDACION and fsm.frames_consecutivos == 1, "UT-03a"
        est, _, _, _, mot, _ = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 180.0, 0.0, 1.033)
        assert est == EstadoVuelo.BUSQUEDA and "RECHAZO_CINEMATICO" in mot, ("UT-03b", mot)
        return "UT-03 [Aislada]: Rechazo de salto cinemático (> 1200 cm/s·dt, 40 cm a 30 FPS) durante VALIDACION"

    def ut_04():
        fsm, proc = nuevo_contexto()
        fsm.forzar_emergencia()
        rearme_ok = fsm.rearmar_sistema_supervisado(autorizacion_operador=True, enlace_verificado=True, vehiculo_desarmado=True, modo_verificado=True, calibracion_autorizada=True, transporte_verificado=True)
        assert rearme_ok is True, "UT-04-rearme: rearme válido rechazado"
        est = fsm.actualizar(True, 5.0)
        assert est == EstadoVuelo.VALIDACION, "UT-04a"
        est = fsm.actualizar(False, 5.033)
        assert est == EstadoVuelo.BUSQUEDA, "UT-04b"
        return "UT-04 [Aislada]: Memoria de emergencia y transición a BUSQUEDA ante frame inválido post-rearme"

    def ut_05():
        fsm, proc = nuevo_contexto()
        proc.kalman.reiniciar(150.0)
        proc.kalman.X[1, 0] = 30.0   # velocidad residual de una referencia anterior
        est, _, _, _, _, _ = paso_sim(fsm, proc, "GUIDED", "GUIDED", True, 95.0, 0.0, 1.0)
        assert est == EstadoVuelo.VALIDACION and proc.kalman.X[1, 0] == 0.0, "UT-05a"
        assert abs(proc.kalman.X[0, 0] - 95.0) < 0.5, "UT-05b: el filtro no se reinició con la medida"
        return "UT-05 [Aislada]: en el fotograma 1/10 el filtro se reinicia con la medida y velocidad 0"

    def ut_06():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "ALT_HOLD", 0.0
        for _ in range(100):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "ALT_HOLD", True, None, 0.0, t)
            assert est == EstadoVuelo.BUSQUEDA and ord_m is None, "UT-06"
        return "UT-06 [Aislada]: 100 fotogramas sin ArUco en BUSQUEDA sin entrar en EMERGENCIA"

    def ut_07():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(9):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.VALIDACION and fsm.frames_consecutivos == 9 and ord_m is None, "UT-07a"
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t)
        assert est == EstadoVuelo.BUSQUEDA and proc.z_anterior is None and ord_m is None, "UT-07b"
        for _ in range(9):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.VALIDACION and fsm.frames_consecutivos == 9 and ord_m is None, "UT-07c"
        t += 0.400
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.VALIDACION and fsm.frames_consecutivos == 1 and ord_m is None, "UT-07d"
        return "UT-07 [Aislada]: Secuencia 9+1+9 y reinicio si dt > 0.25 s durante VALIDACION"

    def ut_08():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "ALT_HOLD", 0.0
        for _ in range(15):
            t += 0.033
            est, _, v_s, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "ALT_HOLD", True, 100.0, 0.0, t)
        # Aun con disponibilidad declarada, sin GUIDED no hay CONTROL_ACTIVO ni orden.
        assert est == EstadoVuelo.VALIDACION and fsm.frames_consecutivos == FRAMES_VALIDACION_REQ, "UT-08a"
        assert v_s == 0.0 and ord_m is None, "UT-08b"
        return "UT-08 [Aislada]: En ALT_HOLD la validación se completa pero no se alcanza CONTROL_ACTIVO ni se ordena"

    def ut_09():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, z_f, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        z_antes = z_f
        assert ord_m > 0.0, "UT-09 previa: a 100 cm la consigna es positiva"
        t += 0.033
        est, z_f, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t)
        # D-1: en el hueco no se ordena con la pose/predicción (que seguiría dando +0,30): 0.
        assert est == EstadoVuelo.CONTROL_ACTIVO and abs(z_f - z_antes) < 0.5 and ord_m == 0.0, "UT-09"
        return "UT-09 [Aislada]: Pérdida visual durante control no reutiliza pose antigua para ordenar movimiento"

    def ut_10():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 1.0
        for _ in range(10):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        t_ref = t
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t_ref + 0.490)
        assert est == EstadoVuelo.CONTROL_ACTIVO and ord_m == 0.0, "UT-10a: 0,49 s debe tolerarse"
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t_ref + 0.500)
        assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0, "UT-10b: 0,50 s debe enclavar"
        assert fsm.causa_emergencia.startswith("PERDIDA_VISION_EN_CONTROL"), fsm.causa_emergencia
        return "UT-10 [D-1]: límite de 0,5 s: 0,49 s sin visión se tolera con orden 0; 0,50 s enclava PERDIDA_VISION_EN_CONTROL"

    def ut_11():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, _, _, _, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        t += 0.550
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0, "UT-11 previa"
        fsm.rearmar_sistema_supervisado(autorizacion_operador=True, enlace_verificado=True, vehiculo_desarmado=True, modo_verificado=True, calibracion_autorizada=True, transporte_verificado=True)
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 95.0, 0.0, t)
        assert est == EstadoVuelo.VALIDACION and fsm.frames_consecutivos == 1 and ord_m is None, "UT-11a"
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t)
        assert est == EstadoVuelo.BUSQUEDA and ord_m is None, "UT-11b: Retorno a BUSQUEDA ante frame inválido post-rearme"
        return "UT-11 [Aislada]: En EMERGENCIA, rearme y 1 válido + 1 inválido regresa a BUSQUEDA"

    def ut_12():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, _, _, _, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        t += 0.550
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, None, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA, "UT-12 previa"
        fsm.rearmar_sistema_supervisado(autorizacion_operador=True, enlace_verificado=True, vehiculo_desarmado=True, modo_verificado=True, calibracion_autorizada=True, transporte_verificado=True)
        for i in range(1, 11):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 95.0, 0.0, t)
            if i < 10:
                assert est == EstadoVuelo.VALIDACION and ord_m is None, f"UT-12 frame {i}"
            else:
                assert est == EstadoVuelo.CONTROL_ACTIVO and ord_m > 0.0, "UT-12 frame 10"
        return "UT-12 [Aislada]: Revalidación de 10 fotogramas consecutivos tras rearme supervisado"

    def ut_13():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, z_f, _, _, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 95.0, 0.0, t)
        z_ref = z_f
        t += 0.033
        est, z_f, _, ord_m, mot, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 220.0, 0.0, t)
        assert "RECHAZO_CINEMATICO" in mot and abs(z_f - z_ref) < 0.5, ("UT-13a", mot, z_f, z_ref)
        # D-1: un outlier en control es un fotograma no válido más: orden 0, sin enclavar.
        assert est == EstadoVuelo.CONTROL_ACTIVO and ord_m == 0.0 and not fsm.en_emergencia_latched, "UT-13b"
        # Un outlier de reproyección en VALIDACION no debe actualizar el Kalman.
        fsm2, proc2 = nuevo_contexto()
        modo2, t2 = "GUIDED", 0.0
        t2 += 0.033
        _, z2, _, _, _, modo2 = paso_sim(fsm2, proc2, modo2, "GUIDED", True, 95.0, 0.0, t2)
        z2_ref = z2
        t2 += 0.033
        est2, z2, _, _, mot2, modo2 = paso_sim(fsm2, proc2, modo2, "GUIDED", True, 95.0, 40.0, t2)
        # En percepcion, un rechazo en VALIDACION descarta la referencia entera (filtro
        # incluido): el outlier no entra en el filtro y no queda una Z que usar.
        assert "RECHAZO_MRE" in mot2 and z2_ref is not None and z2 is None, ("UT-13c", mot2, z2, z2_ref)
        assert est2 == EstadoVuelo.BUSQUEDA, "UT-13d"
        return "UT-13 [Aislada]: Outliers no actualizan Kalman; outlier en control cuenta como hueco (orden 0)"

    def ut_14():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, _, _, _, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        t += 0.033
        est, _, _, ord_m, mot, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", False, None, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0 and mot == "FALLO_CAMARA", "UT-14"
        return (
            "UT-14 [Aislada]: simulación de fallo de cámara en paso_sim; "
            "no verifica la ruta real de main(), el registro ni la liberación de recursos"
        )

    def ut_15():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, _, _, _, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.CONTROL_ACTIVO, "UT-15 setup"
        
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "ALT_HOLD", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.VALIDACION and not fsm.en_emergencia_latched and ord_m is None, "UT-15d"
        assert fsm.ultimo_evento and "INTERVENCION_PILOTO" in fsm.ultimo_evento, "UT-15d-evento"
        for _ in range(5):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "STABILIZE", True, 100.0, 0.0, t)
            assert est == EstadoVuelo.VALIDACION and ord_m is None, "UT-15e"
        # Nueva selección de GUIDED por el piloto con visión validada y disponibilidad: control.
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.CONTROL_ACTIVO and ord_m is not None and ord_m > 0.0, "UT-15f"
        return "UT-15 [Aislada]: GUIDED->ALT_HOLD/STABILIZE retira el control sin emergencia; nueva selección de GUIDED lo reanuda"

    def ut_15f():
        """Integra visión sintética válida con fallo al enviar una orden no nula."""
        fsm_t, proc_t = nuevo_contexto()
        t_now = time.monotonic()
        fsm_t.estado = EstadoVuelo.CONTROL_ACTIVO
        fsm_t.frames_consecutivos = FRAMES_VALIDACION_REQ
        fsm_t.ultimo_tiempo_visto = t_now - 0.033
        proc_t.detector.z = 100.0

        llamadas = []
        def mock_transmisor_roto(veh, vx, vy, vz):
            llamadas.append((vx, vy, vz))
            if any(abs(float(v)) > 1e-12 for v in (vx, vy, vz)):
                raise RuntimeError("Fallo de bus MAVLink simulado para orden no nula")
            return True  # La compensación cero sí se acepta en el mock; no simula parada física.

        resultado = ejecutar_ciclo_control_integrado(
            fsm=fsm_t, procesador=proc_t, frame=FRAME_T,
            modo_pixhawk="GUIDED", modo_anterior="GUIDED", t_actual=t_now,
            calibracion_autorizada_ok=True,
            dt_medidas_in=0.033, transmisor_mavlink=mock_transmisor_roto,
            vehiculo_ref=None, navegacion_ekf_valida=True,
        )
        assert resultado["z_candidata"] is not None, "UT-15f-a: no se ejercitó la cadena visual"
        assert resultado["orden_mavlink_solicitada"] is not None
        assert abs(resultado["orden_mavlink_solicitada"]) > 0.0, "UT-15f-b: no se envió orden no nula"
        assert resultado["ok_envio"] is False, "UT-15f-c"
        assert "EXCEPCION_TRANSPORTE" in resultado["estado_transporte"], "UT-15f-d"
        assert fsm_t.en_fallo_transporte_latched, "UT-15f-e"
        assert resultado["estado_final"] == EstadoVuelo.EMERGENCIA, "UT-15f-f"
        assert resultado["orden_mavlink"] == 0.0, "UT-15f-g"
        assert resultado["resultado_transporte"] == "ERROR_TRANSPORTE_ACTUAL", "UT-15f-h"
        assert len(llamadas) == 2 and llamadas[1] == (0.0, 0.0, 0.0), "UT-15f-i: no se intentó cero compensatorio"
        assert resultado["ok_compensacion"] is True, "UT-15f-j: mock no aceptó compensación cero"
        fsm_t.reiniciar_a_busqueda()
        assert fsm_t.en_fallo_transporte_latched and fsm_t.estado == EstadoVuelo.EMERGENCIA
        return (
            "UT-15f [Integración parcial]: fallo de transmisión simulado, "
            "enclavamiento activado e intento de orden cero aceptado por mock; "
            "parada física no verificada"
        )
    
    
    def interpretar_mascara_copter_457(mask):
        """Modelo de GCS_MAVLINK_Copter::handle_message_set_position_target_local_ned (4.5.7):
        cada grupo se considera ignorado si cualquiera de sus bits está activo."""
        pos_ign = bool(mask & 0b000000111)
        vel_ign = bool(mask & 0b000111000)
        acc_ign = bool(mask & 0b111000000)
        if not pos_ign and vel_ign and acc_ign:
            return "POSICION"
        if pos_ign and not vel_ign and acc_ign:
            return "VELOCIDAD"
        if pos_ign and not vel_ign and not acc_ign:
            return "VELOCIDAD_ACELERACION"
        if pos_ign and vel_ign and not acc_ign:
            return "ACELERACION"
        if not pos_ign and not vel_ign:
            return "POSICION_VELOCIDAD_ACELERACION"
        return "INVALIDA_PARADA"

    def ut_mascara_mavlink_velocidad():
        mask = MAVLINK_TYPE_MASK_VELOCIDAD
        assert mask == 3527, mask
        assert interpretar_mascara_copter_457(mask) == "VELOCIDAD"
        assert interpretar_mascara_copter_457(0b0000110111100111) == "INVALIDA_PARADA", "máscara 3559 (R-01)"
        assert interpretar_mascara_copter_457(0b0000111111000111) == "VELOCIDAD", "máscara 4039 del TFG anterior"
        assert (mask & (1 << 9)) == 0, "FORCE_SET activo"
        assert mask & (1 << 10) and mask & (1 << 11), "yaw/yaw-rate deben ignorarse"
        assert (mask & (1 << 12)) == 0
        # La orden enviada lleva Vy = Vz = 0.
        enviados = []
        class FabricaMock:
            def set_position_target_local_ned_encode(self, *args):
                enviados.append(args)
                return args
        class VehMock:
            message_factory = FabricaMock()
            def send_mavlink(self, msg):
                pass
            def flush(self):
                pass
        if DRONEKIT_DISPONIBLE:
            enviar_velocidad_mavlink(VehMock(), 0.2, 0.0, 0.0)
            assert enviados[0][4] == 3527 and enviados[0][8:11] == (0.2, 0.0, 0.0), enviados
        return "UT-MAVLink-mask: 3527 es consigna de velocidad válida en 4.5.7 (modelo de la fuente); 3559 no"

    def ut_cierre_recursos_excepciones():
        mensajes = []
        class RecursoMock:
            def close(self):
                raise OSError("fallo simulado de cierre")
        ok = ejecutar_cierre_seguro("MOCK", RecursoMock().close, informar=mensajes.append)
        assert ok is False
        assert len(mensajes) == 1 and "OSError" in mensajes[0]
        mensajes.clear()
        ok = ejecutar_cierre_seguro("MOCK_OK", lambda: None, informar=mensajes.append)
        assert ok is True and "OK" in mensajes[0]
        return "UT-cierre-recursos: excepciones simuladas reportadas y cierre continúa"

    def ut_pasarela_bloquea_movimiento_enclavado():
        fsm_t, proc_t = nuevo_contexto()
        fsm_t.forzar_emergencia(transporte_roto=True)
        llamadas = []
        def tx_mock(veh, vx, vy, vz):
            llamadas.append((vx, vy, vz))
        ok_mov, estado_mov = despachar_orden_mavlink(tx_mock, object(), 0.12, fsm=fsm_t)
        assert not ok_mov and "BLOQUEADO" in estado_mov
        assert llamadas == [], "Se transmitió movimiento con enclavamiento activo"
        ok_cero, _ = despachar_orden_mavlink(tx_mock, object(), 0.0, fsm=fsm_t)
        assert ok_cero and llamadas == [(0.0, 0.0, 0.0)]
        return "UT-enclavamiento-pasarela: bloquea movimiento no nulo y permite solo orden cero"

    def ut_rearme_no_borra_fallo_transporte():
        fsm_t, proc_t = nuevo_contexto()
        fsm_t.forzar_emergencia(transporte_roto=True)
        ok = fsm_t.rearmar_sistema_supervisado(
            autorizacion_operador=True, enlace_verificado=True,
            vehiculo_desarmado=True, modo_verificado=True,
            calibracion_autorizada=True, transporte_verificado=True)
        assert not ok
        assert fsm_t.en_fallo_transporte_latched
        assert fsm_t.en_emergencia_latched
        return "UT-rearme-transporte: fallo de transporte exige reinicio/reconexión supervisados"

    def ut_rearme_negativo():
        fsm, proc = nuevo_contexto()
        fsm.forzar_emergencia(transporte_roto=True)
        rearmado_fallido = fsm.rearmar_sistema_supervisado(
            autorizacion_operador=False,
            enlace_verificado=True,
            vehiculo_desarmado=True,
            modo_verificado=True,
            calibracion_autorizada=True,
            transporte_verificado=True,
        )
        assert not rearmado_fallido, "UT-rearme-negativo-a"
        assert fsm.en_fallo_transporte_latched, "UT-rearme-negativo-b"
        return "UT-rearme-negativo [Aislada]: Rechazo de rearme sin autorización explícita"

    def ut_seleccion_id_objetivo():
        # Con el ID 3 delante de la cámara, la cadena de percepcion no lo acepta (objetivo 0).
        fsm, proc = nuevo_contexto()
        proc.detector.id_marcador = 3
        _, _, _, _, motivo, _ = paso_sim(fsm, proc, "GUIDED", "GUIDED", True, 100.0, 0.0, 1.0)
        assert "ID_OBJETIVO_NO_DETECTADO" in motivo and fsm.frames_consecutivos == 0, motivo
        proc.detector.id_marcador = ID_ARUCO_OBJETIVO
        _, _, _, _, motivo, _ = paso_sim(fsm, proc, "GUIDED", "GUIDED", True, 100.0, 0.0, 1.033)
        assert motivo == "OK" and fsm.frames_consecutivos == 1, motivo
        return "Selección del ID ArUco objetivo a través de percepcion (otro ID no cuenta como visión)"

    def ut_integridad_calibracion_y_dt():
        ok, motivo = validar_frame_y_calibracion(FRAME_T, True, mtx=mtx_t, dist=dist_t)
        assert ok and motivo == "OK"
        mtx_distinta = mtx_t.copy()
        mtx_distinta[0, 0] += 25.0
        ok, motivo = validar_frame_y_calibracion(FRAME_T, True, mtx=mtx_distinta, dist=dist_t)
        assert ok and motivo == "OK", "Una calibración válida no se compara con matrices embebidas"
        mtx_nan = mtx_t.copy()
        mtx_nan[0, 0] = np.nan
        ok, motivo = validar_frame_y_calibracion(FRAME_T, True, mtx=mtx_nan, dist=dist_t)
        assert not ok and "MATRICES" in motivo, motivo
        _, proc = nuevo_contexto()
        proc.kalman.reiniciar(100.0)
        for dt in (0.75, MAX_DT_CICLO_S):
            fallo_dt = False
            try:
                proc.kalman.predecir(dt)
            except ValueError:
                fallo_dt = True
            assert fallo_dt, f"Debe rechazarse dt={dt} (>= límite) en el filtro"
        return "UT-integridad [Aislada]: matrices no finitas y dt >= límite del filtro rechazados"

    def ut_16():
        cal, motivo = cargar_calibracion_optica(rutas_busqueda=["ruta_inexistente_aud05.npz"])
        assert cal is None and motivo == "BLOQUEADO_FALTA_NPZ", "UT-16a"
        with tempfile.NamedTemporaryFile(suffix=".npz", delete=False) as tmp:
            ruta_tmp = tmp.name
        try:
            mtx_falsa = np.array([[np.nan, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])
            np.savez(ruta_tmp, mtx=mtx_falsa, dist=dist_t)
            cal, motivo = cargar_calibracion_optica(rutas_busqueda=[ruta_tmp])
            assert cal is None and "BLOQUEADO_NPZ_INVALIDO" in motivo, ("UT-16b", motivo)

            mtx_local = mtx_t.copy()
            mtx_local[0, 0] += 5.0  # Calibración distinta pero estructuralmente válida.
            np.savez(ruta_tmp, mtx=mtx_local, dist=dist_t)
            cal, _ = cargar_calibracion_optica(rutas_busqueda=[ruta_tmp])
            assert cal is not None and abs(float(cal.mtx[0, 0]) - float(mtx_local[0, 0])) < 1e-9, "UT-16c"
        finally:
            if os.path.exists(ruta_tmp):
                os.remove(ruta_tmp)
        cal, motivo = cargar_calibracion_optica()
        assert cal is not None and cal.sha256.startswith("fa1d5267"), ("UT-16e: no es la calibración D-0", motivo)
        frame_720p = np.zeros((720, 1280, 3), dtype=np.uint8)
        ok_720, _ = validar_frame_y_calibracion(frame_720p, True, mtx=mtx_t, dist=dist_t)
        assert not ok_720, "UT-16d"
        return "UT-16 [Aislada]: .npz obligatorio sin respaldo, calibración oficial D-0 y resolución 640x480"

    def ut_17():
        fsm, proc = nuevo_contexto()
        modo_ant, t = "GUIDED", 0.0
        for _ in range(10):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.CONTROL_ACTIVO and ord_m > 0.0, "UT-17 previa"
        t += 0.600
        est, _, _, ord_m_bloqueo, _, modo_ant = paso_sim(
            fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA and ord_m_bloqueo == 0.0, "UT-17a"
        rearme_ok = fsm.rearmar_sistema_supervisado(autorizacion_operador=True, enlace_verificado=True, vehiculo_desarmado=True, modo_verificado=True, calibracion_autorizada=True, transporte_verificado=True)
        assert rearme_ok is True, "UT-17-rearme: rearme válido rechazado"
        t += 0.033
        est, _, _, ord_m_reval, _, modo_ant = paso_sim(
            fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.VALIDACION and fsm.frames_consecutivos == 1 and ord_m_reval is None, "UT-17b"
        return "UT-17 [Aislada]: Watchdog en CONTROL_ACTIVO ante pausa dt >= 0.5 s"

    def ut_18():
        # D-4: AUD-05 no conserva copias de la percepción y su ciclo entrega exactamente
        # la medida y la estimación de percepcion.ProcesadorVision.
        for nombre in ("ValidadorVisual", "FiltroKalmanCinematico", "seleccionar_marcador_objetivo",
                       "crear_detector_aruco", "MTX_RUNCAM_CALIBRADA", "DIST_RUNCAM_CALIBRADA"):
            assert nombre not in globals(), f"UT-18a: copia local {nombre} presente"
        fsm, proc = nuevo_contexto()
        ref = pc.ProcesadorVision(cal_t, detector=DetectorZ())
        secuencia = [100.0, 99.5, 99.0, None, 98.2, 97.9, 180.0, 97.0, 96.4, 96.0, 95.5, 95.1]
        t = 1.0
        for z in secuencia:
            t += 0.033
            proc.detector.z = z
            ref.detector.z = z
            r = ejecutar_ciclo_control_integrado(
                fsm=fsm, procesador=proc, frame=FRAME_T, modo_pixhawk="ALT_HOLD",
                modo_anterior="ALT_HOLD", t_actual=t, calibracion_autorizada_ok=True,
                dt_medidas_in=0.033, transmisor_mavlink=lambda *a: True, vehiculo_ref=None)
            rr = ref.procesar(FRAME_T, t)
            assert (r["z_candidata"] is not None) == rr.valida, ("UT-18b", z, r["motivo_rechazo"], rr.motivo)
            if rr.valida:
                assert r["z_candidata"] == rr.z, "UT-18c"
            assert r["z_estimada"] == rr.z_est and r["v_estimada"] == rr.v_est, "UT-18d"
        return "UT-18 [D-4]: sin copias locales; el ciclo usa la medida y la estimación de percepcion.py sin alterarlas"

    def ut_dt_limite_ciclo_integrado():
        fsm, proc = nuevo_contexto()
        llamadas = []

        def mock_transmisor(veh, vx, vy, vz):
            llamadas.append((vx, vy, vz))

        resultado = ejecutar_ciclo_control_integrado(
            fsm=fsm,
            procesador=proc,
            frame=FRAME_T,
            modo_pixhawk="GUIDED",
            modo_anterior="GUIDED",
            t_actual=time.monotonic(),
            calibracion_autorizada_ok=True,
            dt_medidas_in=MAX_DT_CICLO_S,
            transmisor_mavlink=mock_transmisor,
            vehiculo_ref=None,
        )

        assert resultado["estado_final"] == EstadoVuelo.EMERGENCIA
        assert resultado["orden_mavlink"] == 0.0
        assert resultado["motivo_rechazo"].startswith("PAUSA_CICLO_EXCESIVA")
        assert llamadas and llamadas[0] == (0.0, 0.0, 0.0)

        return (
            "UT-dt-integrado: dt exactamente en el límite provoca "
            "EMERGENCIA e intento de orden cero"
        )


    def ut_frame_estricto():
        assert validar_frame_y_calibracion(FRAME_T, True, mtx=mtx_t, dist=dist_t)[0]
        casos = [
            (None, "FRAME_NO_ES_NUMPY_NDARRAY"),
            (np.zeros((480, 640), dtype=np.uint8), "FRAME_DIMENSIONES_INVALIDAS"),
            (np.zeros((480, 640, 4), dtype=np.uint8), "FRAME_NO_ES_BGR_DE_TRES_CANALES"),
            (np.zeros((480, 640, 3), dtype=object), "FRAME_DTYPE_NO_COMPATIBLE"),
        ]
        for frame, esperado in casos:
            ok, motivo = validar_frame_y_calibracion(frame, True, mtx=mtx_t, dist=dist_t)
            assert not ok and esperado in motivo, (esperado, motivo)
        return "UT-frame-estricto: ndarray, dimensiones, canales BGR y dtype"

    def ut_dt_invalidos_no_vision():
        for dt in (None, float("nan"), float("inf"), 0.0, -0.1, True, "0.03"):
            fsm_t, proc_t = nuevo_contexto()
            llamadas = []
            class DetectorNoDebeEjecutarse:
                def detectMarkers(self, gray):
                    llamadas.append("vision")
                    raise AssertionError("No debe ejecutarse visión con dt inválido")
            proc_t.detector = DetectorNoDebeEjecutarse()
            resultado = ejecutar_ciclo_control_integrado(
                fsm=fsm_t, procesador=proc_t, frame=FRAME_T,
                modo_pixhawk="GUIDED", modo_anterior="GUIDED", t_actual=1.0,
                calibracion_autorizada_ok=True,
                dt_medidas_in=dt, transmisor_mavlink=lambda *args: True,
                vehiculo_ref=None,
            )
            assert resultado["estado_final"] == EstadoVuelo.EMERGENCIA
            assert "DT_INVALIDO" in resultado["motivo_rechazo"]
            assert not llamadas
        return "UT-dt-invalidos: NaN/inf/cero/negativo/no numérico/bool bloquean visión"

    def ut_pose_externa_transformacion():
        # Marcador frontal vertical a 2 m; rotación cámara-marcador ideal diag(1,-1,-1).
        R_cm = np.diag([1.0, -1.0, -1.0])
        rvec_test, _ = cv2.Rodrigues(R_cm)
        pose = calcular_pose_externa_ned(rvec_test, np.array([[0.0], [0.0], [200.0]]), 0.0, [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
        assert abs(pose["x_ned_m"] - 2.0) < 1e-5, pose
        assert abs(pose["y_ned_m"]) < 1e-5, pose
        assert abs(pose["z_ned_m"] + 1.5) < 1e-5, pose
        assert pose["frame"] == "LOCAL_NED" and pose["units"] == "m_rad"
        assert abs(abs(pose["yaw_rad"]) - np.pi) < 1e-5, pose
        return "UT-VISION-POSE: solvePnP cm->m, transformación pared/NED y orientación sintética"

    def ut_id_objetivo_none_rechazado():
        for id_malo in (None, -1, 50, "0"):
            rechazado = False
            try:
                pc.ProcesadorVision(cal_t, id_objetivo=id_malo, detector=DetectorZ())
            except ValueError:
                rechazado = True
            assert rechazado, f"ID objetivo {id_malo!r} aceptado"
        assert ID_ARUCO_OBJETIVO == 0
        return "UT-ARUCO-ID: ID objetivo ausente o fuera de DICT_4X4_50 rechazado; el configurado es el 0"

    def ut_bloqueo_hasta_ekf_valido():
        fsm = FSM_Seguridad()
        t = 0.0
        for i in range(FRAMES_VALIDACION_REQ):
            t += 0.033
            estado = fsm.actualizar(True, t, navegacion_ekf_valida=False)
        assert estado == EstadoVuelo.VALIDACION and fsm.frames_consecutivos == FRAMES_VALIDACION_REQ
        t += 0.033
        estado = fsm.actualizar(True, t, navegacion_ekf_valida=True)
        assert estado == EstadoVuelo.CONTROL_ACTIVO
        return "UT-EKF-GATE: diez frames no autorizan control hasta que EKF/fuente externa sean válidos"

    def ut_publicador_vision_mavlink_mock():
        global DRONEKIT_DISPONIBLE, mavutil
        dronekit_original = DRONEKIT_DISPONIBLE
        mavutil_original = globals().get("mavutil", None)
        class Mensaje:
            def __init__(self, *args):
                self.args = args
        class Dialecto:
            MAVLink_vision_position_estimate_message = Mensaje
            MAVLink_vision_speed_estimate_message = Mensaje
        class VehiculoMock:
            def __init__(self):
                self.mensajes = []
                self.flushes = 0
            def send_mavlink(self, msg):
                self.mensajes.append(msg)
            def flush(self):
                self.flushes += 1
        try:
            DRONEKIT_DISPONIBLE = True
            class UtilMock:
                mavlink = Dialecto()
            mavutil = UtilMock()
            pub = PublicadorVisionMavlink()
            veh = VehiculoMock()
            p1 = {"x_ned_m": 1.0, "y_ned_m": 2.0, "z_ned_m": -1.5,
                  "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": 0.2}
            ok1, _ = pub.publicar(veh, p1, t_monotonic=1.0)
            assert ok1 and len(veh.mensajes) == 1
            p2 = dict(p1); p2["x_ned_m"] = 1.04
            ok2, _ = pub.publicar(veh, p2, t_monotonic=1.04)
            assert ok2 and len(veh.mensajes) == 3 and veh.flushes == 2
            assert pub.poses_publicadas == 2
            # D-1: un hueco < 0,5 s conserva el historial; la velocidad se deriva de dos
            # poses reales (la de antes y la de después del hueco).
            p3 = dict(p2); p3["x_ned_m"] = 1.10
            ok3, estado3 = pub.publicar(veh, p3, t_monotonic=1.44)
            assert ok3 and estado3 == "POSE_Y_VELOCIDAD_PUBLICADAS" and pub.poses_publicadas == 3, estado3
            assert len(veh.mensajes) == 5 and abs(veh.mensajes[-1].args[1] - 0.06 / 0.40) < 1e-9
            # Hueco >= 0,5 s: no es fallo de transporte; reinicia historial y no deriva
            # velocidad a través del hueco.
            ok4, estado4 = pub.publicar(veh, p3, t_monotonic=1.95)
            assert ok4 and "HUECO" in estado4, estado4
            assert len(veh.mensajes) == 6, "UT-VISION-TX-MOCK: se derivó velocidad a través del hueco"
            assert pub.poses_publicadas == 1, "UT-VISION-TX-MOCK: el recuento de poses no se reinició"
            return "UT-VISION-TX-MOCK: separa pose/velocidad; hueco < 0,5 s conserva el historial; >= 0,5 s lo reinicia sin fallo de transporte"
        finally:
            DRONEKIT_DISPONIBLE = dronekit_original
            if mavutil_original is None:
                globals().pop("mavutil", None)
            else:
                mavutil = mavutil_original

    # ------------------------------------------------------------------
    # Pruebas de la Fase 1 (estados, intervención, disponibilidad, recuperación).
    # Todas son de software con vehículo, cámara y enlace simulados.
    # ------------------------------------------------------------------
    def llevar_a_control(fsm, proc, t=0.0, z=100.0):
        modo_ant = "GUIDED"
        for _ in range(FRAMES_VALIDACION_REQ):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, z, 0.0, t)
        assert est == EstadoVuelo.CONTROL_ACTIVO and ord_m > 0.0, "setup CONTROL_ACTIVO"
        return modo_ant, t

    def ut_f1_salida_a_modo_no_piloto():
        fsm, proc = nuevo_contexto()
        modo_ant, t = llevar_a_control(fsm, proc)
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "LAND", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA and fsm.en_emergencia_latched and ord_m is None, "F1-LAND-a"
        assert fsm.causa_emergencia == "SALIDA_DE_GUIDED_A_LAND", fsm.causa_emergencia
        # Volver a GUIDED sin pasar por el piloto no reanuda: solo ceros.
        for _ in range(12):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
            assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0, "F1-LAND-b"
        assert fsm.causa_emergencia == "SALIDA_DE_GUIDED_A_LAND", "F1-LAND-c: causa no conservada"
        assert fsm.frames_consecutivos == FRAMES_VALIDACION_REQ, "F1-LAND-d: visión no contada en EMERGENCIA"
        # El piloto toma el mando (ALT_HOLD): se libera; la validación visual se conserva.
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "ALT_HOLD", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.VALIDACION and not fsm.en_emergencia_latched and ord_m is None, "F1-LAND-e"
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.CONTROL_ACTIVO and ord_m > 0.0, "F1-LAND-f"
        # Un enclavamiento de transporte no lo libera el piloto.
        fsm.forzar_emergencia(transporte_roto=True, causa="PRUEBA_TRANSPORTE")
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "ALT_HOLD", True, 100.0, 0.0, t)
        assert est == EstadoVuelo.EMERGENCIA and fsm.en_fallo_transporte_latched, "F1-LAND-g"
        return "F1-MODO: salida a LAND/modo no piloto enclava con causa; solo el piloto (ALT_HOLD/STABILIZE) la libera; transporte no"

    def ut_f1_disponibilidad_vigilada_en_control():
        fsm, proc = nuevo_contexto()
        modo_ant, t = llevar_a_control(fsm, proc)
        t += 0.033
        est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t, nav=False)
        assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0, "F1-DISP-a"
        assert fsm.causa_emergencia == "DISPONIBILIDAD_PERDIDA_EN_CONTROL", fsm.causa_emergencia
        # Recuperar la disponibilidad no reanuda por sí solo.
        for _ in range(15):
            t += 0.033
            est, _, _, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, 100.0, 0.0, t, nav=True)
            assert est == EstadoVuelo.EMERGENCIA and ord_m == 0.0, "F1-DISP-b"
        # Valor por defecto cerrado: sin disponibilidad explícita no se entra en control.
        fsm2 = FSM_Seguridad()
        for i in range(15):
            est2 = fsm2.actualizar(True, 0.033 * (i + 1))
        assert est2 == EstadoVuelo.VALIDACION, "F1-DISP-c"
        return "F1-DISP: pérdida de disponibilidad en CONTROL_ACTIVO enclava; su recuperación no reanuda; por defecto cerrado"

    def ut_f1_rearme_sin_emergencia():
        fsm, proc = nuevo_contexto()
        modo_ant, t = llevar_a_control(fsm, proc)
        ok = fsm.rearmar_sistema_supervisado(autorizacion_operador=True, enlace_verificado=True, vehiculo_desarmado=True,
                                             modo_verificado=True, calibracion_autorizada=True, transporte_verificado=True)
        assert ok is False and fsm.estado == EstadoVuelo.CONTROL_ACTIVO, "F1-R"
        return "F1-REARME: 'r' sin emergencia enclavada no altera el estado"

    def ut_f1_consigna_y_admision():
        # Admisión 20-250 cm (límites inclusivos) y saturación de la consigna P.
        val = pc.ValidadorVisual()   # el mismo que usa AUD-05 a través de percepcion (D-4)
        for z, esperado in ((19.9, False), (20.0, True), (250.0, True), (250.1, False)):
            ok, mot = val.auditar(z, 0.5)
            assert ok is esperado, (z, mot)
        for z, v_esp in ((125.0, 0.30), (120.0, 0.30), (100.0, 0.16), (80.0, 0.0), (65.0, -0.12), (40.0, -0.30)):
            fsm, proc = nuevo_contexto()
            modo_ant, t = "GUIDED", 0.0
            for _ in range(60):
                t += 0.033
                est, _, v_s, ord_m, _, modo_ant = paso_sim(fsm, proc, modo_ant, "GUIDED", True, z, 0.0, t)
            assert est == EstadoVuelo.CONTROL_ACTIVO and abs(ord_m - v_esp) < 0.005, (z, ord_m)
        return "F1-DIST: admisión 20-250 cm; consigna saturada a +/-0,30 m/s fuera de 42,5-117,5 cm"

    # --- Ciclo integrado con publicador y enlace simulados ---
    class VehiculoSim:
        def __init__(self):
            self.mensajes = 0
            self.fallar_publicacion = False
        def send_mavlink(self, msg):
            if self.fallar_publicacion:
                raise RuntimeError("enlace de visión simulado caído")
            self.mensajes += 1
        def flush(self):
            pass

    class EscenarioIntegrado:
        """Reproduce el ciclo de main(): disponibilidad simplificada = GUIDED + selección + 10 poses."""
        def __init__(self, modo_inicial):
            self.fsm, self.proc = nuevo_contexto()
            self.pub = PublicadorVisionMavlink()
            self.veh = VehiculoSim()
            self.det = self.proc.detector
            self.tx = []
            self.modo_ant = modo_inicial
            self.sel = False
            self.t = 10.0
        def transmisor(self, veh, vx, vy, vz):
            self.tx.append(vx)
        def paso(self, modo, dt=0.034, frame=None):
            self.t += dt
            self.sel = actualizar_seleccion_guided(self.sel, self.modo_ant, modo, True)
            disp = modo == "GUIDED" and self.sel and self.pub.poses_publicadas >= FRAMES_VALIDACION_REQ
            r = ejecutar_ciclo_control_integrado(
                fsm=self.fsm, procesador=self.proc, frame=FRAME_T if frame is None else frame, modo_pixhawk=modo,
                modo_anterior=self.modo_ant, t_actual=self.t, calibracion_autorizada_ok=True,
                dt_medidas_in=dt, transmisor_mavlink=self.transmisor,
                vehiculo_ref=self.veh, rumbo_normal_pared_deg=0.0,
                offset_camara_cuerpo_m=[0.0, 0.0, 0.0], origen_ekf_en_pared_m=[0.0, 0.0, 0.0],
                publicador_vision=self.pub, navegacion_ekf_valida=disp)
            self.modo_ant = modo
            return r

    def con_mavlink_simulado(funcion):
        global DRONEKIT_DISPONIBLE, mavutil
        dronekit_original = DRONEKIT_DISPONIBLE
        mavutil_original = globals().get("mavutil", None)
        class Mensaje:
            def __init__(self, *args):
                self.args = args
        class UtilMock:
            class mavlink:
                MAVLink_vision_position_estimate_message = Mensaje
                MAVLink_vision_speed_estimate_message = Mensaje
        try:
            DRONEKIT_DISPONIBLE = True
            mavutil = UtilMock()
            return funcion()
        finally:
            DRONEKIT_DISPONIBLE = dronekit_original
            if mavutil_original is None:
                globals().pop("mavutil", None)
            else:
                mavutil = mavutil_original

    def ut_f1_entrada_guided_con_publicacion():
        def cuerpo():
            e = EscenarioIntegrado("ALT_HOLD")
            for _ in range(25):
                r = e.paso("ALT_HOLD")
            assert e.pub.poses_publicadas >= FRAMES_VALIDACION_REQ and e.tx == [], "F1-R02-a"
            r = e.paso("GUIDED")
            assert not e.fsm.en_fallo_transporte_latched, "F1-R02-b: entrar en GUIDED enclavó transporte"
            assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO and e.tx and e.tx[-1] > 0.0, r
            for _ in range(30):
                r = e.paso("GUIDED")
            assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO and not e.fsm.en_fallo_transporte_latched, "F1-R02-c"
            return "F1-R02: seleccionar GUIDED con publicación activa inicia control sin fallo de transporte"
        return con_mavlink_simulado(cuerpo)

    def ut_f1_salida_guided_validacion_con_publicacion():
        def cuerpo():
            e = EscenarioIntegrado("GUIDED")    # Arranque ya en GUIDED: no hay selección observada
            for _ in range(25):
                r = e.paso("GUIDED")
            assert r["estado_final"] == EstadoVuelo.VALIDACION and e.tx == [], "F1-R76: GUIDED previo al arranque inició control"
            for _ in range(30):
                r = e.paso("ALT_HOLD")
            assert not e.fsm.en_fallo_transporte_latched and r["estado_final"] == EstadoVuelo.VALIDACION, "F1-R44"
            assert r["estado_vision_tx"] != "NO_PUBLICADA", "F1-R44: la publicación se interrumpió"
            return "F1-R44/R76: salir de GUIDED en VALIDACION no enclava; GUIDED previo al arranque no inicia control"
        return con_mavlink_simulado(cuerpo)

    def ut_f1_hueco_no_es_fallo_transporte():
        def cuerpo():
            e = EscenarioIntegrado("ALT_HOLD")
            for _ in range(20):
                e.paso("ALT_HOLD")
            e.paso("ALT_HOLD", dt=0.30)            # ciclo lento aislado (0,25-0,5 s)
            for _ in range(20):
                r = e.paso("ALT_HOLD")
            assert not e.fsm.en_fallo_transporte_latched and not e.fsm.en_emergencia_latched, "F1-I10"
            assert r["estado_vision_tx"] != "NO_PUBLICADA", "F1-I10: no se reanudó la publicación"
            return "F1-I10: un hueco de 0,30 s en VALIDACION reinicia la cuenta y la publicación sin fallo irrecuperable"
        return con_mavlink_simulado(cuerpo)

    def ut_f1_cero_tras_fallo_publicacion():
        def cuerpo():
            e = EscenarioIntegrado("ALT_HOLD")
            for _ in range(20):
                e.paso("ALT_HOLD")
            for _ in range(5):
                r = e.paso("GUIDED")
            assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO and e.tx[-1] > 0.0, "F1-R03 setup"
            n_tx = len(e.tx)
            e.veh.fallar_publicacion = True
            r = e.paso("GUIDED")
            if r["estado_vision_tx"] == "LIMITADO_FRECUENCIA":
                r = e.paso("GUIDED")
            assert e.fsm.en_fallo_transporte_latched and r["estado_final"] == EstadoVuelo.EMERGENCIA, r
            assert len(e.tx) > n_tx and e.tx[-1] == 0.0, "F1-R03: no se envió la orden cero tras el fallo de publicación"
            assert r["resultado_transporte"] == "CERO_ENVIADO_CON_TRANSPORTE_ENCLAVADO", r["resultado_transporte"]
            assert "FALLO_PUBLICACION_VISION" in e.fsm.causa_emergencia
            return "F1-R03: tras fallo de publicación en control se intenta la orden cero en el mismo ciclo"
        return con_mavlink_simulado(cuerpo)

    def ut_f1_vision_publicada_en_emergencia():
        def cuerpo():
            e = EscenarioIntegrado("ALT_HOLD")
            for _ in range(20):
                e.paso("ALT_HOLD")
            for _ in range(5):
                r = e.paso("GUIDED")
            assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO, "F1-R05 setup"
            e.det.z = None
            for _ in range(15):   # 15 x 34 ms > 0,5 s: D-1 agotada
                r = e.paso("GUIDED")
            assert r["estado_final"] == EstadoVuelo.EMERGENCIA
            causa = e.fsm.causa_emergencia
            assert causa.startswith("PERDIDA_VISION_EN_CONTROL"), causa
            e.det.z = 100.0
            publicadas = []
            for _ in range(20):
                r = e.paso("GUIDED")
                publicadas.append(r["estado_vision_tx"])
                assert r["estado_final"] == EstadoVuelo.EMERGENCIA and e.tx[-1] == 0.0, "F1-R05: control reanudado"
            assert any(p.startswith("POSE") for p in publicadas), "F1-R05: sin publicación de visión en EMERGENCIA"
            assert e.fsm.causa_emergencia == causa, "F1-I05: causa no conservada"
            return "F1-R05/I05: en EMERGENCIA se publica visión validada sin reanudar control y se conserva la causa"
        return con_mavlink_simulado(cuerpo)

    def ut_f1_evaluar_disponibilidad():
        class Obj:
            def __init__(self, **kw):
                self.__dict__.update(kw)
        params_ok = {"VISO_TYPE": 1.0, "VISO_POS_X": 0.0, "VISO_POS_Y": 0.0, "VISO_POS_Z": 0.0,
                     "EK3_SRC1_POSXY": 6.0, "EK3_SRC1_VELXY": 6.0, "EK3_SRC1_POSZ": 1.0,
                     "EK3_SRC1_VELZ": 6.0, "EK3_SRC1_YAW": 6.0}
        def veh(**cambios):
            base = dict(parameters=dict(params_ok), last_heartbeat=0.2, ekf_ok=True, armed=True,
                        system_status=Obj(state="ACTIVE"),
                        location=Obj(local_frame=Obj(north=0.1, east=0.0, down=-1.5)))
            base.update(cambios)
            return Obj(**base)
        anterior = os.environ.get("AUD05_EKF_FUSION_CONFIRMADA")
        os.environ["AUD05_EKF_FUSION_CONFIRMADA"] = "1"
        try:
            assert evaluar_disponibilidad_control(veh(), "GUIDED", True, 10) == (True, "DISPONIBLE")
            casos = [
                ((veh(), "ALT_HOLD", True, 10), "MODO_NO_GUIDED"),
                ((veh(), "GUIDED", False, 10), "SELECCION_GUIDED_NO_OBSERVADA"),
                ((veh(armed=False), "GUIDED", True, 10), "VEHICULO_NO_ARMADO"),
                ((veh(system_status=Obj(state="CRITICAL")), "GUIDED", True, 10), "ESTADO_SISTEMA_CRITICAL"),
                ((veh(last_heartbeat=2.5), "GUIDED", True, 10), "HEARTBEAT_ANTIGUO"),
                ((veh(ekf_ok=False), "GUIDED", True, 10), "EKF_NO_REPORTA_ESTADO_OK"),
                ((veh(), "GUIDED", True, 9), "POSES_VISION_INSUFICIENTES"),
            ]
            # Configuración EKF del .param de referencia (GPS, VISO_TYPE=0): no disponible.
            params_gps = dict(params_ok, VISO_TYPE=0.0, EK3_SRC1_POSXY=3.0, EK3_SRC1_VELXY=3.0, EK3_SRC1_VELZ=3.0)
            casos.append(((veh(parameters=params_gps), "GUIDED", True, 10), "PARAMETRO_EKF_INCOMPATIBLE:VISO_TYPE"))
            # A-12: la altura de la visión no es la configuración decidida; la guiñada admite
            # brújula (1) o visión (6) hasta el SITL, pero no otras fuentes (2 = GPS).
            casos.append(((veh(parameters=dict(params_ok, EK3_SRC1_POSZ=6.0)), "GUIDED", True, 10),
                          "PARAMETRO_EKF_INCOMPATIBLE:EK3_SRC1_POSZ"))
            casos.append(((veh(parameters=dict(params_ok, EK3_SRC1_YAW=2.0)), "GUIDED", True, 10),
                          "PARAMETRO_EKF_INCOMPATIBLE:EK3_SRC1_YAW"))
            for yaw in (1.0, 6.0):
                assert evaluar_disponibilidad_control(veh(parameters=dict(params_ok, EK3_SRC1_YAW=yaw)),
                                                      "GUIDED", True, 10) == (True, "DISPONIBLE"), yaw
            # R-10: VISO_TYPE=3 (VOXL/T265 en 4.5.7) no es la conexión MAVLink que usa AUD-05.
            casos.append(((veh(parameters=dict(params_ok, VISO_TYPE=3.0)), "GUIDED", True, 10),
                          "PARAMETRO_EKF_INCOMPATIBLE:VISO_TYPE=3.0"))
            for args, esperado in casos:
                ok, motivo = evaluar_disponibilidad_control(*args)
                assert ok is False and esperado in motivo, (esperado, motivo)
        finally:
            if anterior is None:
                os.environ.pop("AUD05_EKF_FUSION_CONFIRMADA", None)
            else:
                os.environ["AUD05_EKF_FUSION_CONFIRMADA"] = anterior
        return "F1-DISPONIBILIDAD: modo, selección observada, armado, estado, heartbeat, EKF, fuente externa y poses"

    def ut_f1_seleccion_guided():
        f = actualizar_seleccion_guided
        assert f(False, "ALT_HOLD", "GUIDED", True) is True, "selección normal"
        assert f(True, "GUIDED", "GUIDED", True) is True, "se mantiene en GUIDED"
        assert f(False, "GUIDED", "GUIDED", True) is False, "GUIDED previo al arranque"
        assert f(False, "DESCONOCIDO", "GUIDED", True) is False, "tras modo desconocido"
        assert f(False, "STABILIZE", "GUIDED", False) is False, "seleccionado desarmado"
        assert f(True, "GUIDED", "GUIDED", False) is False, "desarme en GUIDED"
        assert f(False, "GUIDED", "GUIDED", True) is False, "rearmar en GUIDED sin nueva selección"
        assert f(True, "GUIDED", "ALT_HOLD", True) is False, "salida de GUIDED"
        assert f(False, "LAND", "GUIDED", True) is True, "selección desde LAND/RTL con SWC"
        return "F1-SELECCION: GUIDED cuenta como intención solo si se observa el paso con el vehículo armado"

    def ut_f1_land_rtl_sin_ordenes():
        def cuerpo():
            for modo in ("LAND", "RTL"):
                e = EscenarioIntegrado("ALT_HOLD")
                for _ in range(20):
                    e.paso("ALT_HOLD")
                for _ in range(5):
                    r = e.paso("GUIDED")
                assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO, "setup"
                n_tx = len(e.tx)
                for _ in range(20):
                    r = e.paso(modo)
                    assert r["orden_mavlink"] is None, (modo, r["orden_mavlink"])
                assert len(e.tx) == n_tx, f"{modo}: se enviaron consignas en {modo}"
                assert r["estado_final"] == EstadoVuelo.EMERGENCIA and e.fsm.causa_emergencia == f"SALIDA_DE_GUIDED_A_{modo}"
                assert r["estado_vision_tx"] != "NO_PUBLICADA", f"{modo}: se dejó de publicar visión"
                # Recuperación: el piloto, no LAND/RTL.
                r = e.paso("ALT_HOLD")
                assert not e.fsm.en_emergencia_latched and r["estado_final"] == EstadoVuelo.VALIDACION
            return "F1-LAND/RTL: sin consignas en LAND/RTL, visión publicada, recuperación por el piloto"
        return con_mavlink_simulado(cuerpo)


    # ------------------------------------------------------------------
    # Pruebas de la Fase 3, D-1 (tolerancia de 0,5 s en CONTROL_ACTIVO).
    # ------------------------------------------------------------------
    def control_en_escenario(e):
        for _ in range(20):
            e.paso("ALT_HOLD", dt=0.034)
        for _ in range(5):
            r = e.paso("GUIDED", dt=0.034)
        assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO and e.tx[-1] > 0.0, "setup D-1"
        return r

    def ut_f3_d1_huecos_tolerados():
        def cuerpo():
            for n in (1, 3, 13):   # 13 x 34 ms: la medida vuelve a los 0,48 s (< 0,5 s)
                e = EscenarioIntegrado("ALT_HOLD")
                control_en_escenario(e)
                n_msg, n_poses, n_tx = e.veh.mensajes, e.pub.poses_publicadas, len(e.tx)
                e.det.z = None
                for _ in range(n):
                    r = e.paso("GUIDED", dt=0.034)
                    assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO and e.fsm.en_hueco_vision, (n, r["transicion"])
                    assert r["orden_mavlink"] == 0.0 and r["estado_vision_tx"] == "NO_PUBLICADA", (n, r["orden_mavlink"])
                assert e.veh.mensajes == n_msg, f"D-1 ({n}): se publicó al EKF durante el hueco"
                assert e.pub.poses_publicadas == n_poses, f"D-1 ({n}): se borró el historial de poses"
                assert e.tx[n_tx:] == [0.0] * n, f"D-1 ({n}): orden distinta de 0 en el hueco"
                e.det.z = 100.0
                r = e.paso("GUIDED", dt=0.034)
                assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO and not e.fsm.en_hueco_vision, (n, r)
                assert r["orden_mavlink"] > 0.0, f"D-1 ({n}): el control no se reanudó"
                assert r["estado_vision_tx"].startswith("POSE"), f"D-1 ({n}): la publicación no se reanudó: {r['estado_vision_tx']}"
                assert e.pub.poses_publicadas == n_poses + 1 and not e.fsm.en_emergencia_latched
            return "F3-D1: huecos de 1, 3 y 13 fotogramas (hasta 0,48 s): control con orden 0, sin poses al EKF ni borrado del historial; reanuda al volver la medida"
        return con_mavlink_simulado(cuerpo)

    def ut_f3_d1_hueco_agotado():
        def cuerpo():
            e = EscenarioIntegrado("ALT_HOLD")
            control_en_escenario(e)
            e.det.z = None
            estados = [e.paso("GUIDED", dt=0.034)["estado_final"] for _ in range(15)]
            assert estados[:14] == [EstadoVuelo.CONTROL_ACTIVO] * 14, estados
            assert estados[14] == EstadoVuelo.EMERGENCIA, "D-1: el 15.º fotograma perdido (0,51 s) debe enclavar"
            assert e.fsm.causa_emergencia.startswith("PERDIDA_VISION_EN_CONTROL"), e.fsm.causa_emergencia
            e.det.z = 100.0
            for _ in range(15):
                r = e.paso("GUIDED", dt=0.034)
                assert r["estado_final"] == EstadoVuelo.EMERGENCIA and r["orden_mavlink"] == 0.0, "D-1: se reanudó sin el piloto"
            return "F3-D1: 15 fotogramas (0,5 s) sin visión enclavan PERDIDA_VISION_EN_CONTROL; recuperar la visión no reanuda"
        return con_mavlink_simulado(cuerpo)

    def ut_f3_d1_disponibilidad_en_hueco():
        fsm = FSM_Seguridad()
        t = 0.0
        for _ in range(FRAMES_VALIDACION_REQ):
            t += 1 / 30
            fsm.actualizar(True, t, navegacion_ekf_valida=True)
        assert fsm.estado == EstadoVuelo.CONTROL_ACTIVO
        t += 1 / 30
        assert fsm.actualizar(False, t, navegacion_ekf_valida=True) == EstadoVuelo.CONTROL_ACTIVO
        t += 1 / 30
        assert fsm.actualizar(False, t, navegacion_ekf_valida=False) == EstadoVuelo.EMERGENCIA
        assert fsm.causa_emergencia == "DISPONIBILIDAD_PERDIDA_EN_CONTROL", fsm.causa_emergencia
        # Una pausa del ciclo sin hueco previo sigue siendo watchdog, no pérdida de visión.
        fsm2 = FSM_Seguridad()
        t = 0.0
        for _ in range(FRAMES_VALIDACION_REQ):
            t += 1 / 30
            fsm2.actualizar(True, t, navegacion_ekf_valida=True)
        fsm2.actualizar(True, t + 0.6, navegacion_ekf_valida=True)
        assert fsm2.causa_emergencia.startswith("WATCHDOG_FSM"), fsm2.causa_emergencia
        return "F3-D1: la disponibilidad se vigila durante el hueco; una pausa sin hueco sigue siendo WATCHDOG_FSM"

    def ut_f3_d1_perdida_video_cuenta_como_hueco():
        def cuerpo():
            e = EscenarioIntegrado("ALT_HOLD")
            control_en_escenario(e)
            negro = np.zeros((480, 640, 3), dtype=np.uint8)
            r = e.paso("GUIDED", dt=0.034, frame=negro)
            assert r["motivo_rechazo"].startswith("PERDIDA_VIDEO"), r["motivo_rechazo"]
            assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO and r["orden_mavlink"] == 0.0
            r = e.paso("GUIDED", dt=0.034)   # transición negro -> imagen: D-2 también la descarta
            assert r["motivo_rechazo"].startswith("PERDIDA_VIDEO") and r["orden_mavlink"] == 0.0, r["motivo_rechazo"]
            r = e.paso("GUIDED", dt=0.034)
            assert r["estado_final"] == EstadoVuelo.CONTROL_ACTIVO and r["orden_mavlink"] > 0.0
            return "F3-D1/D-2: un fotograma de pérdida de vídeo cuenta como hueco tolerado (orden 0) y el control se reanuda"
        return con_mavlink_simulado(cuerpo)

    pruebas = [
        ut_pose_externa_transformacion, ut_id_objetivo_none_rechazado, ut_bloqueo_hasta_ekf_valido, ut_publicador_vision_mavlink_mock,
        ut_01, ut_02, ut_03, ut_04, ut_05, ut_06, ut_07, ut_08, ut_09,
        ut_10, ut_11, ut_12, ut_13, ut_14, ut_15, ut_15f, ut_mascara_mavlink_velocidad, ut_cierre_recursos_excepciones, ut_pasarela_bloquea_movimiento_enclavado, ut_rearme_no_borra_fallo_transporte, ut_rearme_negativo,
        ut_frame_estricto, ut_dt_invalidos_no_vision, ut_seleccion_id_objetivo, ut_integridad_calibracion_y_dt, ut_16, ut_17, ut_18, ut_dt_limite_ciclo_integrado,
        ut_f1_salida_a_modo_no_piloto, ut_f1_disponibilidad_vigilada_en_control, ut_f1_rearme_sin_emergencia,
        ut_f1_consigna_y_admision, ut_f1_entrada_guided_con_publicacion, ut_f1_salida_guided_validacion_con_publicacion,
        ut_f1_hueco_no_es_fallo_transporte, ut_f1_cero_tras_fallo_publicacion, ut_f1_vision_publicada_en_emergencia,
        ut_f1_evaluar_disponibilidad, ut_f1_seleccion_guided, ut_f1_land_rtl_sin_ordenes,
        ut_f3_d1_huecos_tolerados, ut_f3_d1_hueco_agotado, ut_f3_d1_disponibilidad_en_hueco,
        ut_f3_d1_perdida_video_cuenta_como_hueco,
    ]

    fallos = 0
    for fn_prueba in pruebas:
        try:
            descripcion = fn_prueba()
            print(f"  [PASS] {descripcion}")
        except Exception as exc:
            fallos += 1
            print(f"  [FAIL] {fn_prueba.__name__}: {type(exc).__name__}: {exc}")

    print("=" * 80)
    print(f"RESULTADO DE EJECUCIÓN EN CONSOLA: {len(pruebas) - fallos}/{len(pruebas)} FUNCIONES DE PRUEBA SUPERADAS")
    print("=" * 80)
    return fallos


def ejecutar_cierre_seguro(nombre, accion, informar=print):
    """Ejecuta una operación de cierre aislada y comunica su resultado sin ocultar excepciones."""
    try:
        accion()
        informar(f"[CIERRE] {nombre}: OK (llamada completada; recurso físico no verificado)")
        return True
    except Exception as exc:
        informar(f"[CIERRE] {nombre}: ERROR {type(exc).__name__}: {exc}")
        return False


# ==========================================
# 9. BUCLE PRINCIPAL DE VUELO Y DRY-RUN
# ==========================================
def main():
    if os.environ.get("AUD05_HABILITAR_VUELO_AUTONOMO") != "1":
        print("[BLOQUEO DE SEGURIDAD] El vuelo autónomo está deshabilitado por defecto.")
        print("La ejecución está bloqueada por defecto. No active esta variable para saltarse la validación; requiere checklist, SITL y banco.")
        print("Esta variable no certifica seguridad ni sustituye los enclavamientos físicos y la supervisión del piloto.")
        return
    if os.environ.get("AUD05_MAVLINK_CONFIG_VALIDADA") != "1":
        print("[BLOQUEO DE SEGURIDAD] Falta AUD05_MAVLINK_CONFIG_VALIDADA=1.")
        print("No se inicia el control hasta validar type_mask, frame y ejes con el firmware/vehículo exactos en SITL o banco.")
        print("No establezca esta variable solo para saltarse el bloqueo: requiere evidencia de la prueba de integración.")
        return
    requisitos_previos = {
        "AUD05_VISION_EKF_VALIDADA": "1",
        "AUD05_MARCO_NED_VALIDADO": "1",
        "AUD05_EXTRINSECOS_CAMARA_VALIDADOS": "1",
        "AUD05_EKF_FUSION_CONFIRMADA": "1",
    }
    ausentes = [k for k, v in requisitos_previos.items() if os.environ.get(k) != v]
    if ausentes:
        print("[BLOQUEO DE SEGURIDAD] Falta evidencia de integración externa: " + ", ".join(ausentes))
        print("No se inicia el bucle de control. Estas confirmaciones requieren pruebas SITL/banco y revisión de Mission Planner.")
        return
    try:
        rumbo_normal_pared_deg, offset_camara_cuerpo_m, origen_ekf_en_pared_m = leer_configuracion_geometrica_entorno()
    except ValueError as exc:
        print(f"[BLOQUEO DE SEGURIDAD] Geometría externa no configurada: {exc}")
        return
    if not DRONEKIT_DISPONIBLE:
        print("[ERROR CRÍTICO] DroneKit / pymavlink no están instaladas en el entorno. Imposible conectar con Pixhawk.")
        sys.exit(1)

    print("Iniciando AUD-05 v5.22 (candidata de integración de visión externa; no certificada para vuelo)...")
    
    vehiculo = None
    cap = None
    archivo_log = None
    fsm = None
    ordenes_enviadas_en_sesion = False
    publicador_vision = None

    try:
        # Por defecto, el enlace del dron (ESP8266). AUD05_CONEXION permite el SITL de
        # Mission Planner (p. ej. tcp:127.0.0.1:5762) sin editar el código.
        cadena_conexion = os.environ.get("AUD05_CONEXION", "udpin:0.0.0.0:14550")
        print(f"[CONEXIÓN] {cadena_conexion}")
        vehiculo = connect(cadena_conexion, wait_ready=True)

        calibracion, motivo_cal = cargar_calibracion_optica()
        cal_matriz_ok = calibracion is not None
        print(f"[CALIBRACIÓN] Estado: {motivo_cal} | Autorizada para GUIDED: {cal_matriz_ok}")
        if not cal_matriz_ok:
            raise RuntimeError("calibracion_runcam.npz ausente o inválido; se aborta (no hay calibración de respaldo).")

        # D-4: detección, validación y filtrado de percepcion.py (los de la Fase 2).
        # Fase 4 (SITL, vuelo C): 5 fotogramas idénticos seguidos = imagen congelada = PERDIDA_VIDEO.
        procesador = pc.ProcesadorVision(calibracion, LADO_REAL_CM, ID_ARUCO_OBJETIVO, iguales_max=3)

        cap = cv2.VideoCapture(0)
        if not cap.isOpened():
            raise RuntimeError("No se pudo abrir el dispositivo de captura de video (cámara USB).")
            
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, RESOLUCION_CALIBRADA[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, RESOLUCION_CALIBRADA[1])
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        fsm = FSM_Seguridad()
        publicador_vision = PublicadorVisionMavlink()

        distancia_filtrada = None
        velocidad_segura = 0.0
        # Reloj del bucle: perf_counter es monótono y de alta resolución. time.monotonic() en
        # Windows avanza a saltos de 15,6 ms y repetía la marca de tiempo de fotogramas
        # consecutivos (C3: 6 de 5038), que percepcion rechaza por no creciente.
        t_inicio_mono = time.perf_counter()
        t_ultimo_ciclo = None  # El primer ciclo no mide pausa de bucle (arranque de cámara)
        t_ultima_medida_valida = None
        modo_anterior = vehiculo.mode.name if vehiculo.mode is not None else "DESCONOCIDO"
        # Intención del piloto: selección de GUIDED observada en esta sesión. Un GUIDED
        # ya activo al arrancar o tras un modo desconocido no cuenta como selección.
        seleccion_guided_observada = False
        ordenes_enviadas_en_sesion = False

        ruta_log = os.path.join(
            os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else ".",
            "registro_failsafe_dryrun.txt"
        )
        archivo_log = open(ruta_log, "a", buffering=1, encoding="utf-8")
        archivo_log.write(
            f"\n--- INICIO SESIÓN {time.strftime('%Y-%m-%d %H:%M:%S')} | "
            f"Cal_Autorizada={cal_matriz_ok} ({motivo_cal}) ---\n"
        )

        while True:
            ret, frame = cap.read()
            t_actual = time.perf_counter()
            t_rel = t_actual - t_inicio_mono
            dt_ciclo = (1.0 / FRECUENCIA_VISION_OBJETIVO_HZ if t_ultimo_ciclo is None
                        else max(0.001, t_actual - t_ultimo_ciclo))
            t_ultimo_ciclo = t_actual
            
            modo_pixhawk = vehiculo.mode.name if vehiculo.mode is not None else "DESCONOCIDO"
            seleccion_guided_observada = actualizar_seleccion_guided(
                seleccion_guided_observada, modo_anterior, modo_pixhawk, getattr(vehiculo, "armed", None)
            )

            if hay_transicion_guided(modo_anterior, modo_pixhawk):
                t_ultima_medida_valida = None

            if not ret or frame is None:
                estado_previo = fsm.estado
                estado_actual = fsm.forzar_emergencia(transporte_roto=False, causa="FALLO_CAMARA (cap.read False)")
                velocidad_segura = 0.0
                vel_env_str = "NO_ENV"
                estado_env = "NO_GUIDED"
                if modo_pixhawk == "GUIDED" and ordenes_enviadas_en_sesion:
                    ok_env, estado_env = despachar_orden_mavlink(enviar_velocidad_mavlink, vehiculo, 0.0, fsm=fsm)
                    if not ok_env:
                        fsm.forzar_emergencia(transporte_roto=True, causa=f"FALLO_ENVIO_CERO ({estado_env})")
                        ok_comp, estado_comp = despachar_orden_mavlink(
                            enviar_velocidad_mavlink, vehiculo, 0.0, fsm=fsm
                        )
                        estado_env = f"{estado_env}; COMPENSACION={estado_comp}"
                        vel_env_str = "ERR_ENV"
                    else:
                        vel_env_str = "+0.00m/s (ORDEN ENVIADA)"
                texto_err = (
                    f"T: {t_rel:7.3f}s | FSM: {estado_actual.name:18s} | "
                    f"Trans: {estado_previo.name}->{estado_actual.name} | Modo: {modo_pixhawk:10s} | "
                    f"Z_Cand:   None | Z_Est: {formatear_cm(estimacion_actual(procesador)[0])} | VelZ: +0.00 m/s | "
                    f"Env: {vel_env_str:8s} | ResultadoTx: FALLO_CAPTURA_CAMARA | Filtro: FALLO_CAMARA_CRITICO (cap.read False)\n"
                )
                print(texto_err.strip())
                if archivo_log:
                    archivo_log.write(texto_err)
                break

            disponible, motivo_disponibilidad = evaluar_disponibilidad_control(
                vehiculo, modo_pixhawk, seleccion_guided_observada,
                publicador_vision.poses_publicadas, exigir_confirmacion=True
            )

            # Invocación centralizada del ciclo de control integrado unificado
            res_ciclo = ejecutar_ciclo_control_integrado(
                fsm=fsm, procesador=procesador, frame=frame, modo_pixhawk=modo_pixhawk,
                modo_anterior=modo_anterior, t_actual=t_actual, calibracion_autorizada_ok=cal_matriz_ok,
                dt_medidas_in=dt_ciclo,
                transmisor_mavlink=enviar_velocidad_mavlink, vehiculo_ref=vehiculo,
                rumbo_normal_pared_deg=rumbo_normal_pared_deg,
                offset_camara_cuerpo_m=offset_camara_cuerpo_m,
                origen_ekf_en_pared_m=origen_ekf_en_pared_m,
                publicador_vision=publicador_vision,
                navegacion_ekf_valida=disponible
            )

            estado_actual = res_ciclo["estado_final"]
            distancia_filtrada = res_ciclo["distancia_filtrada"]
            velocidad_segura = res_ciclo["velocidad_segura"]
            orden_mavlink = res_ciclo["orden_mavlink"]
            ok_envio = res_ciclo["ok_envio"]
            estado_transporte = res_ciclo["estado_transporte"]
            resultado_transporte = res_ciclo["resultado_transporte"]
            z_candidata = res_ciclo["z_candidata"]
            motivo_rechazo = res_ciclo["motivo_rechazo"]
            if ok_envio and orden_mavlink is not None:
                ordenes_enviadas_en_sesion = True
            if z_candidata is not None:
                t_ultima_medida_valida = t_actual
            # El historial de poses lo gestiona solo ejecutar_ciclo_control_integrado (D-1).

            modo_anterior = modo_pixhawk

            # Construcción de la interfaz y traza con estado sincronizado
            if orden_mavlink is None:
                estado_modo = (
                    f"{modo_pixhawk} (Piloto Manual)" if modo_pixhawk in MODOS_PILOTO
                    else f"{modo_pixhawk} (sin consigna externa)"
                )
                vel_env_str = "NO_ENV"
            elif resultado_transporte == "ERROR_TRANSPORTE_ACTUAL":
                estado_modo = f"ERROR_ENVIO ({estado_transporte})"
                vel_env_str = "ERR_ENV"
            elif resultado_transporte == "BLOQUEADO_POR_FALLO_PREVIO" or fsm.en_fallo_transporte_latched:
                estado_modo = "GUIDED (ENCLAVAMIENTO DE TRANSPORTE)"
                vel_env_str = "+0.00m/s" if ok_envio else "BLOQUEADO"
            else:
                estado_modo = (
                    "GUIDED (Control Autónomo)"
                    if (
                        fsm.referencia_visual_validada
                        and cal_matriz_ok
                        and estado_actual == EstadoVuelo.CONTROL_ACTIVO
                    )
                    else "GUIDED (orden cero enviada; parada no confirmada)"
                )
                vel_env_str = (
                    f"{orden_mavlink:+.2f}m/s"
                    if ok_envio
                    else "ERR_ENV"
                )

            color_estado = (
                (0, 255, 0)
                if (
                    estado_actual == EstadoVuelo.CONTROL_ACTIVO
                    and cal_matriz_ok
                    and not fsm.en_fallo_transporte_latched
                    and not fsm.en_emergencia_latched
                )
                else (0, 0, 255)
            )
            nombre_estado_str = (
                f"VALIDANDO ({fsm.frames_consecutivos}/{FRAMES_VALIDACION_REQ})"
                if estado_actual == EstadoVuelo.VALIDACION
                else f"CONTROL_ACTIVO (HUECO {fsm.tiempo_ciego:.2f}s)" if fsm.en_hueco_vision
                else estado_actual.name
            )
            z_cand_str = (
                f"{z_candidata:6.1f}cm"
                if z_candidata is not None
                else "  None  "
            )

            cv2.putText(frame, f"FSM: {nombre_estado_str}", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color_estado, 2)
            cv2.putText(frame, f"Modo: {estado_modo}", (20, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 100, 100), 2)
            cv2.putText(frame, f"VelZ Calc: {velocidad_segura:+.2f} m/s | Env: {vel_env_str}", (20, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)
            cv2.putText(frame, f"Filtro: {motivo_rechazo}", (20, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            texto_causa = (f"Causa: {fsm.causa_emergencia}" if fsm.en_emergencia_latched
                           else f"Disp: {motivo_disponibilidad}")
            cv2.putText(frame, texto_causa, (20, 215), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)
            cv2.putText(frame, f"Z Cand: {z_cand_str.strip()} | Z Est: {formatear_cm(distancia_filtrada).strip()}", (20, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)

            edad_medida_s = (
                max(0.0, t_actual - t_ultima_medida_valida)
                if t_ultima_medida_valida is not None else float("inf")
            )
            edad_medida_str = f"{edad_medida_s:.3f}s" if np.isfinite(edad_medida_s) else "N/D"
            texto_log = (
                f"T: {t_rel:7.3f}s | EdadMedida: {edad_medida_str:>7s} | FSM: {nombre_estado_str:18s} | Trans: {res_ciclo['transicion']:25s} | "
                f"Modo: {modo_pixhawk:10s} | Z_Cand: {z_cand_str} | "
                f"Z_Est: {formatear_cm(distancia_filtrada)} | Vz_K: {formatear_cm(res_ciclo['v_estimada'], 'cm/s')} | "
                f"Edad: {fsm.tiempo_ciego*1000.0:4.0f}ms | VelZ: {velocidad_segura:+.2f} m/s | "
                f"Env: {vel_env_str:8s} | ResultadoTx: {resultado_transporte:34s} | Filtro: {motivo_rechazo} | "
                f"Disp: {motivo_disponibilidad} | Causa: {fsm.causa_emergencia or '-'} | "
                f"VisTx: {res_ciclo['estado_vision_tx']} | Evento: {res_ciclo['evento_modo'] or '-'}\n"
            )
            print(texto_log.strip())
            if archivo_log:
                archivo_log.write(texto_log)

            cv2.imshow('AUD-05 v5.22 - Visión externa (candidata de banco)', frame)
            tecla = cv2.waitKey(1) & 0xFF
            if tecla == ord('q'):
                break
            elif tecla == ord('r'):
                # Rearme deliberado solo tras comprobaciones en vivo y vehículo desarmado.
                condiciones = verificar_condiciones_rearme(
                    vehiculo, cal_matriz_ok, modo_simulacion=False
                )
                condiciones["calibracion_autorizada"] = bool(
                    cal_matriz_ok and verificar_integridad_calibracion(calibracion.mtx, calibracion.dist)
                )
                condiciones["transporte_verificado"] = bool(
                    condiciones["enlace_verificado"] and
                    vehiculo is not None and
                    not fsm.en_fallo_transporte_latched
                )
                rearme_ok = fsm.rearmar_sistema_supervisado(
                    autorizacion_operador=True,  # La tecla 'r' es la acción explícita del operador.
                    enlace_verificado=condiciones["enlace_verificado"],
                    vehiculo_desarmado=condiciones["vehiculo_desarmado"],
                    modo_verificado=condiciones["modo_verificado"],
                    calibracion_autorizada=condiciones["calibracion_autorizada"],
                    transporte_verificado=condiciones["transporte_verificado"]
                )
                if rearme_ok:
                    # Tras desenclavar se parte de cero: sin poses antiguas. La percepción
                    # caduca sola su referencia a los 0,5 s sin observaciones.
                    publicador_vision.invalidar_historial()
                estado_rearme = "ACEPTADO" if rearme_ok else "RECHAZADO"
                print(
                    f"[REARME SUPERVISADO] {estado_rearme} | "
                    f"Condiciones: {condiciones}"
                )
                if archivo_log:
                    archivo_log.write(
                        f"[REARME SUPERVISADO] {estado_rearme} | {condiciones}\n"
                    )

    
    except Exception as e:
        # Una excepción inesperada debe activar el enclavamiento
        # de emergencia antes de iniciar la secuencia de cierre.
        if fsm is not None:
            try:
                fsm.forzar_emergencia(transporte_roto=False, causa=f"EXCEPCION_BUCLE ({type(e).__name__})")
            except Exception as exc_fsm:
                print(
                    "[ERROR CRÍTICO] No se pudo activar la emergencia: "
                    f"{type(exc_fsm).__name__}: {exc_fsm}"
                )

        mensaje_error = (
            f"[EXCEPCIÓN CRÍTICA EN BUCLE PRINCIPAL] "
            f"{type(e).__name__}: {e}"
        )
        print(mensaje_error)

        if archivo_log is not None:
            try:
                archivo_log.write(mensaje_error + "\n")
                archivo_log.flush()
            except Exception as exc_log:
                print(
                    "[ERROR] No se pudo registrar la excepción: "
                    f"{type(exc_log).__name__}: {exc_log}"
                )

    finally:

        try:
            if (DRONEKIT_DISPONIBLE and vehiculo is not None and vehiculo.mode is not None
                    and vehiculo.mode.name == "GUIDED" and ordenes_enviadas_en_sesion):
                ok_parada, estado_parada = despachar_orden_mavlink(
                    enviar_velocidad_mavlink, vehiculo, 0.0, fsm=fsm
                )
                if not ok_parada:
                    if fsm is not None:
                        fsm.forzar_emergencia(transporte_roto=True)
                    print(f"[FALLO CRÍTICO] No se confirmó el envío de orden cero al cerrar: {estado_parada}")
                    if archivo_log is not None:
                        archivo_log.write(
                            f"[CIERRE] FALLO_ENVIO_ORDEN_CERO | {estado_parada} | "
                            f"Parada física NO confirmada\n"
                        )
                else:
                    print("[CIERRE] Orden cero enviada; esto no confirma por sí solo la parada física.")
                    if archivo_log is not None:
                        archivo_log.write("[CIERRE] ORDEN_CERO_ENVIADA; parada física no confirmada\n")
            else:
                print("[CIERRE] No se envió orden cero: vehículo no disponible, modo distinto de GUIDED "
                      "o el programa no envió ninguna orden en esta sesión.")
        except Exception as exc:
            if fsm is not None:
                fsm.forzar_emergencia(transporte_roto=True)
            print(f"[FALLO CRÍTICO] Excepción al intentar orden cero de cierre: {exc}")
            if archivo_log is not None:
                archivo_log.write(f"[CIERRE] EXCEPCION_ORDEN_CERO: {type(exc).__name__}: {exc}\n")
        if archivo_log is not None:
            ejecutar_cierre_seguro("REGISTRO_CLOSE", archivo_log.close)

        if cap is not None:
            ejecutar_cierre_seguro("CAMARA_RELEASE", cap.release)

        ejecutar_cierre_seguro("VENTANAS_DESTROY", cv2.destroyAllWindows)

        if DRONEKIT_DISPONIBLE and vehiculo is not None:
            ejecutar_cierre_seguro("VEHICULO_CLOSE", vehiculo.close)
        print("[CIERRE DEL SISTEMA] Secuencia de cierre finalizada; la liberación individual y la parada física no implican confirmación del estado físico del vehículo.")


if __name__ == "__main__":
    if "--test" in sys.argv:
        sys.exit(1 if ejecutar_pruebas_unitarias() else 0)
    else:
        main()