# -*- coding: utf-8 -*-
"""Pruebas automatizadas de AUD-05 v5.22 [SINT].

Separadas de AUD-05_v5.22_vision_externa_candidata.py el 09/12/2026 (Fase 5) sin
cambiar su contenido. Se ejecutan igual que antes:
    python AUD-05_v5.22_vision_externa_candidata.py --test
o directamente con «python test_aud05.py», o con pytest (test_bateria_aud05).

La batería se ejecuta en el espacio de nombres del propio AUD-05, como cuando estaba
dentro del archivo: usa sus funciones y clases sin prefijo y sustituye temporalmente
sus variables globales (mavutil, DRONEKIT_DISPONIBLE) para simular MAVLink.
"""
import importlib.util
import os
import sys
import tempfile
import types

RUTA_AUD05 = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "AUD-05_v5.22_vision_externa_candidata.py")


def cargar_aud05():
    spec = importlib.util.spec_from_file_location("aud05", RUTA_AUD05)
    modulo = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(modulo)
    return modulo


def _bateria():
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


def ejecutar_pruebas_unitarias(modulo_aud05=None):
    """Ejecuta la batería en el espacio de nombres de AUD-05. Devuelve el número de fallos."""
    if modulo_aud05 is None:
        modulo_aud05 = cargar_aud05()
    espacio = vars(modulo_aud05)
    espacio.setdefault("tempfile", tempfile)  # solo lo usan las pruebas
    bateria = types.FunctionType(_bateria.__code__, espacio, "ejecutar_pruebas_unitarias")
    return bateria()


def test_bateria_aud05():
    assert ejecutar_pruebas_unitarias() == 0


if __name__ == "__main__":
    sys.exit(1 if ejecutar_pruebas_unitarias() else 0)
