# -*- coding: utf-8 -*-
"""Pruebas offline con imágenes sintéticas renderizadas con la calibración real."""
import csv
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

import percepcion as pc
import procesar_offline as po
from percepcion import EstadoPercepcion as E

RAIZ = Path(__file__).resolve().parent
CAL = pc.cargar_calibracion(RAIZ / "calibracion_runcam.npz")
DT = 1 / 30


def _rayos():
    """Rayo de cada píxel, invirtiendo la distorsión por punto fijo."""
    u, v = np.meshgrid(np.arange(640.0), np.arange(480.0))
    k1, k2, p1, p2, k3 = CAL.dist.ravel()
    xd = (u - CAL.mtx[0, 2]) / CAL.mtx[0, 0]
    yd = (v - CAL.mtx[1, 2]) / CAL.mtx[1, 1]
    x, y = xd, yd
    for _ in range(100):
        r2 = x * x + y * y
        rad = 1 + k1 * r2 + k2 * r2**2 + k3 * r2**3
        x, y = ((xd - 2 * p1 * x * y - p2 * (r2 + 2 * x * x)) / rad,
                (yd - p1 * (r2 + 2 * y * y) - 2 * p2 * x * y) / rad)
    return np.dstack([x, y, np.ones_like(x)])


RAYOS = _rayos()


def render(z=100.0, x=0.0, y=0.0, guinada=0.0, id_=0):
    """Trazado de rayos: pose conocida e independiente de solvePnP/projectPoints."""
    n, borde = 400, 80
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    tex = np.full((n + 2 * borde,) * 2, 255, np.uint8)
    tex[borde:-borde, borde:-borde] = cv2.aruco.generateImageMarker(dic, id_, n)
    a = np.radians(guinada)
    ry = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
    R = ry @ np.diag([1.0, -1.0, -1.0])
    T = np.array([x, y, z])
    s = (R[:, 2] @ T) / (RAYOS @ R[:, 2])
    obj = (RAYOS * s[..., None] - T) @ R
    esc = n / pc.LADO_REAL_CM
    u = (obj[..., 0] + pc.LADO_REAL_CM / 2) * esc + borde - 0.5
    v = (pc.LADO_REAL_CM / 2 - obj[..., 1]) * esc + borde - 0.5
    gris = cv2.remap(tex, u.astype(np.float32), v.astype(np.float32),
                     cv2.INTER_LINEAR, borderValue=128)
    return cv2.cvtColor(gris, cv2.COLOR_GRAY2BGR)


VACIO = np.full((480, 640, 3), 128, np.uint8)
MARCADOR = render()


def correr(p, frames):
    return [p.procesar(f, i * DT) for i, f in enumerate(frames)]


# --- Calibración y frames
def test_calibracion_real_y_fallo_sin_respaldo(tmp_path):
    # Calibración oficial D-0 (sesión calib_20261202_165822); la antigua es 929a1803…
    assert CAL.sha256.startswith("fa1d5267")
    malo = tmp_path / "malo.npz"
    np.savez(malo, mtx=np.full((3, 3), np.nan), dist=np.zeros(5))
    for ruta in (malo, tmp_path / "ausente.npz"):
        with pytest.raises(ValueError):
            pc.cargar_calibracion(ruta)


@pytest.mark.parametrize("frame", [
    None, np.zeros((480, 640), np.uint8), np.zeros((480, 640, 3), np.float32),
    np.zeros((576, 720, 3), np.uint8)])
def test_frame_invalido_rechazado(frame):
    r = pc.ProcesadorVision(CAL).procesar(frame, 0.0)
    assert not r.valida and r.motivo != "OK" and r.z_est is None


# --- Detección y pose
@pytest.mark.parametrize("z,x,y,g", [
    (60, 0, 0, 0), (100, 0, 0, 0), (100, 25, -15, 20), (180, -40, 10, -30), (240, 0, 0, 15)])
def test_pose_con_verdad_conocida(z, x, y, g):
    r = pc.ProcesadorVision(CAL).procesar(render(z, x, y, g), 0.0)
    assert r.valida, r.motivo
    assert (r.x, r.y, r.z) == pytest.approx((x, y, z), abs=0.015 * z)


def test_solo_acepta_el_id_objetivo():
    r = pc.ProcesadorVision(CAL).procesar(render(id_=3), 0.0)
    assert not r.valida and r.ids == [3] and "ID_OBJETIVO_NO_DETECTADO" in r.motivo


# --- Validación
@pytest.mark.parametrize("z,mre,z0,dt,ok", [
    (100, 8.0, None, None, True), (100, 8.1, None, None, False),
    (19.9, 1, None, None, False), (250.1, 1, None, None, False),
    (139, 1, 100, DT, True), (141, 1, 100, DT, False),
    (141, 1, 100, 2 * DT, True), (125, 1, 100, 1 / 60, False),
    (float("nan"), 1, None, None, False), (100, float("nan"), None, None, False),
    (None, 1, None, None, False), ("100", 1, None, None, False),
    (True, 1, None, None, False), (10**400, 1, None, None, False),
    (100, -1, None, None, False), (100, 1, float("nan"), DT, False),
    (100, 1, 100, None, False), (100, 1, 100, 0, False), (100, 1, 100, float("inf"), False)])
def test_validador_tres_capas(z, mre, z0, dt, ok):
    assert pc.ValidadorVisual().auditar(z, mre, z0, dt)[0] is ok


def test_rango_se_rechaza_en_la_cadena_y_conserva_la_medida():
    r = pc.ProcesadorVision(CAL).procesar(render(300), 0.0)
    assert not r.valida and "RANGO" in r.motivo and r.z > 250


def test_mre_se_rechaza_en_la_cadena():
    class Deformado:
        def detectMarkers(self, _):
            q = np.array([[[200, 100], [400, 180], [330, 300], [210, 400]]], np.float32)
            return [q], np.array([[0]]), []
    r = pc.ProcesadorVision(CAL, detector=Deformado()).procesar(VACIO, 0.0)
    assert not r.valida and "MRE" in r.motivo


def test_mre_bajo_no_garantiza_distancia_correcta():
    r = pc.ProcesadorVision(CAL, lado_cm=2 * pc.LADO_REAL_CM).procesar(MARCADOR, 0.0)
    assert r.valida and r.mre < 1 and r.z == pytest.approx(200, rel=0.02)


@pytest.mark.parametrize("esquinas", [
    [], [None], [np.zeros((3, 2))], [np.full((4, 2), np.nan)], [np.zeros((4, 2))]])
def test_esquinas_invalidas_se_rechazan(esquinas):
    class Falso:
        def detectMarkers(self, _):
            return esquinas, np.array([[0]]), []
    r = pc.ProcesadorVision(CAL, detector=Falso()).procesar(VACIO, 0.0)
    assert not r.valida and r.motivo != "OK" and r.z_est is None


def test_configuracion_invalida():
    for f in (lambda: pc.ProcesadorVision(CAL, lado_cm=float("nan")),
              lambda: pc.ProcesadorVision(CAL, id_objetivo=1.5),
              lambda: pc.ProcesadorVision(CAL, id_objetivo=50),
              lambda: pc.ValidadorVisual(limite_mre="8"),
              lambda: pc.GestorPercepcion(frames_req=1),
              lambda: pc.FiltroKalmanCinematico(var_medida=0),
              lambda: po.abrir_fuente(RAIZ, fps=float("inf"))):
        with pytest.raises(ValueError):
            f()


# --- Estimación
def test_kalman_reduce_ruido_y_covarianza_valida():
    rng, k, est = np.random.default_rng(1), pc.FiltroKalmanCinematico(), []
    med = 100 + rng.normal(0, np.sqrt(8), 400)
    k.reiniciar(med[0])
    for m in med[1:]:
        k.predecir(DT)
        k.corregir(m)
        est.append(k.X[0, 0])
        assert np.array_equal(k.P, k.P.T) and np.linalg.eigvalsh(k.P).min() > 0
    assert np.std(est[100:]) < 0.5 * np.std(med[100:])


def test_kalman_converge_a_velocidad_constante():
    k = pc.FiltroKalmanCinematico()
    k.reiniciar(50)
    for i in range(1, 301):
        k.predecir(DT)
        k.corregir(50 + 15 * i * DT)
    assert k.X[:, 0] == pytest.approx([200, 15], abs=1.0)


def test_kalman_prediccion_independiente_del_troceado():
    a, b = pc.FiltroKalmanCinematico(), pc.FiltroKalmanCinematico()
    for k, n in ((a, 1), (b, 8)):
        k.reiniciar(100)
        k.corregir(101)
        for _ in range(n):
            k.predecir(0.4 / n)
    assert np.allclose(a.X, b.X) and np.allclose(a.P, b.P)


def test_kalman_operacion_invalida_no_modifica_el_estado():
    k = pc.FiltroKalmanCinematico()
    with pytest.raises(ValueError):
        k.predecir(DT)
    k.reiniciar(100)
    X, P = k.X.copy(), k.P.copy()
    for f, v in [(k.predecir, x) for x in (0, -1, None, float("nan"), 0.5)] + [
            (k.corregir, x) for x in (0, None, float("inf"), True)]:
        with pytest.raises(ValueError):
            f(v)
    assert np.array_equal(k.X, X) and np.array_equal(k.P, P)


def test_prediccion_no_fisica_descarta_la_referencia():
    p = pc.ProcesadorVision(CAL)
    r = correr(p, [MARCADOR] * 10)
    p.kalman.X = np.array([[1.0], [-100.0]])
    q = p.procesar(VACIO, r[-1].t + DT)
    assert q.estado == E.BUSQUEDA and q.z_est is None and not p.kalman.activo


# --- Estados y secuencias
def test_validacion_requiere_diez_consecutivos():
    r = correr(pc.ProcesadorVision(CAL), [MARCADOR] * 9 + [VACIO] + [MARCADOR] * 10)
    assert [x.estado for x in r[:9]] == [E.VALIDACION] * 9
    assert r[9].estado == E.BUSQUEDA and r[9].z_est is None
    assert r[18].estado == E.VALIDACION and r[19].estado == E.ESTABLE


def test_perdida_por_watchdog():
    r = correr(pc.ProcesadorVision(CAL), [MARCADOR] * 10 + [VACIO] * 15)
    assert {x.estado for x in r[10:24]} == {E.DEGRADADA}
    assert {x.origen_est for x in r[10:24]} == {"PREDICHA"}
    assert not any(x.referencia_valida for x in r[10:])
    assert r[23].var_z > r[10].var_z > r[9].var_z
    assert r[24].estado == E.BUSQUEDA and r[24].z_est is None


def test_recuperacion_exige_nueva_validacion_completa():
    r = correr(pc.ProcesadorVision(CAL), [MARCADOR] * 10 + [VACIO] * 3 + [MARCADOR] * 10)
    assert r[9].referencia_valida
    assert r[13].transicion == "DEGRADADA->VALIDACION" and r[13].origen_est == "MEDIDA"
    assert {x.estado for x in r[13:22]} == {E.VALIDACION}
    assert not any(x.referencia_valida for x in r[10:22])
    assert r[22].estado == E.ESTABLE and r[22].referencia_valida


def test_recuperacion_interrumpida_y_deteccion_aislada_vuelven_a_busqueda():
    for n in (1, 9):
        r = correr(pc.ProcesadorVision(CAL),
                   [MARCADOR] * 10 + [VACIO] * 2 + [MARCADOR] * n + [VACIO])
        assert r[-1].estado == E.BUSQUEDA and r[-1].z_est is None
        assert not any(x.referencia_valida for x in r[10:])


def test_pausa_larga_caduca_aunque_llegue_un_frame_valido():
    p = pc.ProcesadorVision(CAL)
    r = correr(p, [MARCADOR] * 10)
    nuevo = p.procesar(render(200), r[-1].t + 0.5)
    assert nuevo.valida and nuevo.estado == E.VALIDACION and nuevo.consecutivos == 1
    assert nuevo.z_est == pytest.approx(nuevo.z)
    assert nuevo.transicion == "ESTABLE->BUSQUEDA->VALIDACION"


def test_salto_no_contamina_el_filtro():
    r = correr(pc.ProcesadorVision(CAL), [MARCADOR] * 12 + [render(200)] + [MARCADOR])
    assert not r[12].valida and "CINEMATICO" in r[12].motivo
    assert r[12].z_est == pytest.approx(r[11].z_est, abs=1)
    assert r[12].estado == E.DEGRADADA and r[13].estado == E.VALIDACION


@pytest.mark.parametrize("t", [
    None, "1", True, float("nan"), float("inf"), 10**400, 9 * DT, 0.0, -1.0])
def test_timestamp_invalido_rechazado_sin_alterar_el_reloj(t):
    p = pc.ProcesadorVision(CAL)
    correr(p, [MARCADOR] * 10)
    r = p.procesar(MARCADOR, t)
    assert "TIMESTAMP" in r.motivo and not r.valida and r.z_est is None
    assert r.estado == E.DEGRADADA and not r.referencia_valida
    s = p.procesar(MARCADOR, 10 * DT)
    assert s.valida and s.dt == pytest.approx(DT) and s.estado == E.VALIDACION


class DetectorQueFalla:
    """Detector real que lanza una excepción no prevista ante VACIO."""
    def __init__(self):
        self.real = pc.crear_detector_aruco()

    def detectMarkers(self, gris):
        if not np.ptp(gris):
            raise RuntimeError("fallo del detector")
        return self.real.detectMarkers(gris)


INTERRUPCIONES = {  # nombre: (frame, desfase de t respecto al frame anterior)
    "sin_marcador": (VACIO, DT), "frame_nulo": (None, DT), "otro_id": (render(id_=3), DT),
    "salto": (render(200), DT), "fuera_de_rango": (render(300), DT),
    "t_repetido": (MARCADOR, 0.0), "t_nan": (MARCADOR, float("nan")),
}


@pytest.mark.parametrize("nombre", INTERRUPCIONES)
@pytest.mark.parametrize("previos", [0, 1, 9])
def test_interrupcion_exige_otros_diez_y_no_contamina(nombre, previos):
    """Tras ESTABLE y una pérdida, interrumpe la recuperación tras `previos` válidas."""
    frame, paso = INTERRUPCIONES[nombre]
    p = pc.ProcesadorVision(CAL)
    inicio = [MARCADOR] * 10 + ([VACIO] + [MARCADOR] * previos if previos else [])
    r = correr(p, inicio)
    t, X = r[-1].t, p.kalman.X.copy()
    q = p.procesar(frame, t + paso)
    assert not q.valida and not q.referencia_valida
    assert q.estado == (E.BUSQUEDA if previos else E.DEGRADADA)
    if previos:
        assert not p.kalman.activo and p.z_anterior is None
    else:  # solo predicción pura o estado intacto
        dt = paso if paso == DT else 0.0
        assert np.allclose(p.kalman.X, [X[0] + dt * X[1], X[1]])
        assert p.z_anterior == r[-1].z
    fin = [p.procesar(MARCADOR, t + (i + 2) * DT) for i in range(10)]
    assert [x.estado for x in fin] == [E.VALIDACION] * 9 + [E.ESTABLE]
    assert fin[0].z_est == pytest.approx(fin[0].z)


def test_excepcion_imprevista_cuenta_como_perdida():
    r = correr(pc.ProcesadorVision(CAL, detector=DetectorQueFalla()),
               [MARCADOR] * 10 + [VACIO, MARCADOR])
    assert "EXCEPCION_VISION" in r[10].motivo
    assert r[10].estado == E.DEGRADADA and r[10].origen_est == "PREDICHA"
    assert r[11].estado == E.VALIDACION and not r[11].referencia_valida


def test_invariantes_en_secuencia_aleatoria():
    """Compara con un contador independiente: ESTABLE si y solo si hay racha >= 10."""
    rng, p = np.random.default_rng(7), pc.ProcesadorVision(CAL)
    t, racha, estables, perdidas = 0.0, 0, 0, 0
    for _ in range(600):
        evento = rng.choice(["ok", "vacio", "nulo", "rango", "t", "p03", "p05"],
                            p=[.92, .02, .01, .01, .02, .01, .01])
        pausa = {"p03": 0.3, "p05": 0.5}.get(evento, DT)
        if evento == "t":
            r, valida = p.procesar(MARCADOR, t), False
        else:
            t += pausa
            if pausa >= 0.5 or (pausa > 0.25 and 0 < racha < 10):
                racha = 0
            frame = {"vacio": VACIO, "nulo": None,
                     "rango": INTERRUPCIONES["fuera_de_rango"][0]}.get(evento, MARCADOR)
            r, valida = p.procesar(frame, t), evento in ("ok", "p03", "p05")
        racha = racha + 1 if valida else 0
        assert r.valida is valida
        assert (r.estado == E.ESTABLE) is (racha >= 10) is r.referencia_valida
        if r.referencia_valida:
            estables += 1
            assert r.origen_est == "CORREGIDA" and r.edad == 0 and r.z is not None
        elif r.origen_est == "PREDICHA":
            perdidas += 1
            assert r.estado == E.DEGRADADA and not r.valida
    assert estables > 50 and perdidas > 5


def test_video_no_inventa_timestamps():
    class Captura:
        tiempos = iter([0.0, 40.0, 40.0, float("nan"), 160.0])

        def read(self):
            self.t = next(self.tiempos, None)
            return self.t is not None, MARCADOR

        def get(self, _):
            return self.t

    f = po.FuenteVideo.__new__(po.FuenteVideo)
    f.nombre, f.cap, f.forzado, f.fps, f.info = "v", Captura(), None, 25.0, {}
    p = pc.ProcesadorVision(CAL)
    r = [p.procesar(frame, t) for _, frame, t in f]
    assert [x.valida for x in r] == [True, True, False, False, True]
    assert all("TIMESTAMP" in x.motivo for x in r[2:4])
    assert r[4].consecutivos == 1


# --- Extremo a extremo
def leer(carpeta):
    with open(carpeta / "registro.csv", encoding="utf-8", newline="") as f:
        return (list(csv.DictReader(f)),
                json.loads((carpeta / "resumen.json").read_text(encoding="utf-8")))


def test_cli_video(tmp_path):
    ruta = tmp_path / "vídeo.avi"
    w = cv2.VideoWriter(str(ruta), cv2.VideoWriter_fourcc(*"MJPG"), 25, (640, 480))
    assert w.isOpened()
    for f in [MARCADOR] * 12 + [VACIO] * 3 + [MARCADOR] * 5:
        w.write(f)
    w.release()
    sal = tmp_path / "salida"
    assert po.main([str(ruta), "--salida", str(sal), "--anotado"]) == 0
    filas, res = leer(sal)
    assert len(filas) == 20 and res["validas"] == 17 and not res["lectura_incompleta"]
    assert all(float(f["dt_s"]) == pytest.approx(0.04, abs=1e-3) for f in filas[1:])
    assert filas[12]["estado"] == "DEGRADADA" and filas[-1]["estado"] == "VALIDACION"
    assert [f["referencia_valida"] for f in filas].count("1") == 3
    assert len(filas[0]) == len(po.COLUMNAS) and None not in filas[0]
    assert float(filas[-1]["z_est_cm"]) == pytest.approx(100, abs=3)
    cap = cv2.VideoCapture(str(sal / "anotado.avi"))
    assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) == 20
    cap.release()
    assert po.main([str(ruta), "--salida", str(sal)]) == 1  # no sobrescribe


def test_cli_imagenes_orden_natural_y_archivo_corrupto(tmp_path):
    d = tmp_path / "imágenes"
    d.mkdir()
    for nombre, f in (("f1.png", MARCADOR), ("f10.png", VACIO)):
        (d / nombre).write_bytes(cv2.imencode(".png", f)[1].tobytes())
    (d / "f2.png").write_bytes(b"corrupto")
    sal = tmp_path / "salida"
    assert po.main([str(d), "--salida", str(sal), "--fps", "10"]) == 0
    filas, _ = leer(sal)
    assert [f["fuente"] for f in filas] == ["f1.png", "f2.png", "f10.png"]
    assert [f["valida"] for f in filas] == ["1", "0", "0"]
    assert filas[1]["motivo"] == "FRAME_NO_DISPONIBLE" and float(filas[1]["t_s"]) == 0.1


def test_cli_sin_calibracion_no_genera_resultados(tmp_path):
    img, sal = tmp_path / "a.png", tmp_path / "salida"
    img.write_bytes(cv2.imencode(".png", MARCADOR)[1].tobytes())
    assert po.main([str(img), "--salida", str(sal),
                    "--calibracion", str(tmp_path / "no.npz")]) == 1
    assert not sal.exists()


def test_aislado_del_control_de_vuelo():
    codigo = ("import sys, procesar_offline; "
              "sys.exit(any(m.split('.')[0] in ('dronekit','pymavlink','serial') "
              "for m in sys.modules))")
    assert subprocess.run([sys.executable, "-c", codigo], cwd=RAIZ).returncode == 0


# --- Fase 3, P3: D-2 (pérdida de vídeo) y D-5 (ángulo respecto al eje óptico)
RUIDO = np.random.default_rng(0).integers(0, 256, (480, 640, 3), dtype=np.uint8)


class DetectorProhibido:
    def detectMarkers(self, _):
        raise AssertionError("D-2: no debe detectarse en un fotograma de pérdida de vídeo")


@pytest.mark.parametrize("gris", [0, 28, 59])
def test_d2_imagen_oscura_es_perdida_de_video(gris):
    p = pc.ProcesadorVision(CAL, detector=DetectorProhibido())
    r = p.procesar(np.full((480, 640, 3), gris, np.uint8), 0.0)
    assert not r.valida and r.motivo.startswith("PERDIDA_VIDEO") and r.ids == []


def test_d2_cambio_brusco_es_perdida_y_la_transicion_se_descarta():
    p = pc.ProcesadorVision(CAL)
    assert p.procesar(MARCADOR, 0.0).valida
    r = p.procesar(RUIDO, DT)                     # gris medio ~128, pero diferencia ~85
    assert not r.valida and r.motivo.startswith("PERDIDA_VIDEO") and r.ids == []
    r = p.procesar(MARCADOR, 2 * DT)              # transición ruido -> imagen: también se descarta
    assert not r.valida and r.motivo.startswith("PERDIDA_VIDEO")
    assert p.procesar(MARCADOR, 3 * DT).valida    # la imagen estable vuelve a ser válida


def test_d2_imagen_estable_con_movimiento_no_es_perdida():
    p = pc.ProcesadorVision(CAL)
    rs = correr(p, [render(100 - 0.5 * i, x=0.3 * i) for i in range(12)])
    assert all(r.valida for r in rs), [r.motivo for r in rs]


def test_d2_cuenta_como_perdida_y_degrada_la_referencia():
    p = pc.ProcesadorVision(CAL)
    correr(p, [MARCADOR] * 10)
    assert p.gestor.estado == E.ESTABLE
    r = p.procesar(np.zeros((480, 640, 3), np.uint8), 10 * DT)
    assert r.estado == E.DEGRADADA and r.origen_est == "PREDICHA"


# --- Fase 4, 4.2 (vuelo C en SITL): imagen congelada
def test_congelada_desactivada_por_defecto():
    p = pc.ProcesadorVision(CAL)
    assert all(r.valida for r in correr(p, [MARCADOR] * 12))


def test_congelada_tolera_cuatro_iguales_y_el_quinto_es_perdida():
    p = pc.ProcesadorVision(CAL, iguales_max=3)
    rs = correr(p, [MARCADOR] * 7)
    assert [r.valida for r in rs] == [True] * 4 + [False] * 3, [r.motivo for r in rs]
    assert rs[4].motivo == "PERDIDA_VIDEO (congelada, 5 fotogramas iguales)"
    assert rs[4].ids == []


def test_congelada_se_reinicia_con_un_fotograma_distinto():
    p = pc.ProcesadorVision(CAL, iguales_max=3)
    a, b = render(100.0), render(99.0)
    rs = correr(p, [a, a, a, b, b, b, a, a, a, a])   # rachas de 3 iguales: como en el vídeo real
    assert all(r.valida for r in rs), [r.motivo for r in rs]


def test_congelada_degrada_y_vuelve_al_cambiar_la_imagen():
    p = pc.ProcesadorVision(CAL, iguales_max=3)
    movimiento = [render(100.0 - 0.5 * i) for i in range(10)]
    rs = correr(p, movimiento + [movimiento[-1]] * 4 + [render(94.0)])
    assert rs[9].estado == E.ESTABLE and all(r.valida for r in rs[:13])
    assert rs[13].motivo.startswith("PERDIDA_VIDEO (congelada")
    assert rs[13].estado == E.DEGRADADA and rs[13].origen_est == "PREDICHA"
    assert rs[-1].valida


@pytest.mark.parametrize("iguales_max", [0, -1, 2.5, True])
def test_congelada_parametro_invalido(iguales_max):
    with pytest.raises(ValueError):
        pc.ProcesadorVision(CAL, iguales_max=iguales_max)


@pytest.mark.parametrize("gris_min,dif_max", [(0, 20), (60, 0), (-1, 20), (60, float("nan"))])
def test_d2_umbrales_invalidos(gris_min, dif_max):
    with pytest.raises(ValueError):
        pc.ProcesadorVision(CAL, gris_min=gris_min, dif_max=dif_max)


@pytest.mark.parametrize("x,ok", [
    (0.0, True), (46.6, True), (-46.6, True), (46.7, False), (-46.7, False), (100.0, False)])
def test_d5_validador_angulo_25_grados(x, ok):
    # tan(25°)·100 cm = 46,63 cm
    v, motivo = pc.ValidadorVisual().auditar(100.0, 1.0, x=x)
    assert v is ok and (ok or motivo.startswith("RECHAZO_ANGULO")), motivo


@pytest.mark.parametrize("grados,ok", [(0, True), (15, True), (22, True), (30, False), (35, False)])
def test_d5_en_la_cadena_con_verdad_conocida(grados, ok):
    x = 100.0 * np.tan(np.radians(grados))
    r = pc.ProcesadorVision(CAL).procesar(render(100.0, x=x), 0.0)
    assert r.valida is ok and r.z is not None, r.motivo
    if not ok:
        assert r.motivo.startswith("RECHAZO_ANGULO")


def test_d5_angulo_invalido():
    for valor in (0, 90, -5, float("nan")):
        with pytest.raises(ValueError):
            pc.ValidadorVisual(angulo_max_deg=valor)
    assert pc.ValidadorVisual().auditar(100.0, 1.0, x=float("nan"))[0] is False
