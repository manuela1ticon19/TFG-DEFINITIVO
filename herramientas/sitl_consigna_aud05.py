# -*- coding: utf-8 -*-
"""
Prueba B de R-01 en Mission Planner SITL: respuesta del autopiloto a consignas de velocidad 3527 / 3559.

SOLO SITL (localhost 5762/5763, SIM_SPEEDUP presente, firmware estable admitido). La herramienta NUNCA arma,
cambia de modo, despega ni aterriza: eso lo hace el operador en Mission Planner.

    python herramientas/sitl_consigna_aud05.py --ensayo tcp:127.0.0.1:5762
        Espera (hasta ESPERA_MAX_S) a que el operador deje el vehículo en GUIDED, armado y a >= ALTURA_MIN_M
        durante 3 s; entonces envía PLAN_B a 4 Hz y registra telemetría y cada consigna enviada en el mismo
        archivo y con el mismo reloj. Antes de cada envío vuelve a comprobar GUIDED, armado, altura y
        HEARTBEAT del autopiloto (<= HB_MAX_S); si algo falla, o con Ctrl+C, se detiene y envía consigna nula.
        Al terminar, el vehículo queda en GUIDED: el operador aterriza. Salida: resultados/captura_b_<fecha>.csv
    python herramientas/sitl_consigna_aud05.py --capturar tcp:127.0.0.1:5762 [segundos]
        Solo registra (no envía nada). Sirve para un emisor externo.
    python herramientas/sitl_consigna_aud05.py --evaluar resultados/captura_b_<fecha>.csv [registro_externo.csv]
        Evalúa cada fase con las consignas ENVIADAS por esta herramienta (si las hay), las declaradas en un
        registro externo (cabecera CABECERA_EXTERNO; sincronía no verificada) o las observadas reenviadas.
        Salida: resultados/evaluacion_b_<fecha>.csv

Códigos de --evaluar: 0 fases válidas y coherentes con el modelo; 4 ídem según registro externo; 1 alguna fase
contradice el modelo; 2 no concluida; 3 argumentos no válidos. "Modelo" = lectura del código fuente de
ArduCopter (con 3559 la consigna de velocidad queda a cero). Umbrales: referencias de diseño, no validadas.
"""
import collections
import collections.abc
collections.MutableMapping = collections.abc.MutableMapping  # DroneKit en Python 3.10+

import bisect
import csv
import json
import math
import os
import re
import statistics
import sys
import threading
import time

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PUERTOS_SITL = (5762, 5763)
FIRMWARE_ADMITIDOS = ((4, 5, 7), (4, 7, 3))   # 4.5.7 es la versión del dron
MENSAJES = ("HEARTBEAT", "GLOBAL_POSITION_INT", "ATTITUDE", "POSITION_TARGET_LOCAL_NED", "STATUSTEXT",
            "EKF_STATUS_REPORT", "SET_POSITION_TARGET_LOCAL_NED")
MARCO_CUERPO = 9                               # MAV_FRAME_BODY_OFFSET_NED, el de AUD-05
GUIDED = 4                                     # custom_mode de ArduCopter
ARMADO = 128                                   # MAV_MODE_FLAG_SAFETY_ARMED
SEVERIDAD_WARNING = 4

# Plan B: (fase, máscara, vx m/s, duración s), vy = vz = 0. Reposos con 3527 y v = 0 (consigna nula válida).
PLAN_B = (("reposo_inicial", 3527, 0.0, 5.0), ("avance_3527", 3527, 0.30, 6.0),
          ("reposo_1", 3527, 0.0, 5.0), ("retroceso_3527", 3527, -0.30, 6.0),
          ("reposo_2", 3527, 0.0, 5.0), ("avance_3559", 3559, 0.30, 6.0),
          ("reposo_final", 3527, 0.0, 5.0))
V_MAX_MS = 0.30                   # ninguna consigna del plan puede superarla
TASA_HZ = 4.0
ALTURA_MIN_M = 1.0                # para empezar, para seguir enviando y para que una fase sea válida
HB_MAX_S = 2.0                    # HEARTBEAT del autopiloto más antiguo admitido durante el envío
ESPERA_MAX_S = 180.0              # tiempo para que el operador arme, pase a GUIDED y despegue
ESTABLE_S = 3.0                   # condiciones cumplidas de forma continua antes de empezar
POST_S = 5.0                      # registro tras el plan
HUECO_TRAMO_S = 2.0 / TASA_HZ
FRACCION_REGIMEN = 0.5            # se evalúa la segunda mitad de cada fase
RESPUESTA_MIN = 0.5               # avance medio >= 50 % de la orden (con su signo) => RESPONDE
REPOSO_MAX_MS = 0.10              # |v| horizontal media <= 0,10 m/s => NO RESPONDE
MIN_MUESTRAS = 4
assert all(abs(vx) <= V_MAX_MS for _, _, vx, _ in PLAN_B)

CABECERA_CAPTURA = ["t_local_s", "mensaje", "sistema", "componente", "contenido_json"]
CABECERA_EXTERNO = ["t_local_s", "fase", "type_mask", "vx", "vy", "vz"]
CABECERA_EVALUACION = ["seccion", "elemento", "valor", "estado", "origen_de_los_datos"]
ENVIADO = "enviado por esta herramienta (registro propio, mismo reloj)"
OBSERVADO = "observado en la captura"
EXTERNO = "registro externo (declarado por el emisor, no observado)"
CALCULO = "cálculo sobre la captura"


def abortar(texto, codigo=3):
    print(texto, file=sys.stderr)
    sys.exit(codigo)


def escribir(ruta, cabecera, filas):
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(cabecera)
        w.writerows(filas)


def leer(ruta):
    with open(ruta, newline="", encoding="utf-8") as fh:
        lector = csv.DictReader(fh)
        return lector.fieldnames or [], list(lector)


# --------------------------------------------------------------------------------------- conexión y registro
class Registro:
    """Telemetría, consignas enviadas y eventos en una sola lista, con el mismo reloj (t_local_s)."""

    def __init__(self, veh, contexto):
        self.veh, self.contexto, self.filas = veh, contexto, []
        self.cerrojo, self.activo, self.t0 = threading.Lock(), True, time.monotonic()
        self.ultimo_hb = None          # instante del último HEARTBEAT del autopiloto
        for nombre in MENSAJES:
            veh.add_message_listener(nombre, self._recibir)

    def t(self):
        return round(time.monotonic() - self.t0, 4)

    def _anadir(self, fila):
        with self.cerrojo:
            if self.activo:
                self.filas.append(fila)

    def _recibir(self, _veh, nombre, msg):
        if nombre == "HEARTBEAT" and msg.get_srcComponent() == 1 and msg.autopilot == 3 and msg.type == 2:
            self.ultimo_hb = time.monotonic()
        self._anadir([self.t(), nombre, msg.get_srcSystem(), msg.get_srcComponent(), json.dumps(msg.to_dict())])

    def enviado(self, fase, msg):
        self._anadir([self.t(), "TX", 0, 0, json.dumps(dict(msg.to_dict(), fase=fase))])

    def evento(self, texto):
        print(f"[t={self.t():7.2f} s] {texto}")
        self._anadir([self.t(), "EVENTO", 0, 0, json.dumps({"texto": texto})])

    def guardar(self):
        with self.cerrojo:
            self.activo = False
        self.contexto["duracion_s"] = self.t()
        ruta = os.path.join(RAIZ, "resultados", f"captura_b_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        escribir(ruta, CABECERA_CAPTURA, [[0.0, "CONTEXTO", 0, 0, json.dumps(self.contexto)]] + self.filas)
        cuenta = collections.Counter(f[1] for f in self.filas)
        print("Registrado: " + ", ".join(f"{k} {n}" for k, n in sorted(cuenta.items())))
        print(f"Captura: {ruta}")
        return ruta


def conectar_sitl(cadena):
    # SITL local o en WSL (Fase 3, P8: red privada 172.16.0.0/12 de WSL2). El dron real va por
    # UDP 14550 (ESP8266), que no se admite. El aislamiento se acredita además con SIM_SPEEDUP.
    m = re.fullmatch(r"tcp:(127\.0\.0\.1|localhost|172\.(?:1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3}):(\d+)", cadena)
    if m is None or int(m.group(2)) not in PUERTOS_SITL:
        abortar(f"Solo se admite tcp:127.0.0.1 o la IP de WSL (172.16-31.x.x) en los puertos {PUERTOS_SITL} (SITL).")
    from dronekit import connect
    veh = connect(cadena, wait_ready=True, heartbeat_timeout=15)
    t0 = time.monotonic()
    while veh.version.major is None and time.monotonic() - t0 < 10:
        time.sleep(0.5)
    v = veh.version
    firmware = (v.major, v.minor, v.patch)
    sim = veh.parameters.get("SIM_SPEEDUP", None)
    print(f"Firmware {v} (estable: {v.is_stable()}); SIM_SPEEDUP = {sim}")
    if sim is None or firmware not in FIRMWARE_ADMITIDOS or not v.is_stable():
        veh.close()
        abortar("Aislamiento no acreditado (se exige SITL con SIM_SPEEDUP y firmware estable admitido).", 2)
    contexto = {"inicio": time.strftime("%Y-%m-%d %H:%M:%S %z"), "conexion": cadena,
                "firmware": ".".join(map(str, firmware)), "sim_speedup": sim,
                "modo_al_conectar": veh.mode.name, "armado_al_conectar": veh.armed}
    return veh, contexto


def capturar(cadena, duracion_s):
    veh, contexto = conectar_sitl(cadena)
    reg = Registro(veh, contexto)
    reg.evento(f"captura sin envío durante {duracion_s:.0f} s (Ctrl+C para terminar antes)")
    try:
        while reg.t() < duracion_s:
            time.sleep(0.2)
    except KeyboardInterrupt:
        reg.evento("captura interrumpida por el operador")
    finally:
        reg.guardar()
        veh.close()


# ---------------------------------------------------------------------------------------------- emisor SITL
def condiciones(veh, reg):
    """None si se puede enviar; si no, el motivo."""
    if reg.ultimo_hb is None or time.monotonic() - reg.ultimo_hb > HB_MAX_S:
        return f"HEARTBEAT del autopiloto ausente más de {HB_MAX_S} s"
    if veh.mode.name != "GUIDED":
        return f"modo {veh.mode.name} (no GUIDED)"
    if not veh.armed:
        return "desarmado"
    alt = veh.location.global_relative_frame.alt
    if alt is None or alt < ALTURA_MIN_M:
        return f"altura {alt} m < {ALTURA_MIN_M} m"
    return None


def enviar(veh, reg, fase, mascara, vx):
    msg = veh.message_factory.set_position_target_local_ned_encode(
        0, 0, 0, MARCO_CUERPO, mascara, 0, 0, 0, vx, 0.0, 0.0, 0, 0, 0, 0, 0)
    veh.send_mavlink(msg)
    veh.flush()
    reg.enviado(fase, msg)       # tras el envío: DroneKit fija target_system y así queda registrado


def ensayar(cadena):
    veh, contexto = conectar_sitl(cadena)
    contexto["plan"] = PLAN_B
    reg = Registro(veh, contexto)
    try:
        reg.evento(f"esperando GUIDED + armado + altura >= {ALTURA_MIN_M} m durante {ESTABLE_S:.0f} s "
                   f"(máximo {ESPERA_MAX_S:.0f} s); el operador arma y despega en Mission Planner")
        t_lim, t_ok, motivo = time.monotonic() + ESPERA_MAX_S, None, "sin datos"
        try:
            while True:
                motivo = condiciones(veh, reg)
                t_ok = None if motivo else (t_ok or time.monotonic())
                if t_ok and time.monotonic() - t_ok >= ESTABLE_S:
                    break
                if time.monotonic() > t_lim:
                    reg.evento(f"NO INICIADO: condiciones no alcanzadas ({motivo}); no se envió ninguna consigna")
                    return 2
                time.sleep(0.2)
        except KeyboardInterrupt:
            reg.evento("NO INICIADO: interrumpido por el operador; no se envió ninguna consigna")
            return 2

        reg.evento("inicio del plan B")
        detenido, periodo, t_sig = None, 1.0 / TASA_HZ, time.monotonic()
        try:
            for fase, mascara, vx, dur in PLAN_B:
                reg.evento(f"fase {fase}: máscara {mascara}, vx {vx:+.2f} m/s, {dur:.0f} s")
                for _ in range(int(round(dur * TASA_HZ))):
                    detenido = condiciones(veh, reg)
                    if detenido:
                        break
                    enviar(veh, reg, fase, mascara, vx)
                    t_sig += periodo
                    time.sleep(max(0.0, t_sig - time.monotonic()))
                if detenido:
                    break
        except KeyboardInterrupt:
            detenido = "interrumpido por el operador"
        finally:
            if detenido:
                reg.evento(f"DETENIDO: {detenido}; envío de consigna nula")
                for _ in range(int(TASA_HZ)):
                    enviar(veh, reg, "parada", 3527, 0.0)
                    time.sleep(periodo)
        reg.evento("plan B completo; el vehículo queda en GUIDED: aterrice desde Mission Planner"
                   if not detenido else "plan B incompleto; tome el control desde Mission Planner")
        time.sleep(POST_S)
        return 2 if detenido else 0
    finally:
        reg.guardar()
        veh.close()


# ---------------------------------------------------------------------------------------------- evaluación
def leer_captura(ruta):
    cab, filas = leer(ruta)
    if cab != CABECERA_CAPTURA or not filas or filas[0]["mensaje"] != "CONTEXTO":
        abortar("El archivo no es una captura de esta herramienta.")
    contexto = json.loads(filas[0]["contenido_json"])
    datos = [(float(r["t_local_s"]), r["mensaje"], int(r["sistema"]), int(r["componente"]),
              json.loads(r["contenido_json"])) for r in filas[1:]]
    autopilotos = {s for _, m, s, c, d in datos
                   if m == "HEARTBEAT" and c == 1 and d.get("autopilot") == 3 and d.get("type") == 2}
    return contexto, datos, autopilotos


def consignas_observadas(datos, sysid):
    """Reenviadas por el autopiloto (emisor externo). Tramos de consignas idénticas sin huecos > HUECO_TRAMO_S,
    asignados a PLAN_B solo si coinciden uno a uno y en orden; si no, 'fuera_de_plan_<n>'."""
    tramos = []
    for t, m, _, _, d in sorted(datos, key=lambda x: x[0]):
        if m != "SET_POSITION_TARGET_LOCAL_NED" or d.get("target_system") not in (0, sysid):
            continue
        clave = (d["coordinate_frame"], d["type_mask"], round(d["vx"], 4), round(d["vy"], 4), round(d["vz"], 4))
        if tramos and tramos[-1][0] == clave and t - tramos[-1][1][-1] <= HUECO_TRAMO_S:
            tramos[-1][1].append(t)
        else:
            tramos.append((clave, [t]))
    plan = [(MARCO_CUERPO, m, vx, 0.0, 0.0) for _, m, vx, _ in PLAN_B]
    encaja = len(tramos) == len(plan) and all(c == p for (c, _), p in zip(tramos, plan))
    return [(t, PLAN_B[i][0] if encaja else f"fuera_de_plan_{i + 1}", c[1], c[2], c[3], c[4])
            for i, (c, ts) in enumerate(tramos) for t in ts]


def consignas_externas(ruta):
    cab, filas = leer(ruta)
    if cab != CABECERA_EXTERNO:
        abortar(f"Registro externo con cabecera distinta de {CABECERA_EXTERNO}.")
    return [(float(r["t_local_s"]), r["fase"], int(r["type_mask"]), float(r["vx"]), float(r["vy"]), float(r["vz"]))
            for r in filas]


def evaluar_fase(mascara, vx_plan, envios, propias):
    """Devuelve (clasificación o None, motivos de invalidez, avance, lateral, n)."""
    motivos = []
    if any(e[2] != mascara or abs(e[3] - vx_plan) > 1e-6 or e[4] or e[5] for e in envios):
        motivos.append("consignas distintas del plan")
    ts = sorted(e[0] for e in envios)
    t0, t1 = ts[0], ts[-1]
    if max((b - a for a, b in zip(ts, ts[1:])), default=0.0) > HUECO_TRAMO_S:
        motivos.append("hueco en las consignas")
    en = [x for x in propias if t0 <= x[0] <= t1]
    hb = [d for _, m, d in en if m == "HEARTBEAT"]
    if not hb or any(d["custom_mode"] != GUIDED or not d["base_mode"] & ARMADO for d in hb):
        motivos.append("fuera de GUIDED, desarmado o sin HEARTBEAT")
    gpi = [(t, d) for t, m, d in en if m == "GLOBAL_POSITION_INT"]
    if any(d["relative_alt"] / 1000.0 < ALTURA_MIN_M for _, d in gpi):
        motivos.append(f"altura < {ALTURA_MIN_M} m")
    avisos = [d["text"] for _, m, d in en if m == "STATUSTEXT" and d["severity"] <= SEVERIDAD_WARNING]
    if avisos:
        motivos.append("avisos: " + " | ".join(avisos))
    if len({d["flags"] for _, m, d in en if m == "EKF_STATUS_REPORT"}) != 1:
        motivos.append("EKF ausente o con cambios de estado")

    # Velocidad en ejes del cuerpo: GLOBAL_POSITION_INT (cm/s, NED) girada con el yaw de la ATTITUDE previa.
    att = sorted((d["time_boot_ms"], d["yaw"]) for _, m, d in propias if m == "ATTITUDE")
    t_reg = t0 + (t1 - t0) * (1.0 - FRACCION_REGIMEN)
    avance, lateral = [], []
    for t, d in gpi:
        i = bisect.bisect_right(att, (d["time_boot_ms"], math.inf)) - 1
        if t >= t_reg and i >= 0:
            yaw, vn, ve = att[i][1], d["vx"] / 100.0, d["vy"] / 100.0
            avance.append(vn * math.cos(yaw) + ve * math.sin(yaw))
            lateral.append(-vn * math.sin(yaw) + ve * math.cos(yaw))
    if len(avance) < MIN_MUESTRAS:
        motivos.append(f"{len(avance)} muestras en régimen")
    a = statistics.mean(avance) if avance else float("nan")
    l = statistics.mean(lateral) if lateral else float("nan")
    if motivos:
        return None, motivos, a, l, len(avance)
    if vx_plan and a / vx_plan >= RESPUESTA_MIN and abs(l) <= REPOSO_MAX_MS:
        return "RESPONDE", [], a, l, len(avance)
    if math.hypot(a, l) <= REPOSO_MAX_MS:
        return "NO RESPONDE", [], a, l, len(avance)
    return "INDETERMINADA", [], a, l, len(avance)


def evaluar(ruta_captura, ruta_externo=None):
    contexto, datos, autopilotos = leer_captura(ruta_captura)
    filas = [("entrada", "captura", ruta_captura, "INFO", OBSERVADO),
             ("entrada", "contexto de la captura", json.dumps(contexto, ensure_ascii=False), "INFO", OBSERVADO)]
    filas += [("evento", f"t={t:.2f} s", d["texto"], "INFO", ENVIADO) for t, m, _, _, d in datos if m == "EVENTO"]
    if len(autopilotos) != 1:
        filas.append(("entrada", "autopiloto identificado", sorted(autopilotos) or "ninguno", "NO DISPONIBLE", OBSERVADO))
        return terminar(filas, "PRUEBA B NO CONCLUIDA", 2)
    sysid = autopilotos.pop()
    propias = [(t, m, d) for t, m, s, c, d in datos if s == sysid and c == 1]
    propias_tx = [(t, d["fase"], d["type_mask"], d["vx"], d["vy"], d["vz"]) for t, m, _, _, d in datos if m == "TX"]
    observadas = consignas_observadas(datos, sysid)
    filas.append(("entrada", "consignas enviadas por esta herramienta / observadas reenviadas",
                  f"{len(propias_tx)} / {len(observadas)}", "INFO", OBSERVADO))
    if ruta_externo:
        envios, origen = consignas_externas(ruta_externo), EXTERNO
    elif propias_tx:
        envios, origen = propias_tx, ENVIADO
    else:
        envios, origen = observadas, OBSERVADO
    paradas = sum(1 for e in envios if e[1] == "parada")
    if paradas:
        filas.append(("entrada", "consignas nulas de parada", paradas, "INFO", origen))
    envios = [e for e in envios if e[1] != "parada"]
    if not envios:
        filas.append(("entrada", "consignas", "ninguna: no hay respuesta que evaluar", "NO DISPONIBLE", origen))
        return terminar(filas, "PRUEBA B NO CONCLUIDA", 2)
    ajenas = sorted({e[1] for e in envios} - {p[0] for p in PLAN_B})
    if ajenas:
        filas.append(("entrada", "fases fuera del plan", " ".join(ajenas), "NO DISPONIBLE", origen))

    estados = []
    for fase, mascara, vx, _ in PLAN_B:
        e = [x for x in envios if x[1] == fase]
        if not e:
            filas.append(("fase", fase, "sin consignas", "NO DISPONIBLE", origen))
            estados.append("NO DISPONIBLE")
            continue
        clase, motivos, a, l, n = evaluar_fase(mascara, vx, e, propias)
        esperado = "RESPONDE" if vx and mascara == 3527 else "NO RESPONDE"
        filas.append(("fase", f"{fase}: consignas / intervalo t_local_s",
                      f"{len(e)} / {min(x[0] for x in e):.2f}-{max(x[0] for x in e):.2f}", "INFO", origen))
        filas.append(("fase", f"{fase}: avance / lateral medios en régimen (m/s), n", f"{a:+.3f} / {l:+.3f}, {n}",
                      "INFO", OBSERVADO))
        if clase is None:
            filas.append(("fase", f"{fase}: resultado", "INVÁLIDA: " + "; ".join(motivos), "NO DISPONIBLE", CALCULO))
            estados.append("NO DISPONIBLE")
        else:
            estado = "OK" if clase == esperado else "FALLO"
            filas.append(("fase", f"{fase}: resultado", f"{clase} (modelo: {esperado})", estado, CALCULO))
            estados.append(estado)
    if "FALLO" in estados:
        return terminar(filas, "ALGUNA FASE CONTRADICE EL MODELO", 1)
    if ajenas or "NO DISPONIBLE" in estados:
        return terminar(filas, "PRUEBA B NO CONCLUIDA", 2)
    if origen == EXTERNO:
        return terminar(filas, "FASES VÁLIDAS Y COHERENTES CON EL MODELO SEGÚN REGISTRO EXTERNO (consignas no observadas)", 4)
    return terminar(filas, f"FASES VÁLIDAS Y COHERENTES CON EL MODELO (consignas: {origen})", 0)


def terminar(filas, resultado, codigo):
    ruta = os.path.join(RAIZ, "resultados", f"evaluacion_b_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    escribir(ruta, CABECERA_EVALUACION, [("resultado", "prueba B", resultado, "", "")] + filas)
    for f in filas:
        print(f"  [{f[3]:13s}] {f[1]}: {f[2]}")
    print(f"\nResultado: {resultado}\nSolo SITL; no extrapolable al dron físico.\nEvaluación: {ruta}")
    sys.exit(codigo)


def main():
    a = sys.argv[1:]
    if len(a) == 2 and a[0] == "--ensayo":
        sys.exit(ensayar(a[1]))
    elif len(a) in (2, 3) and a[0] == "--capturar":
        try:
            duracion = float(a[2]) if len(a) == 3 else 600.0
        except ValueError:
            duracion = -1.0
        if not 0.0 < duracion < math.inf:
            abortar("La duración debe ser un número de segundos mayor que 0.")
        capturar(a[1], duracion)
    elif len(a) in (2, 3) and a[0] == "--evaluar" and all(os.path.isfile(x) for x in a[1:]):
        evaluar(*a[1:])
    else:
        print(__doc__, file=sys.stderr)
        sys.exit(3)


if __name__ == "__main__":
    main()
