# -*- coding: utf-8 -*-
"""Fase 3, P6 (R-38) — Pérdida y latencia del enlace MAVLink en los dos sentidos.

Solo envía HEARTBEAT (1 Hz, como una estación de tierra), TIMESYNC (petición con
tc1 = 0) y una petición de telemetría REQUEST_DATA_STREAM a --telemetria Hz, como hace
DroneKit (AUD-05) al conectar; la placa tiene SR1_* = 0 y sin ella apenas envía nada.
En Copter-4.5.7 esa petición solo cambia las tasas en memoria (persist_streamrates()
es false): no guarda parámetros. No envía consignas de movimiento, no arma, no cambia
de modo ni parámetros. Si observa el vehículo armado, se detiene.

Carga (--carga-hz): TIMESYNC de relleno con tc1 = 1 y ts1 = 1. ArduPilot 4.5.7 los toma
como respuesta a una petición suya que no existe y los descarta sin responder
(handle_timesync: «tc1 != 0» y «ts1 != sent_ts1» -> return). Sirven para reproducir el
tráfico de subida de AUD-05 sin añadir respuestas a la bajada. AUD-05 a 30 Hz con
MAVLink 1: 129 B/ciclo = 3870 B/s; con 30 peticiones/s, --carga-hz 145 da ~3,9 kB/s
(comprobar la línea «Tráfico PC -> dron» del resumen).

Medidas:
  - Ida y vuelta: ArduPilot 4.5.7 responde cada TIMESYNC con el mismo ts1
    (GCS_MAVLINK::handle_timesync); las peticiones sin respuesta son pérdidas en la ida,
    en la vuelta, o respuestas descartadas por falta de hueco en su búfer de salida.
  - Dron -> PC: huecos en el número de secuencia MAVLink de lo que envía el autopiloto.
  - PC -> dron (estimada): 1 - (1 - p_ida_vuelta) / (1 - p_dron_pc), suponiendo que la
    respuesta se pierde en la vuelta con la misma probabilidad que el resto del tráfico.

Uso (PC con el enlace del dron; Mission Planner cerrado, porque comparte el puerto):
  python herramientas/f3_enlace.py udpin:0.0.0.0:14550 --duracion 300 --hz 30
  python herramientas/f3_enlace.py udpin:0.0.0.0:14550 --duracion 300 --hz 30 --carga-hz 145
  python herramientas/f3_enlace.py tcp:127.0.0.1:5760 --duracion 30      (SITL)
Salida: resultados/f3_enlace_<fecha>_timesync.csv, _secuencia.csv (todo lo recibido del
autopiloto: tiempo, componente, número de secuencia y tipo) y _resumen.txt (resultados/
no se sube).

Secuencia (corregido el 03/12/2026, tras el primer banco): un salto de 2 a 128 cuenta
como mensajes perdidos; 0 es un duplicado y más de 128 un paquete atrasado (llega
después de otro posterior). Antes, un duplicado o un atrasado contaba ~254 perdidos.
"""
import argparse
import csv
import statistics
import sys
import time
from collections import Counter
from pathlib import Path

from pymavlink import mavutil

RAIZ = Path(__file__).resolve().parent.parent
ENVIABLES = {"HEARTBEAT", "TIMESYNC", "REQUEST_DATA_STREAM"}   # todo lo que puede transmitir


def percentil(valores, p):
    if not valores:
        return float("nan")
    v = sorted(valores)
    return v[min(len(v) - 1, int(round(p / 100.0 * (len(v) - 1))))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("conexion", help="p. ej. udpin:0.0.0.0:14550 (ESP8266) o tcp:127.0.0.1:5760 (SITL)")
    ap.add_argument("--duracion", type=float, default=300.0, help="segundos (por defecto 300)")
    ap.add_argument("--hz", type=float, default=30.0, help="peticiones TIMESYNC por segundo (por defecto 30)")
    ap.add_argument("--carga-hz", type=float, default=0.0,
                    help="TIMESYNC de relleno por segundo, ignorados por ArduPilot (0 = sin carga)")
    ap.add_argument("--telemetria", type=float, default=4.0,
                    help="Hz de telemetría pedidos al conectar, como DroneKit (0 = no pedir)")
    ap.add_argument("--salida", default=None, help="prefijo de los archivos (por defecto en resultados/)")
    a = ap.parse_args()
    if (not (0.5 <= a.hz <= 200.0) or a.duracion <= 0 or not (0.0 <= a.telemetria <= 50.0)
            or not (0.0 <= a.carga_hz <= 400.0)):
        sys.exit("--hz entre 0,5 y 200, --duracion positiva, --telemetria entre 0 y 50 y --carga-hz entre 0 y 400")

    prefijo = Path(a.salida) if a.salida else RAIZ / "resultados" / f"f3_enlace_{time.strftime('%Y%m%d_%H%M%S')}"
    prefijo.parent.mkdir(parents=True, exist_ok=True)

    mav = mavutil.mavlink_connection(a.conexion, source_system=255, source_component=190)
    bytes_tx = 0

    def enviar(msg):
        nonlocal bytes_tx
        assert msg.get_type() in ENVIABLES, msg.get_type()
        buf = msg.pack(mav.mav)
        mav.write(buf)
        bytes_tx += len(buf)

    def heartbeat():
        enviar(mav.mav.heartbeat_encode(mavutil.mavlink.MAV_TYPE_GCS,
                                        mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0))

    print(f"[ENLACE] Conectando a {a.conexion} ... (esperando HEARTBEAT del autopiloto)")
    hb = None
    t_lim = time.perf_counter() + 20.0
    while hb is None and time.perf_counter() < t_lim:
        heartbeat()  # en UDP el ESP8266/SITL aprende la dirección del PC al recibir algo
        hb = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if hb is not None and hb.get_srcComponent() != 1:
            hb = None
    if hb is None:
        sys.exit("[ENLACE] Sin HEARTBEAT del autopiloto en 20 s.")
    sysid = hb.get_srcSystem()
    if hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        sys.exit("[ENLACE] El vehículo está ARMADO: esta prueba se hace desarmado. No se envía nada más.")
    if a.telemetria > 0:
        enviar(mav.mav.request_data_stream_encode(sysid, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL,
                                                  int(round(a.telemetria)), 1))
    print(f"[ENLACE] Autopiloto sysid {sysid}, desarmado. Prueba de {a.duracion:.0f} s a {a.hz:g} Hz"
          f" (telemetría pedida: {a.telemetria:g} Hz).")

    enviados = {}              # ts1 -> t_envio
    respuestas = {}            # ts1 -> t_respuesta
    seq_ultimo = {}            # (sysid, compid) -> último seq
    seq_recibidos = Counter()
    seq_perdidos = Counter()
    seq_duplicados = Counter()
    seq_atrasados = Counter()
    registro_rx = []           # (t, sysid, compid, seq, tipo, clase)
    ts_duplicadas = [0]        # respuestas TIMESYNC repetidas
    ts_peticiones_ap = [0]     # peticiones TIMESYNC propias de ArduPilot (tc1 = 0)
    tipos_rx = Counter()
    bytes_rx = 0
    drop_rate = []
    armado_visto = False
    respuestas_relleno = [0]

    periodo = 1.0 / a.hz
    t0 = time.perf_counter()
    t_sig_ts = t0
    t_sig_hb = t0
    t_sig_carga = t0 if a.carga_hz > 0 else float("inf")
    periodo_carga = 1.0 / a.carga_hz if a.carga_hz > 0 else float("inf")
    n_carga = 0
    t_fin = t0 + a.duracion
    t_aviso = t0 + 10.0
    ts_contador = time.time_ns()   # ts1 únicos y crecientes

    def recibir(hasta):
        nonlocal bytes_rx, armado_visto
        while True:
            restante = hasta - time.perf_counter()
            msg = mav.recv_match(blocking=True, timeout=max(0.0, min(restante, 0.005)))
            if msg is None:
                if time.perf_counter() >= hasta:
                    return
                continue
            ahora = time.perf_counter()
            tipo = msg.get_type()
            if tipo == "BAD_DATA":
                tipos_rx[tipo] += 1
                continue
            tipos_rx[tipo] += 1
            bytes_rx += len(msg.get_msgbuf())
            clave = (msg.get_srcSystem(), msg.get_srcComponent())
            if clave[0] == sysid:
                s = msg.get_seq()
                clase = "primero"
                if clave in seq_ultimo:
                    salto = (s - seq_ultimo[clave]) % 256
                    if salto == 0:
                        clase = "duplicado"
                        seq_duplicados[clave] += 1
                    elif salto > 128:
                        clase = "atrasado"
                        seq_atrasados[clave] += 1
                    else:
                        clase = "ok" if salto == 1 else f"hueco_{salto - 1}"
                        seq_perdidos[clave] += salto - 1
                        seq_ultimo[clave] = s
                else:
                    seq_ultimo[clave] = s
                seq_recibidos[clave] += 1
                registro_rx.append((ahora - t0, clave[0], clave[1], s, tipo, clase))
            if tipo == "TIMESYNC" and msg.ts1 == 1:
                respuestas_relleno[0] += 1        # no debería ocurrir: el relleno no se responde
            if tipo == "TIMESYNC" and msg.tc1 == 0:
                ts_peticiones_ap[0] += 1
            elif tipo == "TIMESYNC" and msg.tc1 != 0 and msg.ts1 in respuestas:
                ts_duplicadas[0] += 1
            if tipo == "TIMESYNC" and msg.tc1 != 0 and msg.ts1 in enviados and msg.ts1 not in respuestas:
                respuestas[msg.ts1] = ahora
            elif tipo == "SYS_STATUS":
                drop_rate.append(msg.drop_rate_comm)
            elif tipo == "HEARTBEAT" and clave == (sysid, 1):
                if msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                    armado_visto = True
            if ahora >= hasta:
                return

    while time.perf_counter() < t_fin and not armado_visto:
        ahora = time.perf_counter()
        if ahora >= t_sig_hb:
            heartbeat()
            t_sig_hb += 1.0
        if ahora >= t_sig_ts:
            ts_contador += 1
            enviados[ts_contador] = time.perf_counter()
            enviar(mav.mav.timesync_encode(0, ts_contador))
            t_sig_ts += periodo
            if t_sig_ts < ahora:          # no recuperar envíos atrasados en ráfaga
                t_sig_ts = ahora + periodo
        while time.perf_counter() >= t_sig_carga:
            enviar(mav.mav.timesync_encode(1, 1))   # relleno: ArduPilot lo descarta sin responder
            n_carga += 1
            t_sig_carga += periodo_carga
            if t_sig_carga < time.perf_counter():
                t_sig_carga = time.perf_counter() + periodo_carga
        recibir(min(t_sig_ts, t_sig_hb, t_sig_carga))
        if time.perf_counter() >= t_aviso:
            n = len(enviados)
            print(f"[ENLACE] {time.perf_counter() - t0:5.0f} s | TIMESYNC enviados {n} | respondidos {len(respuestas)}")
            t_aviso += 10.0
    if armado_visto:
        print("[ENLACE] Se ha observado el vehículo ARMADO: prueba interrumpida.")
    recibir(time.perf_counter() + 2.0)   # respuestas rezagadas
    duracion = time.perf_counter() - t0
    mav.close()

    # --- Resultados ---
    n_env = len(enviados)
    rtts = [(respuestas[k] - enviados[k]) * 1000.0 for k in enviados if k in respuestas]
    p_iv = 1.0 - len(rtts) / n_env if n_env else float("nan")
    rec = sum(seq_recibidos.values())
    perd = sum(seq_perdidos.values())
    p_vuelta = perd / (rec + perd) if rec + perd else float("nan")
    p_ida = 1.0 - (1.0 - p_iv) / (1.0 - p_vuelta) if p_vuelta < 1.0 else float("nan")
    texto_ida = (f"{100 * p_ida:.2f} %" if p_ida >= 0.0
                 else f"no estimable ({100 * p_ida:.2f} %: la vuelta pierde más que la ida y vuelta)")
    por_comp = {f"{k[0]}/{k[1]}": (seq_recibidos[k], seq_perdidos[k], seq_duplicados[k], seq_atrasados[k])
                for k in sorted(seq_recibidos)}
    racha, racha_max = 0, 0
    for k in sorted(enviados):
        racha = 0 if k in respuestas else racha + 1
        racha_max = max(racha_max, racha)

    lineas = [
        f"Conexión: {a.conexion} | autopiloto sysid {sysid} | duración {duracion:.1f} s | {a.hz:g} Hz"
        f" | telemetría pedida {a.telemetria:g} Hz | relleno {a.carga_hz:g} Hz ({n_carga} enviados,"
        f" {respuestas_relleno[0]} respondidos)",
        f"TIMESYNC: enviados {n_env}, respondidos {len(rtts)}, pérdida ida y vuelta {100 * p_iv:.2f} %"
        f" (racha máx. sin respuesta {racha_max}, = {racha_max / a.hz:.2f} s)",
        f"RTT ms: mediana {statistics.median(rtts) if rtts else float('nan'):.1f}, p95 {percentil(rtts, 95):.1f},"
        f" p99 {percentil(rtts, 99):.1f}, máx {max(rtts) if rtts else float('nan'):.1f}",
        f"Dron -> PC (secuencia MAVLink): recibidos {rec}, perdidos {perd}, pérdida {100 * p_vuelta:.2f} %;"
        f" duplicados {sum(seq_duplicados.values())}, atrasados {sum(seq_atrasados.values())}",
        f"Por componente sysid/compid: (recibidos, perdidos, duplicados, atrasados) {por_comp}",
        f"TIMESYNC: respuestas duplicadas {ts_duplicadas[0]}, peticiones propias de ArduPilot {ts_peticiones_ap[0]}",
        f"PC -> dron (estimada): {texto_ida}",
        f"Tráfico: PC -> dron {bytes_tx / duracion:.0f} B/s; dron -> PC {bytes_rx / duracion:.0f} B/s",
        f"SYS_STATUS.drop_rate_comm: {sorted(set(drop_rate)) if drop_rate else 'no recibido'}",
        f"Mensajes recibidos por tipo: {dict(tipos_rx.most_common(12))}",
        f"Vehículo armado durante la prueba: {'SÍ (interrumpida)' if armado_visto else 'no'}",
    ]
    print("\n".join(lineas))
    with open(f"{prefijo}_timesync.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["ts1", "t_envio_s", "t_respuesta_s", "rtt_ms"])
        for k in sorted(enviados):
            t_e = enviados[k] - t0
            t_r = (respuestas[k] - t0) if k in respuestas else None
            w.writerow([k, f"{t_e:.4f}", "" if t_r is None else f"{t_r:.4f}",
                        "" if t_r is None else f"{(t_r - t_e) * 1000.0:.2f}"])
    with open(f"{prefijo}_secuencia.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "sysid", "compid", "seq", "tipo", "clase"])
        w.writerows((f"{r[0]:.4f}",) + r[1:] for r in registro_rx)
    with open(f"{prefijo}_resumen.txt", "w", encoding="utf-8") as f:
        f.write("\n".join(lineas) + "\n")
    print(f"[ENLACE] Registro: {prefijo}_timesync.csv, _secuencia.csv y _resumen.txt")


if __name__ == "__main__":
    main()
