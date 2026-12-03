# -*- coding: utf-8 -*-
"""Fase 3, P8 — Registro de system_status, modo, armado y avisos del autopiloto (solo escucha).

Nunca transmite HEARTBEAT: así no oculta el failsafe de GCS, que solo mira los heartbeats
de SYSID_MYGCS (255); esta herramienta usa el sysid 254. Lo único que envía, cada 5 s, es
un TIMESYNC de relleno (tc1 = 1, ts1 = 1) que ArduPilot descarta sin responder
(handle_timesync); sirve para que el canal quede «activo» y reciba los STATUSTEXT, que
ArduPilot solo envía a canales de los que ha recibido algún paquete
(GCS_MAVLINK::packetReceived, GCS::statustext_send_channel_mask). Pensado para el SITL.

Muestra cada cambio de system_status, modo o armado y cada STATUSTEXT. Para anotar lo que
se hace en Mission Planner, escribir una etiqueta en esta consola y pulsar Intro
(p. ej. «b armado en tierra»); queda en el registro con su hora.

Uso:   python herramientas/f3_estado.py tcp:172.x.x.x:5763 [--duracion 7200]
Salida: resultados/f3_estado_<fecha>.csv (una fila por HEARTBEAT del autopiloto, STATUSTEXT o marca)
        y un resumen por consola: system_status observado en cada tramo entre marcas.
"""
import argparse
import csv
import queue
import sys
import threading
import time
from collections import Counter
from pathlib import Path

from pymavlink import mavutil

RAIZ = Path(__file__).resolve().parent.parent
NOMBRE_ESTADO = {k: v.name.replace("MAV_STATE_", "") for k, v in mavutil.mavlink.enums["MAV_STATE"].items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("conexion")
    ap.add_argument("--duracion", type=float, default=7200.0, help="segundos (por defecto 2 h)")
    a = ap.parse_args()

    ruta = RAIZ / "resultados" / f"f3_estado_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    ruta.parent.mkdir(parents=True, exist_ok=True)
    mav = mavutil.mavlink_connection(a.conexion, source_system=254, source_component=191)

    marcas = queue.Queue()

    def leer_teclado():
        for linea in sys.stdin:
            marcas.put(linea.strip() or "marca")
    threading.Thread(target=leer_teclado, daemon=True).start()

    print(f"[ESTADO] Escuchando {a.conexion} (sin HEARTBEAT; solo un TIMESYNC de relleno cada 5 s)."
          " Escriba una etiqueta + Intro para marcar.")
    t0 = time.perf_counter()
    filas = []
    anterior = None
    marca_actual = "inicio"
    por_tramo = {}            # marca -> Counter(system_status)
    hb_ap = 0
    t_relleno = 0.0
    t_ultimo_hb = time.perf_counter()
    avisado_sin_hb = False
    try:
        while time.perf_counter() - t0 < a.duracion:
            while not marcas.empty():
                marca_actual = marcas.get()
                t = time.perf_counter() - t0
                filas.append([f"{t:.2f}", "MARCA", "", "", "", marca_actual])
                print(f"[{t:7.1f} s] ---- MARCA: {marca_actual}")
            if time.perf_counter() - t_relleno >= 5.0:
                mav.mav.timesync_send(1, 1)   # relleno ignorado por ArduPilot; activa el canal
                t_relleno = time.perf_counter()
            msg = mav.recv_match(type=["HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=0.2)
            sin_hb = time.perf_counter() - t_ultimo_hb
            if sin_hb > 5.0 and not avisado_sin_hb:
                print(f"[ESTADO] Sin HEARTBEAT del autopiloto desde hace {sin_hb:.0f} s (¿SITL cerrado?).")
                avisado_sin_hb = True
            if sin_hb > 30.0:
                print("[ESTADO] 30 s sin HEARTBEAT del autopiloto: se termina el registro.")
                break
            if msg is None:
                continue
            t = time.perf_counter() - t0
            if msg.get_type() == "STATUSTEXT":
                filas.append([f"{t:.2f}", "STATUSTEXT", "", "", "", msg.text])
                print(f"[{t:7.1f} s] AVISO: {msg.text}")
                continue
            if msg.get_srcComponent() != 1 or msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                continue
            hb_ap += 1
            t_ultimo_hb = time.perf_counter()
            avisado_sin_hb = False
            estado = NOMBRE_ESTADO.get(msg.system_status, str(msg.system_status))
            modo = mavutil.mode_string_v10(msg)
            armado = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            filas.append([f"{t:.2f}", "HEARTBEAT", estado, modo, int(armado), marca_actual])
            por_tramo.setdefault(marca_actual, Counter())[estado] += 1
            actual = (estado, modo, armado)
            if actual != anterior:
                print(f"[{t:7.1f} s] system_status={estado:9s} modo={modo:10s} armado={'SÍ' if armado else 'no'}")
                anterior = actual
        else:
            print(f"[ESTADO] Duración máxima alcanzada ({a.duracion:.0f} s): se termina el registro.")
    except KeyboardInterrupt:
        print("[ESTADO] Interrumpido.")
    finally:
        with open(ruta, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "tipo", "system_status", "modo", "armado", "marca_o_texto"])
            w.writerows(filas)
        print(f"[ESTADO] HEARTBEAT del autopiloto: {hb_ap}. system_status por tramo (marca: recuento):")
        for marca, c in por_tramo.items():
            print(f"   {marca}: {dict(c)}")
        print(f"[ESTADO] Registro: {ruta}")


if __name__ == "__main__":
    main()
