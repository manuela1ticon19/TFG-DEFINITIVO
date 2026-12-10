# -*- coding: utf-8 -*-
"""Fase 4, 4.1 — La FS-i6X por USB como emisora del SITL (sustituye al Joystick de Mission Planner).

Lee el mando con la API de joystick de Windows (winmm, la misma que joy.cpl; no hay que
instalar nada) y envía RC1-RC5 al SITL con RC_CHANNELS_OVERRIDE por el puerto 5765.
Solo traslada los sticks y el SWC de la autora: no genera órdenes propias, no arma ni cambia
de modo por su cuenta. Se niega a conectar si el destino no es un SITL (SIM_SPEEDUP).

  RC1 alabeo  (stick derecho ↔)      RC3 gas      (stick izquierdo ↕)
  RC2 cabeceo (stick derecho ↕)      RC4 guiñada  (stick izquierdo ↔)
  RC5 modo    (SWC: arriba Stabilize, centro AltHold, abajo Guided)

Al arrancar hay un asistente de 5 pasos para asignar los ejes (o se pasan con --ejes,
como imprime el asistente). Ctrl+C devuelve los canales al SITL: hacerlo SOLO con el dron
posado y desarmado (sin el mando, el gas del SITL vuelve al mínimo).

Requisitos: SITL lanzado con f3_sitl_wsl.sh (abre el 5765) y f4_sitl_vision.parm
(SERIAL5_PROTOCOL 2); Joystick de Mission Planner en «Disable».

Uso:  python herramientas/f4_mando_usb.py <IP de WSL> [--ejes <lo que imprime el asistente>]
"""
import argparse
import ctypes
import ipaddress
import math
import shutil
import sys
import time
from ctypes import wintypes
from pathlib import Path

from pymavlink import mavutil

PUERTO = 5765
EJES = ("X", "Y", "Z", "R", "U", "V")
HZ = 25.0
# Zona muerta de la guiñada (µs alrededor de 1500): el gas y la guiñada van en el mismo stick.
# 60 → 150 (Fase 5, 10/12/2026): por USB, RC4 se queda en 1562–1624 tras armar y al dar gas
# (4.1c-2/3 y 00000046.BIN: 1567–1607 y giro de ~60° al despegar), mientras que por radio la
# placa recibe 1499–1500 tras el mismo gesto (AUDITORIA_04, 4.3 A2 [OBS]). Es un artefacto de la
# cadena USB que contaminaría la comparación de leyes. Una guiñada voluntaria (> ±150 µs) sigue
# pasando, y armar (2000) y desarmar (1000) no cambian.
ZONA_MUERTA_GUINADA = 150


class JOYINFOEX(ctypes.Structure):
    _fields_ = [(n, wintypes.DWORD) for n in (
        "dwSize", "dwFlags", "X", "Y", "Z", "R", "U", "V",
        "dwButtons", "dwButtonNumber", "dwPOV", "dwReserved1", "dwReserved2")]


_winmm = ctypes.WinDLL("winmm")


def leer(joy_id):
    """Ejes normalizados 0..1 (dict X..V) o None si el mando no responde."""
    info = JOYINFOEX(dwSize=ctypes.sizeof(JOYINFOEX), dwFlags=0xFF)  # JOY_RETURNALL
    if _winmm.joyGetPosEx(joy_id, ctypes.byref(info)) != 0:
        return None
    return {e: getattr(info, e) / 65535.0 for e in EJES}


def buscar_mando():
    for i in range(16):
        if leer(i) is not None:
            return i
    sys.exit("No se encuentra ningún joystick. ¿Está la FS-i6X encendida y conectada por USB?")


def asistente(joy_id):
    """Asigna eje y rango a RC1-RC5: qué eje cambia más en cada gesto y qué valor da cada extremo.

    El rango importa: por USB la FS-i6X no llega a los extremos de Windows (gas abajo = 0,15, no 0),
    y sin calibrarlo el SITL recibía RC3 = 1150 con el gas abajo y no se podía armar con los sticks.
    """
    inicial = ("POSICIÓN INICIAL: stick IZQUIERDO abajo del todo y centrado a los lados; stick DERECHO "
               "suelto (en el centro); SWC arriba; SWA, SWB y SWD sin tocar durante todo el asistente.")
    print("\n" + inicial)
    input("Ponlo así y pulsa Enter... ")
    base = leer(joy_id)
    pasos = [  # (canal, gesto, PWM que debe dar el gesto, stick que vuelve al centro)
        (1, "lleva el stick DERECHO a la DERECHA del todo y mantenlo", 2000, True),
        (2, "lleva el stick DERECHO ARRIBA del todo y mantenlo", 1000, True),   # cabeceo adelante = PWM bajo
        (3, "sube el stick IZQUIERDO ARRIBA del todo (gas) y déjalo ahí", 2000, False),
        (4, "baja el stick IZQUIERDO abajo del todo y llévalo a la DERECHA del todo; mantenlo", 2000, True),
        (5, "pon el SWC ABAJO del todo", 2000, False),
    ]
    mapa = {}
    for canal, gesto, destino, centrado in pasos:
        input(f"\nPaso {canal} de 5: {gesto}. Sin soltarlo, pulsa Enter... ")
        v = leer(joy_id)
        dif = {e: v[e] - base[e] for e in EJES if e not in [m[0] for m in mapa.values()]}
        eje = max(dif, key=lambda e: abs(dif[e]))
        if abs(dif[eje]) < 0.2:
            sys.exit(f"No se detecta movimiento para RC{canal}. Repite el asistente.")
        extremo = v[eje]
        opuesto = 2 * base[eje] - extremo if centrado else base[eje]   # el otro extremo
        mapa[canal] = (eje, opuesto, extremo) if destino == 2000 else (eje, extremo, opuesto)
        print(f"   -> eje {eje}")
        input("   Ahora vuelve a la POSICIÓN INICIAL (stick izquierdo abajo y centrado, stick derecho "
              "suelto, SWC arriba) y pulsa Enter... ")
    texto = ",".join(f"{e}:{lo:.3f}:{hi:.3f}" for e, lo, hi in (mapa[c] for c in range(1, 6)))
    print(f"\nAsignación: --ejes {texto}\n(la próxima vez añádela al comando y te saltas el asistente)")
    return mapa


def mapa_de_texto(texto):
    """'X:0.146:0.854,...' -> {canal: (eje, valor a 1000 µs, valor a 2000 µs)}."""
    try:
        partes = [p.strip().upper().split(":") for p in texto.split(",")]
        mapa = {c: (p[0], float(p[1]), float(p[2])) for c, p in zip(range(1, 6), partes)}
    except (IndexError, ValueError):
        mapa = {}
    if len(mapa) != 5 or any(e not in EJES or lo == hi for e, lo, hi in mapa.values()):
        sys.exit("--ejes necesita 5 entradas EJE:valor_1000:valor_2000 separadas por comas (las imprime el asistente).")
    return mapa


def pwm(v, lo, hi):
    return int(round(min(2000.0, max(1000.0, 1000 + 1000 * (v - lo) / (hi - lo)))))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ip", help="IP de WSL que imprime f3_sitl_wsl.sh")
    ap.add_argument("--ejes", help="asignación que imprime el asistente (EJE:valor_1000:valor_2000 x5); omite el asistente")
    ap.add_argument("--solo-gas", action="store_true",
                    help="con el dron armado solo se envían el gas y el SWC (prueba 4.1: sin giros ni desplazamientos)")
    ap.add_argument("--swd", default="R:0.146:0.853",
                    help="eje y rango del SWD para RC6 (fuente del EKF en el SITL; RC6 bajo = visión, alto = GPS)")
    a = ap.parse_args()
    ip = ipaddress.ip_address(a.ip)
    if not (ip.is_private or ip.is_loopback):
        sys.exit("Solo se admite la IP privada del SITL en WSL (o 127.0.0.1).")

    joy_id = buscar_mando()
    print(f"Mando encontrado (joystick {joy_id}).")

    # SYSID 255 = SYSID_MYGCS: ArduPilot solo acepta RC_CHANNELS_OVERRIDE de su GCS.
    try:
        m = mavutil.mavlink_connection(f"tcp:{a.ip}:{PUERTO}", source_system=255, source_component=191,
                                       retries=0)
    except OSError:
        sys.exit(f"El puerto {PUERTO} no está abierto. El SITL solo lo abre cuando Mission Planner se ha "
                 "conectado al 5760 (en la ventana 1 debe salir «bind port 5765 for SERIAL5»).")
    if m.wait_heartbeat(timeout=10) is None:
        sys.exit(f"Sin respuesta en {a.ip}:{PUERTO}. ¿SITL lanzado con f3_sitl_wsl.sh y f4_sitl_vision.parm?")
    m.mav.param_request_read_send(m.target_system, m.target_component, b"SIM_SPEEDUP", -1)
    t0 = time.time()
    while True:
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if p is not None and p.param_id.rstrip("\x00") == "SIM_SPEEDUP":
            break
        if time.time() - t0 > 5:
            sys.exit("El destino no tiene SIM_SPEEDUP: no es un SITL. No se envía nada.")
    print("SITL confirmado (SIM_SPEEDUP).")

    mapa = mapa_de_texto(a.ejes) if a.ejes else asistente(joy_id)
    e6, lo6, hi6 = a.swd.upper().split(":")
    mapa[6] = (e6, float(lo6), float(hi6))
    print("\nEnviando el mando al SITL. Ctrl+C para terminar (SOLO con el dron posado y desarmado).\n")
    # Altura, rumbo y actitud para la línea de estado y el registro (GLOBAL_POSITION_INT y ATTITUDE a 10 Hz).
    # EXTENDED_SYS_STATE (245): si está en el suelo, para permitir el gas mínimo (desarme automático).
    for msg_id in (33, 30, 245):
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 100000, 0, 0, 0, 0, 0)
    # Registro del vuelo (sticks enviados, modo, altura, rumbo y actitud) en resultados/ (no se sube).
    carpeta = Path(__file__).resolve().parent.parent / "resultados" / "fase4"
    carpeta.mkdir(parents=True, exist_ok=True)
    ruta_csv = carpeta / f"mando_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    csv = open(ruta_csv, "w", encoding="utf-8")
    csv.write("t_s,rc1,rc2,rc3,rc4,rc5,rc6,modo,alt_m,rumbo_deg,roll_deg,pitch_deg,yaw_deg\n")
    print(f"Registro: {ruta_csv}")
    modo, alt, rumbo, att, ultimo, t_ini = "?", float("nan"), float("nan"), (float("nan"),) * 3, 0.0, time.time()
    armado, en_suelo = False, True
    fuente = "EKF VISION (sin confirmar: mueve el SWD)"   # el SITL arranca en el juego 1
    if a.solo_gas:
        print("--solo-gas: con el dron armado se ignoran alabeo, cabeceo y guiñada (1500); gas en tres zonas: "
              "arriba = sube 0,3 m/s, centro = mantiene, abajo = baja 0,3 m/s. "
              "Al posarse se desarma solo (o con Armar/Desarmar en Mission Planner).")
    try:
        while True:
            t = time.time()
            v = leer(joy_id)
            if v is None:
                print("\n¡Mando desconectado! No se envía nada (el SITL recupera sus canales en 3 s).")
                time.sleep(0.5)
                continue
            canales = [pwm(v[mapa[c][0]], mapa[c][1], mapa[c][2]) for c in range(1, 7)]
            if abs(canales[3] - 1500) < ZONA_MUERTA_GUINADA:   # evita guiñadas involuntarias al dar gas
                canales[3] = 1500
            if a.solo_gas and armado:   # en vuelo solo cuentan el gas y el SWC (armar sigue con el stick)
                canales[0] = canales[1] = canales[3] = 1500
                # Gas en tres zonas (intento 7: con el gas proporcional, leyendo la altura en
                # pantalla, se pasaba 0,5-0,7 m): stick en el tercio superior = sube a ~0,3 m/s
                # (1650), tercio central = mantiene (1500), tercio inferior = baja a ~0,3 m/s
                # (1350). En ALT_HOLD: THR_DZ 100, PILOT_SPEED_UP 250 cm/s. En el suelo, el
                # stick abajo del todo da el mínimo real: sin gas a cero no se desarma solo.
                if canales[2] > 1667:
                    canales[2] = 1650
                elif canales[2] >= 1333:
                    canales[2] = 1500
                elif not (en_suelo and canales[2] < 1100):
                    canales[2] = 1350
            m.mav.rc_channels_override_send(m.target_system, m.target_component, *canales, 0, 0)
            while (msg := m.recv_match(blocking=False)) is not None:
                tipo = msg.get_type()
                if tipo == "HEARTBEAT" and msg.get_srcSystem() == m.target_system and msg.type != 6:
                    armado = bool(msg.base_mode & 128)
                    modo = mavutil.mode_string_v10(msg) + (" ARMADO" if armado else " desarmado")
                elif tipo == "GLOBAL_POSITION_INT":
                    alt, rumbo = msg.relative_alt / 1000, msg.hdg / 100
                elif tipo == "STATUSTEXT" and "EKFPosSource" in msg.text:
                    # Confirmación del SITL: el juego de fuentes solo cambia cuando el SWD cambia
                    # (RC_Channel no lo aplica al arrancar; intento 7: el GPS nunca se activó).
                    fuente = {"LOW": "EKF VISION", "MIDDLE": "EKF ?", "HIGH": "EKF GPS"}.get(msg.text.split()[-1], "EKF ?")
                elif tipo == "EXTENDED_SYS_STATE":
                    en_suelo = msg.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
                elif tipo == "ATTITUDE":
                    att = tuple(math.degrees(a) for a in (msg.roll, msg.pitch, msg.yaw))
            csv.write(f"{t - t_ini:.3f}," + ",".join(map(str, canales)) +
                      f",{modo},{alt:.3f},{rumbo:.1f},{att[0]:.2f},{att[1]:.2f},{att[2]:.2f}\n")
            if t - ultimo > 0.2:
                ultimo = t
                # Lo importante primero: si la ventana es estrecha se corta por el final.
                # Gas: en ALT_HOLD/LOITER, 1400-1600 (THR_DZ 100) mantiene la altura.
                gas = canales[2]
                gas_txt = "MANTIENE" if 1400 <= gas <= 1600 else ("SUBE" if gas > 1600 else "BAJA")
                linea = f"Alt {alt:4.2f} m | Gas {gas} {gas_txt} | {fuente} | {modo} | {'SOLO GAS' if a.solo_gas else '4 EJES'} | Rumbo {rumbo:3.0f} | RC " + " ".join(map(str, canales))
                ancho = shutil.get_terminal_size().columns - 1   # más ancha que la ventana no se sobrescribe
                print("\r" + linea[:ancho].ljust(ancho), end="", flush=True)
            time.sleep(max(0.0, 1 / HZ - (time.time() - t)))
    except OSError:
        print("\nEl SITL ha cerrado la conexión (¿se cerró la ventana 1?). Fin.")
        return
    except KeyboardInterrupt:
        for _ in range(3):   # 0 = devolver el canal al SITL
            m.mav.rc_channels_override_send(m.target_system, m.target_component, 0, 0, 0, 0, 0, 0, 0, 0)
        print("\nCanales devueltos al SITL. Fin.")
    finally:
        csv.close()


if __name__ == "__main__":
    main()
