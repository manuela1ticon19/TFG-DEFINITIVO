#!/usr/bin/env bash
# Fase 3, P8 — Arranca el SITL ArduCopter 4.5.7 (mismo firmware que el dron) en WSL.
# No arma, no cambia de modo ni envía órdenes: eso lo hace la autora desde Mission Planner.
#
# Uso, desde PowerShell en la carpeta del repositorio:
#   wsl -d Ubuntu-24.04 -- bash herramientas/f3_sitl_wsl.sh [parámetros_extra.parm ...]
#   (Fase 4: ... herramientas/f3_sitl_wsl.sh herramientas/f4_sitl_vision.parm)
# Puertos (TCP, en la IP de WSL que se imprime al arrancar):
#   5760 -> Mission Planner (el SITL espera a esta conexión para arrancar)
#   5762 -> herramientas (sitl_consigna_aud05.py, f3_estado.py)
#   5763 -> cámara virtual (Fase 4)   5765 -> mando USB (f4_mando_usb.py, con SERIAL5_PROTOCOL 2)
# Se cierra con Ctrl+C. Cada arranque borra los parámetros (-w) y aplica copter.parm y,
# encima, herramientas/f3_sitl_failsafes.parm (failsafes como en el .param de la placa).
# La salida del SITL va a ~/sitl_f3/sitl.log y se muestra aquí: si la salida del SITL
# era la consola y esta se rompía, el SITL terminaba al recibir una conexión.
set -e
APM=~/src/ardupilot
AQUI="$(cd "$(dirname "$0")" && pwd)"
# Fase 4: en el HOME de WSL y no en /tmp, que se vacía al apagarse WSL: así se conservan
# los logs del SITL (~/sitl_f3/logs/*.BIN) para analizar cada vuelo.
DIR=~/sitl_f3
[ -x "$APM/build/sitl/bin/arducopter" ] || { echo "No existe $APM/build/sitl/bin/arducopter"; exit 1; }
if pgrep -x arducopter > /dev/null; then echo "Ya hay un SITL en marcha (pgrep arducopter). Ciérrelo antes."; exit 1; fi
echo "ArduPilot: $(cd "$APM" && git describe --tags 2>/dev/null)"
DEFAULTS="$APM/Tools/autotest/default_params/copter.parm,$AQUI/f3_sitl_failsafes.parm"
for extra in "$@"; do
  RUTA="$(cd "$(dirname "$extra")" && pwd)/$(basename "$extra")"
  [ -f "$RUTA" ] || { echo "No existe $extra"; exit 1; }
  DEFAULTS="$DEFAULTS,$RUTA"
done
echo "Parámetros: $DEFAULTS"
# Fase 5: el SITL relee los parámetros por defecto ~20 veces al arrancar y leerlos de /mnt/c
# (disco de Windows) es lento: con 5 archivos, Mission Planner se cansaba de esperar el HEARTBEAT.
# Se copian, en el mismo orden (el último valor manda), a un único archivo en el disco de WSL.
mkdir -p "$DIR"
LOCAL="$DIR/parametros_sitl.parm"
: > "$LOCAL"
IFS=',' read -ra LISTA <<< "$DEFAULTS"
for f in "${LISTA[@]}"; do printf '\n# --- %s\n' "$f" >> "$LOCAL"; tr -d '\r' < "$f" >> "$LOCAL"; done
DEFAULTS="$LOCAL"
# Fase 4, 4.2F: rumbo inicial del dron en el SITL (grados), p. ej. SITL_RUMBO=30. Por defecto 0 (mirando a la pared).
echo "Rumbo inicial: ${SITL_RUMBO:-0}°"
mkdir -p "$DIR" && cd "$DIR"
IP=$(hostname -I | awk '{print $1}')
echo "IP de WSL: $IP"
echo "  Mission Planner: TCP, host $IP, puerto 5760"
echo "  Herramientas:    tcp:$IP:5762"
echo "  Mando USB:       tcp:$IP:5765 (f4_mando_usb.py)"
"$APM/build/sitl/bin/arducopter" --model + --speedup 1 -I0 -w --serial5 tcp:5 \
  --defaults "$DEFAULTS" \
  --home 41.6523,-4.7245,700,"${SITL_RUMBO:-0}" > "$DIR/sitl.log" 2>&1 < /dev/null &
PID=$!
trap 'kill $PID 2>/dev/null; wait $PID 2>/dev/null; echo "SITL cerrado."; exit 0' INT TERM
echo "SITL en marcha (pid $PID). Registro: $DIR/sitl.log. Ctrl+C para cerrar."
# «Loaded defaults» se repite en cada relectura: se oculta en pantalla (queda en sitl.log).
tail -n +1 -f "$DIR/sitl.log" --pid=$PID | grep --line-buffered -v "^Loaded defaults" || true
wait $PID 2>/dev/null || true
echo "El SITL ha terminado (código $?). Últimas líneas del registro:"; tail -5 "$DIR/sitl.log"
