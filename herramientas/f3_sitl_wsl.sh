#!/usr/bin/env bash
# Fase 3, P8 — Arranca el SITL ArduCopter 4.5.7 (mismo firmware que el dron) en WSL.
# No arma, no cambia de modo ni envía órdenes: eso lo hace la autora desde Mission Planner.
#
# Uso, desde PowerShell en la carpeta del repositorio:
#   wsl -d Ubuntu-24.04 -- bash herramientas/f3_sitl_wsl.sh
# Puertos (TCP, en la IP de WSL que se imprime al arrancar):
#   5760 -> Mission Planner (el SITL espera a esta conexión para arrancar)
#   5762 -> herramientas (sitl_consigna_aud05.py, f3_estado.py)
# Se cierra con Ctrl+C. Cada arranque borra los parámetros (-w) y aplica copter.parm y,
# encima, herramientas/f3_sitl_failsafes.parm (failsafes como en el .param de la placa).
# La salida del SITL va a /tmp/sitl_f3/sitl.log y se muestra aquí: si la salida del SITL
# era la consola y esta se rompía, el SITL terminaba al recibir una conexión.
set -e
APM=~/src/ardupilot
AQUI="$(cd "$(dirname "$0")" && pwd)"
DIR=/tmp/sitl_f3
[ -x "$APM/build/sitl/bin/arducopter" ] || { echo "No existe $APM/build/sitl/bin/arducopter"; exit 1; }
if pgrep -x arducopter > /dev/null; then echo "Ya hay un SITL en marcha (pgrep arducopter). Ciérrelo antes."; exit 1; fi
echo "ArduPilot: $(cd "$APM" && git describe --tags 2>/dev/null)"
mkdir -p "$DIR" && cd "$DIR"
IP=$(hostname -I | awk '{print $1}')
echo "IP de WSL: $IP"
echo "  Mission Planner: TCP, host $IP, puerto 5760"
echo "  Herramientas:    tcp:$IP:5762"
"$APM/build/sitl/bin/arducopter" --model + --speedup 1 -I0 -w \
  --defaults "$APM/Tools/autotest/default_params/copter.parm,$AQUI/f3_sitl_failsafes.parm" \
  --home 41.6523,-4.7245,700,0 > "$DIR/sitl.log" 2>&1 < /dev/null &
PID=$!
trap 'kill $PID 2>/dev/null; wait $PID 2>/dev/null; echo "SITL cerrado."; exit 0' INT TERM
echo "SITL en marcha (pid $PID). Registro: $DIR/sitl.log. Ctrl+C para cerrar."
tail -n +1 -f "$DIR/sitl.log" --pid=$PID || true
wait $PID 2>/dev/null || true
echo "El SITL ha terminado (código $?). Últimas líneas del registro:"; tail -5 "$DIR/sitl.log"
