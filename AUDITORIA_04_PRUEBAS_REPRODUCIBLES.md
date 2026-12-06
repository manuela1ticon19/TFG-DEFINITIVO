# Fase 4 — Pruebas reproducibles (SITL y banco)

**Inicio:** 03/12/2026 · **Rama:** `Fase-4` · **Base:** Fase 3 cerrada (`AUDITORIA_03_COMUNICACIONES_CONTROL.md`, PR #2, `315f1dd`).

**Objetivo (inventario §10):** integración en SITL con inyección de fallos; banco sin hélices: ejes, fusión y failsafe. Salida: evidencia reproducible y registros.

Etiquetas: [OBS] hardware · [SITL] simulación · [SINT] prueba sintética · [CALC] calculado · [COD] leído del código o de la fuente · [DEC] decisión aprobada · [PROP] propuesta.

## 4.0 Plan y decisiones (03/12/2026)

| Parte | Contenido | Quién |
|---|---|---|
| 4.1 | **Cámara virtual + AUD-05 en SITL 4.5.7, en lazo cerrado.** La cámara genera, con la calibración D-0, la imagen que vería la RunCam desde la posición real del dron simulado (`SIM_STATE`). AUD-05 se ejecuta **sin modificar**: una herramienta sustituye `cv2.VideoCapture` y apunta la conexión al SITL | Asistente; la autora pilota en Mission Planner con la FS-i6X por USB |
| 4.1b | **Gazebo como escenario visual para la defensa** (sala 3D, pared con el ArUco a 1,5 m, cuadricóptero y vista de cámara), con la misma herramienta y otra fuente de imagen. Con límite de tiempo: si el rendimiento en WSL no basta, la cámara virtual con una vista lateral animada | Asistente |
| 4.2 | **Inyección de fallos en SITL:** huecos de visión (D-1), ruido de vídeo (D-2), valores atípicos de guiñada, failsafes en control, pérdida de enlace y fallo de cámara. **A-12:** guiñada de la brújula frente a visión con cambio de fuente, despegando sin marcador visible. EKF durante el hueco de D-1. Dudas del origen del EKF (AUDITORIA_01_REQUISITOS §14) | Asistente prepara; la autora pilota |
| 4.3 | **Banco con el dron real (sin hélices, desarmado) y el ArUco:** a) AUD-05 completo con cámara real y Pixhawk; b) movimiento a mano (umbral de D-2 y guiñada en movimiento); c) retardo de la cadena de vídeo (`VISO_DELAY_MS`); d) fusión en la placa tras cambiar `VISO_TYPE` y `EK3_SRC1_*` | La autora, con pasos del asistente |
| 4.4 | Cierre, decisión de A-12 y commit | Ambos |

**Decisiones de la autora (03/12/2026) [DEC]:** orden cámara virtual → Gazebo → banco. La fusión en la placa (4.3d) se adelanta a esta fase, después del SITL, para cambiar la placa una sola vez con la configuración de guiñada ya probada; antes se guardan los parámetros actuales en un archivo. Pilotaje del SITL con la FS-i6X por cable USB (Joystick de Mission Planner).

**Montaje de vuelo de referencia (autora, 03/12/2026):** despegue desde el suelo a 120 cm de la pared; centro del marcador a 1,5 m de altura; objetivo 80 cm.

## 4.1 Cámara virtual + AUD-05 en lazo cerrado con SITL 4.5.7 (03/12/2026)

### Herramientas
| Archivo | Función |
|---|---|
| `herramientas/f4_camara_virtual.py` | Genera la imagen que vería la RunCam desde la pose **real** del dron simulado (`SIM_STATE`: lat/lon/alt y actitud). Trazado de rayos con la calibración D-0 (distorsión incluida): pared en N = 1,30 m (lente a 1,20 m al despegar), hoja A2 con el ArUco ID 0 de 35,8 cm centrado a 1,5 m, suelo y techo a 3 m. Modo `--prueba` sin SITL y modo vista previa |
| `herramientas/f4_aud05_sitl.py` | Ejecuta **AUD-05 sin modificar**: comprueba que el destino es un SITL (`SIM_SPEEDUP`), sustituye `cv2.VideoCapture` por la cámara virtual y define, solo en su proceso, las confirmaciones `AUD05_*` y la geometría de la escena (rumbo de la pared 180°, offset de cámara 0,10 m, origen del EKF a 1,30 m de la pared) |
| `herramientas/f4_sitl_vision.parm` | SITL con visión externa: `VISO_TYPE=1`, `EK3_SRC1_POSXY/VELXY/VELZ=6`, `POSZ=1`, `YAW=1` (brújula para empezar); modos en CH5 como la placa (`FLTMODE1=0`, `FLTMODE4=2`, `FLTMODE6=4`); `ARMING_CHECK=786430` |
| `herramientas/f4_mando_usb.py` | La FS-i6X por USB como emisora del SITL: lee el mando con la API de joystick de Windows (winmm) y envía RC1–RC5 con `RC_CHANNELS_OVERRIDE` (sysid 255 = `SYSID_MYGCS`) por el puerto 5765. Asistente de asignación de ejes al arrancar; solo admite un SITL (`SIM_SPEEDUP`). Sustituye al Joystick de Mission Planner 1.3.83, que no guardaba la asignación de ejes ni hacía llegar los canales al SITL [SITL] |
| `herramientas/f3_sitl_wsl.sh` | Acepta archivos de parámetros adicionales; abre el puerto 5765 (`--serial5 tcp:5`, `SERIAL5_PROTOCOL 2` en `f4_sitl_vision.parm`) |
| `.gitignore` | `registro_failsafe_dryrun.txt`, el registro que AUD-05 escribe junto a su archivo |

### Comprobaciones [SINT] y [SITL]
- **Geometría del render** (`--prueba`, sin SITL): `percepcion.py` mide en las imágenes virtuales z = 120,4 / 80,2 / 99,9 / 100,1 cm para 120 / 80 / 100 / 100 cm reales, x = −20,1 cm para el dron 20 cm a la derecha, y no ve el marcador desde el suelo. MRE 0,10–0,16 px. 5/5.
- **Límite del modelo de calibración:** con k1 = −0,33, r·(1 + k1r² + k2r⁴ + k3r⁶) tiene un máximo y la distorsión **no tiene inversa en el 21 % exterior** de la imagen (> 58° del eje). Allí el rayo se **extrapola** de forma continua (solo estético, para que la imagen ocupe todo el encuadre). El marcador cae siempre en la zona válida. Coste: 23 ms por fotograma.
- **Integración** (SITL 4.5.7, dron posado, desarmado, sin ventanas): AUD-05 se conecta al SITL por 5762, carga la calibración D-0, recibe la imagen virtual, informa `ARUCO_NO_DETECTADO` (marcador no visible desde el suelo) y `Disp: VEHICULO_NO_ARMADO`, y no envía ninguna orden. **150 ciclos a 29,5 ciclos/s**, sin errores. Un `IndexError` en un primer intento era de mi script de prueba (`sys.argv`), no de AUD-05.

### Hallazgo para el montaje real [COD] + [SITL]
Con `VISO_TYPE=1` y el marcador no visible desde el suelo, el SITL avisó `PreArm: VisOdom: not healthy` y `PreArm: Need Position Estimate`. En la fuente de 4.5.7:
- `Need Position Estimate` solo se exige si el modo requiere posición (`mode_requires_gps`, como GUIDED). **Despegar en Stabilize o AltHold no lo necesita.**
- `VisOdom: not healthy` (`AP_Arming::visodom_checks`) bloquea el armado en cualquier modo mientras no llegan datos de visión, pero **depende solo del bit 18 de `ARMING_CHECK`**.
- [PROP] para la Fase 5: en la placa, en lugar de `ARMING_CHECK=0` (todas las comprobaciones desactivadas, R-34), usar **`786430`** (todas salvo la de visión). Así se puede armar sin ver el marcador y se recuperan las demás comprobaciones. Implica recuperar también las de batería y radio, que hoy están anuladas.

### Intento 1 (03/12/2026, 18:42–18:46) [SITL]: sin aproximación
Grabación de la autora (`PRUEBAS CON CLAUDE!/Fase 4 - 4.1 - Grabación 2026-12-03 184744.mp4`, privada) y salidas de las ventanas:
- El mando llega al SITL (RC1–RC5 y los modos STABILIZE/ALT_HOLD con el SWC). **No armaba con los sticks:** por USB la FS-i6X no llega a los extremos de Windows (gas abajo = 0,15 del rango) y el SITL recibía RC3 = 1150 con el gas abajo, y la guiñada no alcanzaba el umbral de armado. Se armó desde Mission Planner. **Corregido:** el asistente de `f4_mando_usb.py` mide también el rango de cada eje.
- En ALT_HOLD el dron subió hasta ~3,8 m, giró hasta ~65° de rumbo y avanzó ~5 m al norte. El marcador se vio un instante al pasar por 1,5 m y después quedó fuera del encuadre (por encima del techo virtual de 3 m y atravesando la pared, que el SITL no tiene como obstáculo). AUD-05 se quedó en `BUSQUEDA` / `ARUCO_NO_DETECTADO` y **no envió ninguna orden** (`Disp: MODO_NO_GUIDED`; cierre: «No se envió orden cero»). Comportamiento correcto.
- Sin visión, el EKF no tiene posición horizontal (`Bad Vision Position`): en ALT_HOLD nada mantiene la posición y el dron deriva con lo que haga la autora con los sticks, igual que el real antes de ver el marcador. Para el siguiente intento: subir despacio mirando la altura que ahora imprime `f4_mando_usb.py` y no tocar la guiñada.

### Intento 2 (03/12/2026, 19:03–19:09) [SITL]: primer CONTROL_ACTIVO en lazo cerrado
Grabación (misma ruta; sustituye a la del intento 1) y `registro_failsafe_dryrun.txt` (sesión 19:07:24):
- Armado en ALT_HOLD y ascenso a ~1,7 m. AUD-05: `VALIDANDO 10/10` con Z ≈ 150 cm y publicación de la pose (`POSE_Y_VELOCIDAD_PUBLICADAS`).
- SWC a GUIDED (t = 79,0 s): nueva validación y, con 10 poses publicadas, **`CONTROL_ACTIVO`** (t = 80,4 s). Orden +0,30 m/s y **Z de 131 a 83 cm en 2,4 s**; la orden baja a +0,25 m/s cerca del objetivo (rampa P).
- t = 82,9 s: **`RECHAZO_ANGULO`** (D-5, 25° → 36,5°). D-1 mantiene orden 0 durante el hueco y a los 0,56 s enclava `EMERGENCIA` (`PERDIDA_VISION_EN_CONTROL`). La autora pasa a ALT_HOLD (`INTERVENCION_PILOTO`). Después el HUD muestra `Error velocity variance` y `FAILSAFE` (por confirmar: failsafe del EKF, `FS_EKF_ACTION 1`).
- Ya hubo un `RECHAZO_ANGULO` (25,4°) en ALT_HOLD a los 0,3 s de empezar la publicación. La caída de Z_Cand de 148 a 131 cm en ese intervalo es coherente con un giro (148·cos 25° = 134), no con un avance.
- [SINT] **La transformación de AUD-05 es correcta:** con la cámara virtual en poses conocidas, `calcular_pose_externa_ned` devuelve la posición con error ≤ 3,5 cm y una guiñada de 10° como 11,5°. [COD] Con `EK3_SRC1_YAW=1`, ArduPilot no usa la guiñada de la visión (`AP_VisualOdom_MAV` la entrega, pero la fuente de guiñada es la brújula).
- **Causa del giro sin determinar:** guiñada del stick izquierdo al dar gas, guiñada automática de GUIDED o efecto de la fusión en el EKF. Falta evidencia: el log del SITL estaba en `/tmp` de WSL y se perdió. **Cambios para el intento 3:** el lanzador guarda el SITL en `~/sitl_f3` (logs `.BIN` persistentes); `f4_mando_usb.py` registra sticks, modo, altura, rumbo y actitud a 25 Hz en `resultados/fase4/` y aplica una zona muerta de ±60 µs a la guiñada; la línea de estado empieza por altura y rumbo (antes se cortaba en ventanas estrechas).

### Intento 3 (03/12/2026, 21:51–21:55) [SITL]: sin GUIDED
Grabación `Fase 4 - 4.1 - 3 intento …mp4`, `resultados/fase4/mando_20261203_215114.csv` (primer registro del mando) y log del SITL en `~/sitl_f3/logs/00000001.BIN`:
- Armado en ALT_HOLD a t = 69 s. En ALT_HOLD el dron no despega hasta que el gas supera la zona muerta (`THR_DZ` 100 → RC3 > 1600). La autora subió el gas despacio durante 40 s y despegó a t ≈ 113 s con RC3 = 1620.
- **Durante el vuelo (t = 112–137 s) hubo entrada de guiñada en el 51 % de las muestras (311/611), 105 de ellas con el stick a fondo**, y gas de 1000 a 1887. Rumbo de 0° a 30°, 145°, 211° y 296°; altura hasta 3,0 m. RC1 y RC2 no se tocaron. La desviación es de pilotaje: gas y guiñada comparten el stick izquierdo y sin ver el dron se corrige girando.
- AUD-05 vio el marcador dos veces de paso (`VALIDANDO 1/10`, rechazos por ángulo y un `PERDIDA_VIDEO` con el marcador pasando rápido) y no hubo GUIDED. Sin órdenes.
- **Cambio:** `f4_mando_usb.py --solo-gas`: con el dron armado envía 1500 en RC1, RC2 y RC4, y solo cuentan el gas y el SWC (armar con el stick sigue funcionando porque el dron aún está desarmado; al posarse se desarma solo, `DISARM_DELAY` 10 s). Para esta prueba no hacen falta giros ni desplazamientos.

### Intento 4 (03/12/2026, 22:12–22:14) [SITL]: deriva hacia la pared con `--solo-gas`
`resultados/fase4/mando_20261203_221212.csv` y `~/sitl_f3/logs/00000002.BIN` (pose real `SIM`):
- El rumbo se mantuvo en 0,5–1,6° (sin guiñada del piloto) y RC1 y RC2 en 1500.
- **La pose real muestra el dron inclinado de forma constante (alabeo −0,8° y cabeceo −0,8°) durante todo el vuelo**, que avanzó ~0,7 m/s hacia el norte y el oeste: atravesó la pared (N = 1,3 m) en ~2 s y recorrió 9 m en 25 s.
- **Causa: error de inclinación del EKF sin ayuda horizontal.** Antes de despegar, con el dron armado en el suelo 27 s (gas subido despacio hasta superar 1600), la actitud estimada pasó de 0,09° a 0,65° en alabeo y cabeceo (~0,02°/s), mientras la real era 0°. Al despegar, ALT_HOLD nivela la actitud **estimada**, de modo que la real queda inclinada ~0,8° y el dron acelera. Sin GPS ni visión, nada corrige ese error hasta que llega la visión. [PROP] Es esperable también en el dron real antes de ver el marcador: despegar sin esperar tras armar y corregir la deriva con el stick derecho (en el banco 4.3 se mide la deriva del EKF de la placa armada y sin hélices).
- Gas hasta 2000: 5,7 m de altura y dos impactos contra el suelo a 2,2–2,4 m/s (`SIM Hit ground`). Tras el impacto la altura estimada quedó negativa (−0,3 a −1,4 m), lo que explica la «Alt» negativa de la ventana 3.
- **Cambios:** con `--solo-gas` y el dron armado, el gas se limita a 1300–1700 (ascenso y descenso máximos ~0,6 m/s). Instrucción: despegar inmediatamente después de armar.

### Intento 5 (03/12/2026, 22:24–22:30; grabación «6 intento») [SITL]: despegue inmediato y gas limitado
`mando_20261203_222737.csv`, `~/sitl_f3/logs/00000004.BIN` y `registro_failsafe_dryrun.txt` (sesión 22:27:56):
- Despegue 2 s después de armar: la inclinación real baja a −0,2/−0,3° (antes −0,8°). Ascenso a 0,6 m/s con el gas limitado a 1700, pero con un sobrepaso hasta 2,5 m (gas a la mitad a 2,4 m); después, 1,66 m estables.
- **AUD-05 llegó a `VALIDANDO 10/10` durante 2,5 s** al pasar por la altura del marcador (Z de 121 a 104 cm). Lo perdió al subir de más y, ya a 1,66 m, el dron había derivado 0,5–1 m al norte y al oeste (deriva ~0,25 m/s): el marcador quedó fuera del encuadre o por encima de 25°.
- Al ver el marcador de paso, el EKF empezó a usar la visión («EKF3 IMU0 is using external nav data») y luego la perdió («EKF variance», cambio de carril, «stopped aiding»). GUIDED se rechazó («requires position»).
- Con el gas limitado a 1300 en el suelo, el dron **no se desarmaba solo** (ArduCopter exige el gas a cero).
- **Conclusión:** sin ayuda horizontal, el dron simulado no se queda en el punto de enganche el tiempo suficiente sin pilotaje con el stick derecho. **Cambios (solo SITL):** juego de fuentes 3 = GPS del SITL, seleccionado con el SWD (`RC6_OPTION 90`; `EK3_SRC3_*` GPS; `EK3_SRC_OPTIONS 0`, para que el juego de visión no fusione la velocidad del GPS). Se despega y sube con GPS y se pasa a visión (juego 1, el que AUD-05 exige) antes de GUIDED: es la transición GPS → visión prevista por ArduPilot, y aquí además una prueba de esa transición. `f4_mando_usb.py` envía RC6 desde el SWD, muestra «EKF GPS» o «EKF VISION» y permite el gas mínimo en el suelo (`EXTENDED_SYS_STATE`).

### Intento 7 (04/12/2026, 10:53–10:56; grabación «7 intento») [SITL]: GPS activo, pero ALT_HOLD no mantiene la posición
`mando_20261204_105358.csv` y `~/sitl_f3/logs/00000008.BIN`:
- **El EKF usaba el GPS (juego 3):** su posición sigue a la real con un error de ~2 cm durante todo el vuelo. Aun así, el dron derivó 3 m hacia el noroeste a ~0,12 m/s, con una inclinación real de −0,2° en alabeo y cabeceo. **ALT_HOLD solo controla la altura, no la posición**, aunque la posición sea conocida.
- Gas: la autora pasó de 1700 a la zona de mantener empezando a 1,6 m y bajando despacio; volvió a la zona de mantener (< 1600) a 2,0 m y se quedó a 2,1 m.
- AUD-05 no llegó a validar (el dron estuvo por encima del marcador). La autora pasó a GUIDED y a visión con el marcador fuera del encuadre: sin órdenes de AUD-05.
- [SITL] Comprobado en un SITL aparte, sin armar: la confirmación «RC6: EKFPosSource HIGH/LOW» llega por el puerto 5765. El log `.BIN` empieza al armar (`LOG_DISARMED` 0), así que no recoge el cambio hecho antes.
- **Cambios (solo SITL):** SWC arriba = **LOITER** (`FLTMODE1 5`, mantiene la posición con GPS); en la placa sigue Stabilize. `f4_mando_usb.py --solo-gas`: gas en tres zonas (sube a 0,3 m/s, mantiene, baja a 0,3 m/s) y la fuente del EKF confirmada por el mensaje del SITL, no por la posición del SWD.
- El SITL no simula obstáculos: la pared de la cámara virtual no detiene al dron. Con LOITER no debería llegar a ella antes de GUIDED, y en GUIDED AUD-05 frena en 80 cm.

**Hallazgo [COD] (ArduCopter 4.5.7, `mode_guided.cpp`, `use_pilot_yaw`):** en GUIDED el stick de guiñada del piloto **sigue girando el dron** salvo que `GUID_OPTIONS` tenga el bit 2 («Ignore pilot yaw», valor 4). Los sticks de alabeo y cabeceo no actúan en GUIDED. Un toque de guiñada durante la aproximación saca el marcador del límite de 25° (D-5) y acaba en EMERGENCIA, como en el intento 2 (causa compatible, no confirmada). [PROP] Para la Fase 5: `GUID_OPTIONS = 4` en la placa, y probarlo antes en el SITL.

### Intento 8 (04/12/2026, 11:17–11:21) [SITL]: en ALT_HOLD, deriva y ascenso a 13 m
`mando_20261204_111732.csv` y `00000009.BIN`. La autora armó en ALT_HOLD (SWC al medio), sin probar LOITER, que una IA le había desaconsejado meses antes para la placa (interior, sin GPS; correcto allí). El dron derivó hacia la pared (121 → 86 cm en ~5 s) sin entrar en control. Después el gas quedó ~40 s en la zona de subir (~13 m). Al pasar a GUIDED y a visión sin marcador a la vista, el SITL disparó el failsafe del EKF («EKF variance») y cambió a LAND: la protección actuó.

### Intento 9 (04/12/2026, 12:30–12:33; grabación «9 intento») [SITL]: primer vuelo completo en lazo cerrado, con oscilación
`mando_20261204_122958.csv`, `00000010.BIN` y sesión 12:30:29 del registro.
- **Despegue y espera en LOITER con GPS:** sin problemas. Armó en LOITER y se quedó a 1,53 ± 0,01 m; la distancia al marcador osciló entre 119 y 123 cm durante ~30 s, sin deriva. Validación 10/10 continua (MRE 0,0–0,4 px).
- **Secuencia correcta:** SWD a visión (EKF VISION), 1,5 s después GUIDED. AUD-05 entra en CONTROL_ACTIVO (+0,30 m/s) y publica pose y velocidad. Al volver la autora a LOITER: EMERGENCIA con causa `SALIDA_DE_GUIDED_A_LOITER`, como está diseñado. Después, GPS, aterrizaje y desarme automático.
- **Hallazgo [SITL]: ciclo límite alrededor de 80 cm.** La distancia medida (`Z_Cand`) recorrió 122 → **54** → 115 → **54** → 108 cm en ~11 s (periodo ~5,5 s); el mínimo quedó 26 cm por dentro del objetivo. La estimación filtrada (`Z_Est`), con la que se calcula la orden, va **~0,7 s y hasta 20–25 cm por detrás** de la medida. Además, `Vz_K` no pasa de −15 cm/s cuando el dron se mueve a ~30 cm/s. Cuando `Z_Est` llega a 80 cm, el dron ya está en ~57 cm. Causa probable [COD]: el `FiltroKalmanCinematico` de `percepcion.py` tiene un ruido de proceso de velocidad muy bajo (`var_vel=0.05`) frente al de la medida (`var_medida=8.0`): confía en el modelo de velocidad constante y sigue con retraso los cambios. El filtro es el mismo en el dron real.
- **Los interruptores no fueron la causa [CALC].** Se pasó el `Z_Cand` registrado por el filtro de `percepcion.py` (con `var_vel=0.05`) y salió el mismo `Z_Est` que en el registro: error medio 0,04 cm y máximo 0,16 cm. El retraso lo produce solo el filtro, a partir de la medida. Durante GUIDED la autora no tocó el SWC ni el SWD (11 s). El SWD pasó a visión 1,7 s antes de GUIDED (se indicaban 3 s), pero la medida de la cámara virtual no depende del EKF.
- **Por qué con 0.05 [CALC].** Tras ~30 s quieto, la varianza de la velocidad del filtro queda casi a cero, así que tarda en creer que el dron se mueve: `Vz_K` −15 cm/s frente a ~30 cm/s reales. Simulación simplificada: dron que sigue la orden de velocidad con un retardo de primer orden τ, 30 s quieto y P de AUD-05.
  - Con 0.05: mínimo de 60–65 cm y oscilación mantenida con τ = 0,6 s.
  - Con 20: mínimo de 77–79 cm y estable en 80 ± 0,2 cm.
- **Comprobación offline [CALC] sobre los 20 vídeos de Fase 2** (script en la carpeta temporal, sin modificar `procesar_offline.py`):
  - desviación típica de `Z_Est` en los vídeos estáticos: 0,006–0,018 cm con 0.05 y 0,008–0,031 cm con 20;
  - diferencia máxima entre medida y estimación: igual o menor con 20.
- **Cambio aplicado (autorizado por la autora, 04/12/2026):** en `percepcion.py`, `FiltroKalmanCinematico`, `var_vel` pasa de 0.05 a **20.0**, con el motivo en el docstring. `test_percepcion.py`: 109/109. `AUD-05 --test`: 49/49. Pendiente de confirmar en el SITL (intento 10): parada en ~80 cm sin oscilación.
- Alternativa descartada por ahora: bajar `Kp_z` o la velocidad máxima reduce el sobrepaso, pero no el retraso.

### Intento 10 (04/12/2026, 13:25–13:28; grabación «10 intento») [SITL]: el filtro sigue la medida; D-5 corta a 80 cm por la altura
`mando_20261204_132523.csv`, `00000012.BIN` y sesión 13:25:37 del registro. Primer vuelo con `var_vel=20`.
- **Filtro corregido [SITL]:** durante la aproximación (112 → 80 cm), `Z_Est` va a 0,5–2 cm de `Z_Cand`; con 0.05 eran hasta 29 cm. La orden se reduce a medida que se acerca (+0,21 m/s a 95 cm, +0,02 m/s a 80 cm), sin pasarse.
- **Ejecución distinta a la prevista:**
  - El SWC quedó en el medio, así que armó y subió en **ALT_HOLD**, no en LOITER. Durante el ascenso derivó hacia la pared (115 → 95 cm).
  - El gas siguió en la zona de subir hasta después de GUIDED: el dron quedó a **1,9 m**, 0,4 m por encima del centro del ArUco (1,5 m).
  - El SWD pasó a visión a 1,25 m, en pleno ascenso.
- **Corte por D-5 [SITL], correcto según el diseño.** A 80,2 cm, con 0,4 m de desnivel, el ángulo con el marcador llegó a 25,5–26,6° (calculado: atan(0,4/0,8) = 26,6°). Ese ángulo supera el límite de 25°: `RECHAZO_ANGULO` y `ARUCO_NO_DETECTADO`. A los 0,5 s, EMERGENCIA con causa `PERDIDA_VISION_EN_CONTROL` y orden 0 (D-1). La autora pasó a LOITER y aterrizó con GPS.
- **Consecuencia operativa:** a 80 cm, D-5 admite como mucho tan(25°) × 0,8 ≈ **0,37 m de desnivel** entre la cámara y el centro del marcador. En el SITL y en el dron real, la altura al entrar en GUIDED debe ser 1,4–1,6 m. GUIDED no corrige la altura: AUD-05 solo ordena velocidad longitudinal.

### Intento 11 (04/12/2026, 13:38–13:41; grabación «11 intento») [SITL]: aproximación en lazo cerrado conseguida
`mando_20261204_133824.csv`, `00000013.BIN` y sesión 13:38:47 del registro. Con `var_vel=20`.
- **Ejecución según el procedimiento:** armado y ascenso en LOITER con GPS, espera a 1,55–1,67 m con el gas en el centro y VALIDANDO 10/10. Después SWD a visión, GUIDED 2 s más tarde y unos 6 s en GUIDED. Durante GUIDED, la altura se mantuvo entre 1,64 y 1,67 m (desnivel con el marcador ≤ 0,17 m; D-5 no actuó).
- **Resultado [SITL]:** 123 → 82 cm en ~1,6 s; mínimo **73,7 cm** (sobrepaso de 6 cm), vuelta a 86 cm y otra vez 75 cm. En 6 s parecía amortiguarse; la repetición de 15 s (siguiente apartado) muestra que la oscilación se mantiene. `Z_Est` va a ≤ 4 cm de `Z_Cand`. En el intento 9, con `var_vel=0.05`, el mínimo fue 54 cm y la oscilación se mantenía.
- **Salida de GUIDED:** el SWC pasó por la posición media (ALT_HOLD). AUD-05 lo trata como intervención del piloto: CONTROL_ACTIVO → VALIDACION, sin enclavamiento y sin órdenes. En el intento 9 se vio el paso directo GUIDED → LOITER, y LOITER no está en la lista de modos de piloto: EMERGENCIA `SALIDA_DE_GUIDED_A_LOITER`. En los dos casos AUD-05 deja de ordenar. La diferencia solo afecta al SITL: en la placa la posición alta del SWC es Stabilize.
- **Pendiente (opcional):** mantener GUIDED unos 20 s para medir el error en régimen permanente; en este vuelo fueron 6 s. El sobrepaso que queda (6 cm) se debe a la respuesta del vehículo con un control solo proporcional (`Kp_z=0.015`, límite 0,30 m/s); no hace falta cambiarlo para 4.1.

### Intento 11b (04/12/2026, 13:53–13:57; grabación «11 intento con 20s») [SITL]: oscilación mantenida de ±8 cm alrededor de 80 cm
`mando_20261204_135326.csv`, `00000015.BIN` y sesión 13:54:08 del registro. Mismo procedimiento que el intento 11, con 15 s en CONTROL_ACTIVO. Salida de GUIDED directamente a LOITER: EMERGENCIA `SALIDA_DE_GUIDED_A_LOITER`, como en el intento 9.
- **Resultado [SITL]:** 121,5 → 78,6 cm en ~2 s; mínimo **70,3 cm**. Tras los primeros 8 s, la distancia oscila entre **72 y 88 cm**: media 79,1 cm, desviación típica 4,5 cm, periodo ~3,5–4 s. La amplitud no disminuye. Sin huecos de visión. `Z_Est` se separa de `Z_Cand` 2,2 cm de media (6,6 cm como máximo). AUD-05 funciona a ~15 Hz.
- **Causa [CALC]:** desde que AUD-05 da la orden hasta que el dron se mueve pasan unos **0,7 s** (correlación entre la orden y la velocidad derivada de `Z_Cand`). Ese retardo incluye la respuesta de velocidad de GUIDED en ArduCopter, la cámara virtual y el ciclo de AUD-05. Con un control solo proporcional y `Kp_z=0.015` (1,5 s⁻¹), el margen de fase es pequeño. Simulación (retardo de 0,45 s más un primer orden de 0,25 s), que reproduce el régimen observado:

  | `Kp_z` | Punto más cercano | Régimen |
  |---|---|---|
  | 0.015 | 68,6 cm | 74,8–84,9 cm |
  | 0.010 | 72,6 cm | 80 ± 0,2 cm |
  | **0.008** | 75,6 cm | 80 ± 0,2 cm |
  | 0.006 | 79,9 cm | 80 ± 0,1 cm |

- **[PROP]** Pendiente de aprobación expresa (cambio en AUD-05): `Kp_z` de 0.015 a **0.008**, verificarlo con un vuelo SITL igual que este y con `--test`. El retardo del dron real es desconocido: hay que medirlo antes de dar `Kp_z` por bueno para la placa (Fase 5).
- **Cambio aplicado (autorizado por la autora, 04/12/2026):** en AUD-05, `Kp_z` pasa de 0.015 a **0.008**, con el motivo en un comentario. La prueba F1-DIST se ajusta a la nueva banda sin saturar (42,5–117,5 cm): 0,16 m/s a 100 cm y −0,12 m/s a 65 cm. `AUD-05 --test`: 49/49. `test_percepcion.py`: 109/109. Las auditorías 00 y 01 citan 0,015 como estado de entonces; el valor vigente es este. Pendiente: vuelo SITL de 20 s en GUIDED (intento 12).

### Intento 12 (04/12/2026, 14:16–14:20; grabación «11 intento con 25s») [SITL]: `Kp_z=0.008`, 29 s en GUIDED
- **Primer arranque abortado (sesión 14:16:07, `mando_20261204_141547.csv`).** A los 2,5 s de arrancar, en BUSQUEDA y con el dron en tierra, AUD-05 detectó una pausa de su ciclo de 0,81 s, por encima del máximo de 0,5 s. Pasó a EMERGENCIA con causa `PAUSA_CICLO_EXCESIVA` y quedó enclavado. La causa probable es Windows al abrir o mover la ventana de OpenCV. Esa protección está así diseñada: AUD-05 no admite recuperación sin reiniciar el proceso. La autora reinició todo.
  - [PROP] Valorar si este vigilante debe activarse solo a partir de la primera medida válida. Fuera de CONTROL_ACTIVO no hay órdenes que proteger, pero el enclavamiento obliga a reiniciar. No se cambia sin aprobación.
- **Vuelo (sesión 14:18:46, `mando_20261204_141827.csv`, `00000017.BIN`).** Mismo procedimiento que el intento 11.
  - **Aproximación [SITL]:** 122 → 84 cm en 2 s. En 29 s de CONTROL_ACTIVO, a partir de los 10 s: **media de 80,0 cm, desviación típica de 2,2 cm, rango de 76,5 a 82,6 cm**. Queda una oscilación pequeña de ±3 cm (periodo ~4 s) que no crece. Con `Kp_z=0.015` (intento 11b) el rango era 72–88 cm y la desviación típica 4,5 cm. **No hay sobrepaso inicial importante:** el mínimo fue 76,5 cm y ocurrió en el régimen, no en la llegada.
  - **Altura en GUIDED:** de 1,65 a 1,81 m, como mucho 0,31 m por encima del marcador. Por debajo de los 0,37 m que admite D-5 a 80 cm, pero con poco margen. GUIDED no controla la altura respecto al marcador.
  - **Salida:** directamente a LOITER, con EMERGENCIA `SALIDA_DE_GUIDED_A_LOITER`. Tras pasar el SWD a GPS, el dron se acercó unos 7 cm (82 → 75 cm), probablemente por el cambio de fuente del EKF. Después aterrizó.
- **Conclusión 4.1 (solo gas) [SITL]:** el lazo completo funciona y se mantiene en 80 ± 3 cm. Intervienen el mando real, el firmware 4.5.7, la cámara virtual, `percepcion.py`, AUD-05, la publicación de visión al EKF y GUIDED. Pendiente: la prueba realista sin `--solo-gas`, en ALT_HOLD y solo con visión (4.1c).

### Intento 4.1c-1 (04/12/2026, 14:41–14:47; grabación «4.1c») [SITL]: deriva a la izquierda, sin corrección posible
`mando_20261204_144127.csv` y `mando_20261204_144524.csv`, sesión 14:45:42 del registro.
- **Causa 1, procedimiento:** la herramienta del mando se arrancó **con `--solo-gas`**. RC1 y RC2 estuvieron a 1500 en todas las muestras y el gas en tres zonas (1350/1500/1650), así que el stick derecho no actuaba. Cambio en `f4_mando_usb.py`: la línea de estado muestra «SOLO GAS» o «4 EJES».
- **Causa 2, deriva del EKF en tierra [SITL]:** armado en ALT_HOLD con fuente de visión y sin marcador; el EKF no recibe ninguna ayuda horizontal. Durante ~23 s armado en tierra, su estimación de alabeo y cabeceo derivó de 0,10° a 0,53°, unos 0,02°/s, como en los intentos 4–7. Al despegar, el control corrige ese error inclinando de verdad el dron −0,5°, y el dron deriva. Es el mismo mecanismo ya descrito. Mitigación: despegar en cuanto se arma.
- AUD-05 llegó a ver el marcador 33 veces sin completar la validación, porque el dron derivó a ~0,86 m de altura. Sin GUIDED, sin órdenes.

### Intento 4.1c-2 (04/12/2026, 14:58–15:01; grabación «4.1c - 2intento») [SITL]: el dron gira ~47° al despegar
`mando_20261204_145823.csv` y `mando_20261204_145948.csv`, ya con «4 EJES».
- **Observado [SITL], igual en los dos arranques:** al despegar, el rumbo pasa de 0,5° a **47–53° en ~1 s**, sin ninguna orden de guiñada en ese momento. Después de armar (stick izquierdo abajo y a la derecha), RC4 se quedó en **1567–1624 µs durante 5–6 s** con el dron en tierra. El stick no volvió a 1500; probablemente por el recentrado mecánico o por el dedo. Ese valor supera la zona muerta de la herramienta (±60 µs) y la de la placa (`RC4_DZ`=20). Al despegar, el control ejecutó de golpe el giro acumulado. Con la cámara 47° fuera del eje, el marcador desaparece. Además, el stick derecho mueve el dron en ejes del dron, no de la pared. Esa es la «desviación» que vio la autora.
- **Riesgo para el dron real:** la placa tiene `RC4_DZ`=20, así que una guiñada residual de ~70 µs también se aplicaría. [PROP] Antes del primer vuelo (Fase 5), comprobar en Mission Planner (Radio Calibration) cuánto marca RC4 después del gesto de armado. Si queda fuera de 1500 ± 20, recentrar el stick antes de dar gas o subir `RC4_DZ`. Se registra; no se cambia nada en la placa.
- **Procedimiento SITL:** después de ARMADO, comprobar que el 4.º valor de «RC» de la ventana 3 es **1500** antes de dar gas. Si no lo es, un toque corto del stick izquierdo hacia la izquierda.

### Intento 4.1c-3 (04/12/2026, 16:17–16:25; grabación «4.1c - 3 intento») [SITL]: la guiñada se acumula en tierra y no se deshace
Tres arranques: `mando_20261204_161720.csv`, `…162118.csv` y `…162344.csv`; logs `00000024`–`00000026.BIN`.
- **Observado [SITL], arranque 3 (`00000026.BIN`):** mientras se subía el gas en tierra (RC3 1200–1420), RC4 tocó 1562–1601 durante ~5 s. Después se quedó en 1500 durante ~15 s. Aun así, el rumbo deseado (`ATT.DesYaw`) ya era **17,0°** en tierra, con el rumbo real en 1°. Al despegar, el simulador (`SIM.Yaw`) giró de 0,3° a **~17–20°** en 0,6 s y se quedó en ~16°. Con el gas a cero no se acumula nada: en el arranque 2 (`00000025.BIN`), DesYaw = rumbo = 0,5° hasta el despegue y no hubo salto.
- **Corrección del 4.1c-2:** volver RC4 a 1500 **no** deshace el giro ya acumulado, así que la comprobación propuesta allí no basta. En SITL, si el rumbo no está cerca de 0° tras despegar, se corrige en vuelo con el stick izquierdo. La [PROP] de Fase 5 (RC4 después de armar, `RC4_DZ`) se mantiene.
- **Altura:** en los arranques 2 y 3, RC3 se quedó en 1648–1660 µs y el dron subió sin parar hasta 3,4–3,8 m. Con RC3 = 1597 mantuvo la altura (0,32 m durante 3 s). El marcador está a 1,5 m y D-5 lo rechaza por encima de ~1,87 m.
- **Arranque 2:** sin salto de rumbo al despegar. El giro a ~337° vino de RC4 = 1299–1416 durante ~0,4 s (stick izquierdo hacia la izquierda) y de un alabeo a fondo a la izquierda (RC1 = 1000–1076, −27°).

### Intento 4.1c-4 (04/12/2026, 16:51–16:53; grabación «4.1c - 4 intento») [SITL]: sin salto de rumbo, pero deriva en ALT_HOLD sin ayuda horizontal
`mando_20261204_165105.csv` y `00000033.BIN`.
- **Despegue correcto:** RC4 se mantuvo en 1500 y el rumbo deseado coincidió con el real (0,7°). No hubo salto.
- **Deriva [SITL]:** desde el despegue, sin tocar el stick derecho (RC1 = RC2 = 1500), el dron real (`SIM`) se desplazó a ~0,2 m/s hacia el noroeste, es decir, a la izquierda y hacia la pared: ~1,7 m al norte y ~1,7 m al oeste en ~10 s.
  - Causa: la estimación de actitud del EKF estaba desviada. El EKF daba 0° de alabeo y el controlador lo mantenía, mientras el alabeo real era de −0,4 a −1,0°. Es la deriva de inclinación del EKF sin ayuda horizontal (EKF VISION sin marcador) ya vista en los intentos 6 y 4.1c-1.
  - La visión se usó de 110,8 a 127,9 s («stopped aiding»), con el rumbo ya girado por la piloto a ~52° (RC4 1579–1725 a los 116 s) y a 2,1 m de altura.
- **Conclusión:** pilotar en ALT_HOLD con EKF VISION antes de ver el marcador exige correcciones continuas del alabeo que no dan tiempo a vigilar altura y rumbo. Es lo esperable también en la placa hasta que el marcador está a la vista; se medirá en el banco (4.3). Para 4.1c, el despegue y la colocación se hacen en LOITER con GPS (procedimiento del intento 11) pero con los 4 ejes: el stick derecho coloca el dron y, al soltarlo, LOITER lo mantiene.

### Intento 4.1c-5 (04/12/2026, 17:05–17:09; grabación «4.1c - 5 intento») [SITL]: lazo cerrado con 4 ejes, 25 s en GUIDED
`mando_20261204_170551.csv`, `00000034.BIN` y sesión 17:06:40 del registro. Procedimiento del intento 11 (despegue y colocación en LOITER con GPS), sin `--solo-gas`.
- **Resultado [SITL]:** VALIDANDO 10/10 en LOITER a 119–122 cm. Paso a EKF VISION y a GUIDED: CONTROL_ACTIVO durante **25,1 s** (123,5 → 148,6 s), con +0,30 m/s al principio y **80 cm alcanzados en ~2,7 s**. Desde 133 s, Z = **79,8 ± 2,2 cm** (77–83 cm, 454 muestras), en la línea de los ±3 cm del intento 12 con `Kp_z`=0.008. Salida a ALT_HOLD: CONTROL_ACTIVO → VALIDACION.
- **Salida [SITL]:** después de ALT_HOLD, el SWC pasó ~0,5 s otra vez por GUIDED y AUD-05 volvió a CONTROL_ACTIVO (+0,03 m/s). Luego, al pasar a LOITER, EMERGENCIA, que es lo previsto (`SALIDA_DE_GUIDED_A_LOITER`). Es un tropiezo del procedimiento, no un fallo.
- **Alcance:** lo que no es realista es solo la ayuda previa a GUIDED, LOITER con GPS, que en la placa no existe. El tramo evaluado sí es el de la placa: EKF solo con visión, GUIDED y órdenes de AUD-05. El pilotaje en ALT_HOLD sin ayuda horizontal (4.1c-1 y 4.1c-4) queda para el banco y el vuelo real (4.3 y Fase 5), donde la piloto ve el dron.

### Cierre de 4.1 (04/12/2026)
- **Lazo cerrado [SITL]:** AUD-05 sin modificar, con la cámara virtual y `Kp_z`=0.008, lleva el dron de ~120 a 80 cm y lo mantiene en ±3 cm. Probado con solo gas (intento 12, 29 s en GUIDED) y con los 4 ejes de la FS-i6X (4.1c-5, 25 s). La salida de GUIDED funciona como está diseñada: con ALT_HOLD vuelve a VALIDACION; con LOITER queda en EMERGENCIA.
- **Cambios aprobados durante 4.1:** `var_vel`=20 en `percepcion.py` (intento 9) y `Kp_z`=0.008 en AUD-05 (intento 11b). `--test` 49/49; `test_percepcion.py` 109/109.
- **Para el dron real [PROP]:**
  - revisar `Kp_z` con el retardo real;
  - medir la deriva de inclinación del EKF sin ayuda horizontal (4.3);
  - comprobar RC4 después de armar y la guiñada acumulada en tierra (Fase 5);
  - valorar `GUID_OPTIONS`.
- **4.1b (Gazebo):** no se hace [DEC, autora, 04/12/2026]. No cambiaría el EKF ni el controlador, que son los mismos. Solo añadiría ver el dron en 3D, y la evidencia de 4.1 ya basta.

## 4.2 Inyección de fallos en SITL (04/12/2026)

### Herramienta
`herramientas/f4_aud05_sitl.py --fallo TIPO:INICIO:DURACION` (se puede repetir). El fallo se aplica **solo a la imagen** que recibe AUD-05, nunca a MAVLink. INICIO se cuenta en segundos desde que el autopiloto entra en GUIDED; la herramienta lo lee del HEARTBEAT del puerto 5763, solo en lectura (`f4_camara_virtual.py`, `FuenteVerdad.modo`).

| Tipo | Imagen | Qué prueba |
|---|---|---|
| hueco | pared lisa sin marcador | D-1 (marcador perdido u ocluido) |
| negro | negra | D-2 por gris bajo |
| ruido | ruido gaussiano σ 60 | D-2 por diferencia (interferencia) |
| congelada | repite el último fotograma bueno | captura colgada que sigue entregando |
| cerrada | `cap.read()` = False | fallo de cámara |
| guinada | guiñada del dron +15° en el render | valor atípico de pose |

Registro: `resultados/fase4/fallos_<fecha>.csv`.

**Comprobación [SINT]** (sin SITL; dron fijo a 100 cm; plan con los 6 tipos), con la respuesta de `percepcion.py`:
- hueco: `ARUCO_NO_DETECTADO`;
- negro: `PERDIDA_VIDEO` (gris 0), más un fotograma de transición al volver;
- ruido: `PERDIDA_VIDEO` (dif 30–42 > 20);
- congelada: **medida válida, sin cambios: nada la detecta**;
- guinada: válida, z = 96,4 cm en lugar de 100,1;
- cerrada: `read False`.

En todos los casos, la medida vuelve a ser válida al fotograma siguiente o al segundo después del fallo.

**Riesgo previsto [CALC], a comprobar:** con la imagen congelada, AUD-05 sigue viendo la misma distancia y, si está lejos de 80 cm, sigue ordenando avance. Además, la pose que publica al EKF queda fija, de modo que la Pixhawk tampoco ve el movimiento. A 0,26 m/s, 1 s congelado supone ~0,26 m sin control real. Se prueba con 1 s.

### Vuelo A — D-1 con huecos de 0,3 y 0,7 s (04/12/2026, 18:09–18:12; grabación «4.2A») [SITL]
`--fallo hueco:1.5:0.3 --fallo hueco:12:0.7`. Archivos: `fallos_20261204_180952.csv`, `mando_20261204_180916.csv`, `00000035.BIN` y sesión 18:09:54 del registro. Procedimiento de 4.1c-5 (LOITER con GPS → EKF VISION → GUIDED).
- **Hueco de 0,3 s durante la aproximación (Z ≈ 101 cm, ~0,25 m/s):** AUD-05 sigue en `CONTROL_ACTIVO (HUECO …)`, con orden 0 en cada fotograma del hueco. Z_Est se extrapola de 101,5 a 93,6 cm. Al volver la imagen, la medida es 88,9 cm y el filtro se reinicia con ella (Vz_K = 0). Sigue la aproximación sin pasarse (mínimo ~77 cm) ✅.
- **Hueco de 0,7 s a 80 cm:** EMERGENCIA `PERDIDA_VISION_EN_CONTROL` con 0,531 s de edad, orden 0. Al volver la imagen **no reanuda**: 10 s en EMERGENCIA, en GUIDED quieto a 77–82 cm, hasta que la piloto pasa a ALT_HOLD → VALIDACION ✅ (D-1, como en UT-10 y F3-D1 [SINT], ahora en lazo cerrado).
- **EKF durante el hueco (pendiente de la Fase 3) [SITL]:** la posición norte del EKF difiere de la real del simulador menos de **5 cm** durante y después de los dos huecos, sin avisos del EKF. Tolera 0,5 s sin pose externa con orden 0. En el simulador no hay retardo de vídeo ni ruido de IMU de la placa: falta comprobarlo en el banco (4.3).
- **Aterrizaje:** en LOITER, gas a fondo abajo de golpe; descendió a ~2,3 m/s y el SITL avisó «Hit ground at 2.35 m/s». No afecta a la prueba. En el dron real hay que bajar el gas despacio.

### Vuelo B — D-2: imagen negra y ruido (04/12/2026, 18:20–18:25; grabación «4.2B») [SITL]
`--fallo negro:1.5:0.2 --fallo ruido:8:0.3 --fallo negro:14:1`. Tres arranques: sesiones 18:20:41, 18:22:03 y 18:23:59; `fallos_20261204_182201.csv` y `…182357.csv`; `00000036.BIN` y `00000037.BIN`.
- **Arranque válido (18:23:59):**
  - Negro 0,2 s durante la aproximación (Z ≈ 95 cm): `PERDIDA_VIDEO (gris 0)`, hueco total 0,25 s con el fotograma de transición. Sigue en CONTROL_ACTIVO ✅.
  - Ruido 0,3 s a 79 cm: `PERDIDA_VIDEO (dif 30–41 > 20)`, hueco de 0,37 s. Sigue ✅.
  - Negro 1 s: EMERGENCIA `PERDIDA_VISION_EN_CONTROL` con 0,518 s. Al volver la imagen (82 cm) no reanuda ✅.
  - D-2 detecta las dos formas de pérdida de vídeo y D-1 las trata igual que una oclusión.
- **Arranque 18:22:03, suma de dos causas [SITL]:** el rumbo era de ~15° (no ~0°). A 100 cm, D-5 ya rechazaba el marcador (`RECHAZO_ANGULO` 25,1–27,5°) cuando empezó la imagen negra. Las dos pérdidas juntas sumaron 0,517 s y dieron EMERGENCIA a los 1,6 s de GUIDED. Es correcto: D-1 cuenta el tiempo sin medida válida, sea cual sea la causa. El rumbo del procedimiento (355–5°) es necesario.
- **Mismo arranque: herramienta del mando cerrada en vuelo [SITL].** Se cerró con el dron armado a 2,6 m en ALT_HOLD.
  - Sin `RC_CHANNELS_OVERRIDE`, el SITL volvió a sus valores de RC por defecto (RC3 = 1000, RC5 = 1800 → **GUIDED**, RC6 = 1000 → visión).
  - A los 7 s saltó el failsafe de GCS. RTL falló («requires position») y pasó a LAND; después, «EKF variance».
  - AUD-05 estaba en BUSQUEDA, sin enviar órdenes.
  - Es un efecto del SITL, porque en la placa la pérdida de la radio se rige por `FS_THR`. Regla de procedimiento: **no cerrar la herramienta del mando con el dron en el aire**.

### Vuelo C — imagen congelada 1 s (04/12/2026, 18:30–18:32; grabación «4.2C») [SITL]: **riesgo confirmado**
`--fallo congelada:1:1`. Archivos: `fallos_20261204_183006.csv`, `00000038.BIN` y sesión 18:30:08 del registro.
- **Durante la congelación (Z fija en 109,3 cm, «OK, MRE 0,2 px»):** ni D-2 ni el validador lo detectan. AUD-05 sigue ordenando +0,22 m/s y **publica al EKF una pose fija**.
  - La posición del EKF se queda en ~0,18 m mientras la real avanza 0,22 → 0,42 m.
  - El dron real se acerca más rápido de lo ordenado: 97,7 → 77,7 cm en 0,6 s (~0,33 m/s).
- **Al volver la imagen:** la medida salta de 109,3 a **74,3 cm** en un fotograma, y el validador lo acepta porque admite hasta 40 cm por fotograma (`vel_max_cm_s`=1200).
  - Z_Est va por detrás (Vz_K hasta −66 cm/s) y la orden no pasa a negativa hasta que Z_Est baja de 80 cm, con el dron ya a 63 cm.
  - El EKF tarda ~1 s en recuperar los 0,25 m de error.
- **Resultado [SITL]:** la lente llegó a **34 cm de la pared** (46 cm más allá del objetivo; sin el fallo, mínimo ~77 cm). Luego rebotó hasta 109 cm y volvió a 80 cm a los ~8 s. Sin EMERGENCIA. En el dron real, el margen entre 34 cm y el contacto de las hélices depende de la geometría del F450 y está sin medir.
- **Imágenes idénticas en el vídeo real [OBS]:** en las 20 grabaciones de Fase 2 (6599 fotogramas), el 4,5 % de los fotogramas son idénticos al anterior. Es la captura, que repite fotogramas. Las rachas son de **2 como máximo**, es decir, 3 fotogramas iguales (~0,1 s). Un detector «imagen idéntica» tiene que exigir una racha más larga.
- **[PROP], necesita aprobación (`percepcion.py`, D-2):** tratar como `PERDIDA_VIDEO (congelada)` a partir de **5 fotogramas idénticos seguidos** (~0,17 s; ×2,5 sobre la racha máxima observada). Así entra en el hueco de D-1: orden 0 desde ~0,17 s y EMERGENCIA si dura 0,5 s. Con la imagen virtual sin ruido y el dron quieto podría saltar en falso en SITL; se arrancaría con `--ruido 1`.

**Cambio aplicado (aprobado por la autora, 04/12/2026):**
- `percepcion.py`: `ProcesadorVision(..., iguales_max=None)`. Con un valor N, el fotograma idéntico (diferencia media 0) número N+1 seguido es `PERDIDA_VIDEO (congelada, k fotogramas iguales)`. Va después de las comprobaciones de gris y diferencia de D-2 y antes de detectar. **Desactivado por defecto**, porque las pruebas sintéticas repiten la misma imagen (con él activo fallaban 39 de `test_percepcion.py` y 24 de `--test`).
- AUD-05 (una línea, aprobación expresa): `ProcesadorVision(calibracion, LADO_REAL_CM, ID_ARUCO_OBJETIVO, iguales_max=3)`. Con 3, el 5.º fotograma igual seguido (~0,17 s) cuenta como pérdida para D-1.
- `herramientas/f4_aud05_sitl.py`: `--ruido` pasa a 1,0 por defecto (como el ruido de la cámara real). Sin ruido, con el dron quieto, la imagen virtual podría repetirse exacta (comprobado: con ruido 1, 40/40 válidas con el dron quieto).
- **Pruebas:**
  - `test_percepcion.py` **117/117**, con 8 nuevas: desactivado por defecto; 4 iguales válidos y el 5.º pérdida; rachas de 3 como en el vídeo real; degrada y vuelve; parámetro inválido.
  - AUD-05 `--test` **49/49**.
  - `f4_camara_virtual.py --prueba` 5/5.
  - **Vídeos reales de Fase 2 [OBS]:** 6599 fotogramas, 0 «congelada» y la misma validez con y sin el detector.
- Pendiente: repetir el vuelo C en SITL.

### Vuelo C2 — imagen congelada con la protección (04/12/2026, 18:46–18:48; grabación «4.2C2») [SITL]
`--fallo congelada:1:1`. Archivos: `fallos_20261204_184654.csv`, `00000039.BIN` y sesión 18:46:56 del registro.
- **Protección ✅:** el 5.º fotograma igual da `PERDIDA_VIDEO (congelada, 5 fotogramas iguales)`. Desde ahí, orden 0 en todos los fotogramas, y a los 0,506 s EMERGENCIA `PERDIDA_VISION_EN_CONTROL`. Entre la congelación y la detección (4 fotogramas, ~0,15 s) AUD-05 siguió ordenando +0,26–0,30 m/s.
- **Hallazgo grave [SITL]: tras la EMERGENCIA el dron no se detuvo.**
  - La orden que recibe la Pixhawk es 0 en todo momento (`GUIP` vX = vY = 0). Aun así, el dron real (`SIM`) siguió desplazándose ~0,3 m/s hacia el norte (la pared) y el este.
  - La lente llegó a **0 cm de la pared ~3,7 s después de la EMERGENCIA** (5,4 s tras entrar en GUIDED). El SITL no tiene pared, así que siguió. La piloto salió de GUIDED a los 7,1 s; el procedimiento le pedía esperar 3 s tras la EMERGENCIA, y fue **un error del procedimiento, no suyo**.
- **Cadena observada (de los registros):**
  1. Desde la entrada en GUIDED hubo deriva lateral hacia el este, real ~0,2 m/s. La visión la medía (`VISP` PY +0,04 → +0,13 m, real +0,02 → +0,12 m), pero el núcleo **primario** del EKF (lane 1) **no la seguía**: PE ≈ −0,05 m fijo. El núcleo 0 sí la seguía (+0,22 m). El controlador de posición (`PSCE`) creía el dron quieto (VE ≈ 0).
  2. Con la deriva lateral, el marcador salió de los 25° de D-5 (`RECHAZO_ANGULO` 25,5 → 32,6°): sin medidas válidas, AUD-05 dejó de publicar visión.
  3. Sin ayuda horizontal, el EKF sigue con la deriva de inclinación (alabeo real 0,3° mayor que el estimado). «Velocidad 0» se cumple **según el EKF**, no en la realidad.
  - En el vuelo de 4.1c-5 el EKF también tardó en seguir la visión lateral: PE +0,01 m frente a −0,13 m reales en el segundo 1,6, convergiendo hacia el segundo 4. En los vuelos A y B, tras la EMERGENCIA la visión volvió a ser válida y el dron se mantuvo quieto.
- **Consecuencias:**
  - **[DEC] provisional para las pruebas:** con EMERGENCIA, la piloto sale de GUIDED **en el acto**, sin esperar.
  - **[PROP] a investigar en SITL antes de seguir con 4.2:** por qué el EKF apenas sigue la posición lateral de la visión. Hay que revisar la covarianza que publica AUD-05, `EK3_EXTNAV_NOISE` y el retardo, y qué hace la Pixhawk en GUIDED tras una EMERGENCIA sin visión. Afecta directamente a la seguridad en el dron real: la EMERGENCIA de AUD-05 solo detiene el dron mientras el EKF tenga visión.

### Investigación tras C2: por qué el dron no se detiene sin visión (04/12/2026) [SITL] + [COD]
Solo con los registros (`00000034`–`00000039.BIN`). No se ha volado ni cambiado nada.
1. **Qué recibe la Pixhawk:**
   - `VISION_POSITION_ESTIMATE` con covarianza NaN; ArduPilot aplica `VISO_POS_M_NSE`=0,2 m (`VISP.PErr`=0,2).
   - `VISION_SPEED_ESTIMATE` con la velocidad **derivada de dos poses consecutivas**, con covarianza NaN; se aplica `VISO_VEL_M_NSE`=0,1 m/s.
   - Ninguna medida se ignora (`Ign`=0). `VISO_DELAY_MS`=10.
2. **Ruido real de esa velocidad [SITL]** (4.1c-5, 6–24 s en GUIDED, dron quieto; 324 mensajes): σ = 0,08 (N), **0,13 (E)** y 0,07 m/s (D), con picos de hasta **0,74 m/s**. Está por encima del 0,1 m/s que supone la Pixhawk: el EKF se fía de ella más de la cuenta. La posición visual tiene σ 1,2–1,9 cm, como la real.
3. **Con la imagen congelada (vuelo C)**, la velocidad derivada es **exactamente 0** (`VISV` 0,0,0). La Pixhawk recibe «parado» con σ 0,1 m/s mientras el dron avanza. Por eso tampoco vio el movimiento. La protección nueva lo corta al 5.º fotograma.
4. **Divergencia de los núcleos del EKF en C2:**
   - En el segundo 0–1,2 de GUIDED, real VE +0,13 m/s, visión VY media +0,16. El núcleo 0 estimaba **+0,18**, pero el **primario (lane 1)** solo **+0,02**: no seguía la visión lateral.
   - En los otros cuatro vuelos revisados (34, 35, 37 y 38), los dos núcleos coinciden y el error lateral máximo es de 0,06–0,26 m.
   - Causa **sin identificar**. No hay avisos del EKF (`XKFS` = 0) ni medidas ignoradas.
5. **Mecanismo general, con o sin fallo inyectado:** AUD-05 controla solo la distancia a la pared. El lateral lo mantiene la Pixhawk con su estimación.
   - Una deriva lateral de ~0,37 m a 80 cm saca el marcador de los 25° de D-5.
   - Eso deja sin visión → EMERGENCIA, con orden 0 y sin publicar pose.
   - Sin ayuda horizontal, la deriva de inclinación del EKF mueve el dron a ~0,3 m/s mientras la Pixhawk cree cumplir «velocidad 0». En C2, la pared quedó a ~3,7 s.
- **Conclusión:** la EMERGENCIA de AUD-05 detiene el dron **solo mientras el EKF tiene visión válida**. Después, el único freno es la piloto (SWC). Hay que tenerlo en cuenta en el diseño de seguridad (AUDITORIA_01 §18).
- **[PROP], pendiente de decisión de la autora:**
  - **a)** Procedimiento: con EMERGENCIA, toma de mando inmediata. Medir en el banco y en la Fase 5 el tiempo de reacción frente al margen (a 0,3 m/s, 0,8 m ≈ 2,7 s hasta la pared, menos la distancia lente-hélice).
  - **b)** Ajustar `VISO_VEL_M_NSE` al ruido medido (~0,15–0,2) o no publicar la velocidad derivada. Esto exige revisar R-10 y la configuración `EK3_SRC1_VELXY/VELZ=6` que comprueba AUD-05.
  - **c)** Repetir C2 tal cual para ver si la divergencia de núcleos se reproduce. Si se reproduce, probar `EK3_IMU_MASK`=1 (un solo núcleo) en SITL, solo como diagnóstico.
- **4.2D:**
  - `cerrada` lleva a la misma EMERGENCIA inmediata (`FALLO_CAMARA`, UT-14 [SINT]) y al mismo comportamiento posterior que C2.
  - `guinada` no afecta al EKF mientras la guiñada venga de la brújula (`EK3_SRC1_YAW=1`).
  - **No se vuela D por separado.** La guiñada atípica pasa a la prueba de A-12.

**Decisión de la autora (04/12/2026) [DEC]:** orden a → c → b.
- **a)** Desde ahora, con EMERGENCIA la piloto sale de GUIDED **en el acto** (SWC al medio), sin esperar. Es una regla de procedimiento para SITL, banco y Fase 5. El tiempo de reacción se mide en 4.3 y en la Fase 5.
- **c)** Se repite C2 sin cambios (vuelo C3) para ver si los núcleos del EKF vuelven a divergir.
- **b)** Solo si C3 lo confirma.
- **4.2D no se vuela;** la guiñada atípica pasa a la prueba de A-12.

### Vuelo C3 — repetición de C2 (04/12/2026, 19:07–19:09; grabación «4.2 - Repetición C2») [SITL]
`--fallo congelada:1:1`. Archivos: `fallos_20261204_190756.csv`, `00000041.BIN` y sesión 19:07:58 del registro.
- **Protección:** igual que en C2, con EMERGENCIA a los 0,531 s.
- **Reacción de la piloto:** salió de GUIDED **~1,0 s** después de la EMERGENCIA (regla a). Pasó un instante por LOITER antes de ALT_HOLD.
- **Distancia mínima lente-pared: 57,7 cm.** En C (sin protección) fue 34 cm y en C2 (esperando 3 s), 0 cm.
  - Aun con orden 0 desde ~0,15 s, el dron avanzó ~45 cm (103 → 58 cm).
  - Los 4 fotogramas congelados aceptados publicaron velocidad visual 0. Hay que sumar el retardo de ~0,7 s del SITL.
- **Núcleos del EKF:** esta vez **no** hubo cambio de núcleo («lane switch») ni divergencia. Los dos coinciden con la posición real lateral (±0,01 m) y no hubo deriva lateral (≤ 0,05 m).
  - Ojo: la piloto pasó a GUIDED 0,5 s después del cambio a visión, no 3 s.
  - **La divergencia de C2 no se reproduce.** Según lo decidido, **b) no se aplica**. Queda registrada como observación esporádica sin causa identificada.
- **4.2E (cerrar AUD-05 o el enlace en GUIDED) no se vuela:** el resultado ya se conoce por otras vías.
  - Al cerrar, AUD-05 envía orden 0 [COD] y deja de publicar visión, que es el mismo estado que tras la EMERGENCIA de C2.
  - El failsafe de GCS no salta mientras Mission Planner o la herramienta del mando envíen heartbeat con `SYSID_MYGCS` (AUDITORIA_03 §3.8).
  - Sin ellos, se vio en el vuelo B (18:22): failsafe de GCS a los ~7 s, RTL imposible («requires position») y LAND.
  - En todos los casos la respuesta es la regla a: tomar el mando.
- **Siguiente: 4.2F (A-12).** Se usa `herramientas/f4_sitl_a12_yaw6.parm` (`EK3_SRC1_YAW 6`, encima de `f4_sitl_vision.parm`) y la prueba tiene dos partes:
  - F-a, en el suelo: ¿arma en ALT_HOLD con EKF VISION y guiñada de la visión sin el marcador a la vista, como en la placa?
  - F-b, si arma: despegue, aparición del marcador (salto de guiñada) y aproximación en GUIDED.

### 4.2F-a, primer intento (04/12/2026, 19:19–19:22; grabación «4.2F») [SITL]: no válido
Con `EK3_SRC1_YAW 6`; archivo `00000042.BIN` y captura de Messages.
- **Armó** en ALT_HOLD con EKF VISION a las 19:21:17 y se desarmó solo a los 10 s. Después, en GUIDED, «PreArm: Need Position Estimate» (esperado).
- **No es válido:** al mover el SWD abajo y arriba (paso del procedimiento), el SITL pasó por el juego 3 (GPS + brújula). A las 19:20:12 dio «EKF3 IMU0/IMU1 MAG0 initial yaw alignment complete»: la guiñada inicial la dio la brújula.
- **La placa no puede hacer eso [OBS en el .param]:** `RC6_OPTION 0` y juegos 2 y 3 vacíos. Además, en la placa `ARMING_CHECK 0`.
- **Se repite sin tocar el SWD** (juego 1 desde el arranque).

### 4.2F-a, repetición sin tocar el SWD (04/12/2026, 19:25–19:28; grabación «…192736») [SITL] + [COD]
Juego 1 desde el arranque, `EK3_SRC1_YAW 6`; `00000043.BIN` y captura de Messages.
- **No hubo ninguna alineación de guiñada** (ni «MAG0 … yaw alignment» ni de visión). Aun así, «Ready to Arm» y **armó** en ALT_HOLD (19:27:16); se desarmó solo. En el HUD: «Bad Vision Position» (sin marcador a la vista).
- **Guiñada del EKF:** empezó en 0,7° (real 0,0°) y derivó a ~0,05°/s (1,8° a los 23 s).
- **Fuente de ArduPilot 4.5.7 [COD]:**
  - Inicializa la actitud con guiñada **0** (`AP_NavEKF3_core.cpp:549`, `from_euler(roll, pitch, 0)`).
  - Con la guiñada externa, hasta el primer dato de guiñada fusiona una guiñada «ficticia» para mantener la estimación. Con el primer dato llama a `alignYawAngle`, una **reinicialización instantánea** (`AP_NavEKF3_MagFusion.cpp:356-372`).
  - El filtro puede declararse sano sin alinear la guiñada si no usa brújula ni ayuda absoluta (`AP_NavEKF3_Control.cpp:733`).
- **Consecuencia:** en el SITL el dron arranca mirando al norte (0°), así que la guiñada inicial 0 del EKF coincide **por casualidad**. En el dron real, el error inicial es el rumbo real de la pared (cualquiera entre 0 y 360°) y, al ver el marcador, habrá un **salto** de ese tamaño.
- **Siguiente, F-b:** SITL con rumbo inicial de 30° (`SITL_RUMBO=30`, nuevo en `f3_sitl_wsl.sh`, por defecto 0). Despegue en ALT_HOLD con visión, como en la placa; giro hacia la pared con el stick; observar el salto de guiñada al aparecer el marcador y la aproximación en GUIDED.

### 4.2F-b (04/12/2026, 19:54–19:56; grabación «4.2F - 2 intento») [SITL] + [COD]: no se puede volar en SITL
`SITL_RUMBO=30`, `EK3_SRC1_YAW 6`, ALT_HOLD con EKF VISION desde el arranque (como en la placa). Archivos: `00000045.BIN` y `mando_20261204_195434.csv`. Hubo un intento previo (19:39–19:41, `00000044.BIN`).
- **Deriva hacia la pared:** con los sticks de alabeo y cabeceo en el centro (RC1 = RC2 = 1500), desde el despegue el dron avanzó a ~0,3 m/s hacia la pared: lente a 122 → 3 cm en ~4,5 s, y después la atravesó (el SITL no tiene pared).
  - Inclinación real −0,6/−0,8° frente a ~0° estimada; en tierra, antes de despegar, estimada +0,4° frente a 0° real.
  - Es la deriva de inclinación del EKF sin ayuda horizontal ya vista en 6, 4.1c-1, 4.1c-4 y C2.
- **Mandos:** durante la deriva, RC4 = 1607–1714 (guiñada a la **derecha**: el rumbo real pasó de 30 a 146°) y RC3 = 1830, de modo que subió hasta 14,5 m. Después, «Mode change to GUIDED failed: requires position» (correcto) y descenso.
- **AUD-05 no validó el marcador en ningún momento** (sin transiciones en la sesión 19:55:01), así que no llegó a verse la alineación de guiñada. El error de guiñada del EKF se mantuvo en ~28–30° (inicial 0° frente a 30° reales).
- **Salto de guiñada al ver el marcador, en la fuente de ArduCopter 4.5.7 [COD]:** `Copter::check_ekf_reset()` (`ekf_check.cpp:239-248`) detecta cada reinicio de guiñada del EKF y llama a `attitude_control->inertial_frame_reset()`. El objetivo de actitud se rehace en el marco nuevo, de modo que **el dron no gira físicamente**: solo cambia el rumbo que se muestra.
- **Conclusión:**
  - En SITL no se puede despegar en ALT_HOLD sin ayuda horizontal a 1,2 m de la pared: con esta deriva hay ~4 s hasta la pared, y desde el SITL no se ve el dron para corregirlo.
  - Lo que sigue abierto se mide en el hardware (4.3): la deriva real de la Pixhawk sin ayuda y el comportamiento de la brújula en interiores junto a la pared.
  - [PROP] Fase 5: margen de despegue (más lejos de la pared o primer tramo manual) según esa medida.
- **A-12, balance para la decisión en 4.4 [PROP]:**
  - **`EK3_SRC1_YAW=1` (brújula):** guiñada conocida desde el arranque. En cambio, depende de la perturbación magnética en interiores, y `AUD05_RUMBO_NORMAL_PARED_DEG` debe coincidir con lo que marca la brújula; cualquier diferencia gira la pose visual respecto al marco del EKF.
  - **`EK3_SRC1_YAW=6` (visión):**
    - Coherente con la pose visual por construcción.
    - Arma sin marcador (SITL; en la placa además `ARMING_CHECK 0`).
    - Antes del marcador la guiñada vale 0 + deriva del giróscopo (~0,05°/s en SITL), lo que no afecta a ALT_HOLD.
    - Al ver el marcador se alinea de golpe y ArduCopter lo compensa sin giro.
  - Pendiente del banco: medir la brújula de la placa en la sala.

### Cierre de 4.2 (04/12/2026) [SITL]
| Prueba | Resultado |
|---|---|
| A: D-1, huecos de 0,3 y 0,7 s | ✅ Tolera el de 0,3 s con orden 0; el de 0,7 s da EMERGENCIA; no reanuda solo. El EKF aguanta 0,5 s sin pose (error < 5 cm) |
| B: D-2, imagen negra y ruido | ✅ Las dos se detectan como `PERDIDA_VIDEO` y cuentan para D-1 |
| C: imagen congelada | ❌ → corregido. Sin detección, la lente llegó a 34 cm de la pared. Con `iguales_max=3` (aprobado), EMERGENCIA a 0,5 s y mínimo de 58 cm saliendo en ~1 s (C3) |
| C2: tras la EMERGENCIA | ⚠️ Sin visión, «velocidad 0» no detiene el dron: deriva ~0,3 m/s. **[DEC] Toma de mando inmediata.** Divergencia de núcleos del EKF esporádica (no se repitió en C3) |
| D, E | No se vuelan: mismo camino que C2 y [COD] |
| F (A-12) | Arma con la guiñada de la visión sin marcador. Al alinearse, ArduCopter compensa el salto [COD]. El vuelo en ALT_HOLD sin ayuda no es viable en SITL (pared en ~4 s). La decisión queda para 4.4, tras medir la brújula en el banco |

**Herramientas nuevas:**
- `f4_aud05_sitl.py --fallo` y `--ruido` 1 por defecto;
- `FuenteVerdad.modo`;
- `f4_sitl_a12_yaw6.parm`;
- `SITL_RUMBO` en `f3_sitl_wsl.sh`.

## 4.3 Banco con el dron real (plan, 04/12/2026)
Sin hélices en todo momento. No se arma con la batería conectada. Los parámetros de la placa solo se cambian en la sesión B, después de guardar una copia.

**Sesión A (sin cambiar la placa):**
1. Copia de los parámetros actuales en `resultados/fase4/`.
2. RC4 después del gesto de armado. Se hace con la placa alimentada solo por USB y la batería desconectada, para que los motores no puedan girar aunque arme.
3. Brújula en la sala:
   - rumbo en el punto de despegue mirando a la pared;
   - giros de 90° sobre referencias del suelo;
   - desplazamientos de 1 m.
4. Retardo de vídeo (`herramientas/f4_retardo_video.py`), con la batería conectada para alimentar la cámara y el emisor. Sin armar.

**Sesión B (con cambios en la placa, tras la decisión A-12):**
- `VISO_TYPE` 1 y `EK3_SRC1_*`, con `VISO_DELAY_MS` según A4.
- AUD-05 completo con la cámara real y la Pixhawk desarmada: fusión de la visión e imagen congelada en vivo.
- Deriva del EKF sin marcador (la placa quieta en la mesa, tapando la cámara).
- Movimiento a mano: umbral de D-2 y guiñada en movimiento.

### 4.3, sesión A (04/12/2026, 21:50–22:32) [OBS]
Placa real, sin hélices. Mission Planner por USB (COM3), modo Stabilize, desarmada (DISARMED / SAFE).
- **A1, copia de parámetros:** hecha por la autora.
- **A2, RC4 tras el gesto de armado** (grabación «4.3 -A2»; 10 repeticiones, 5 con retorno por el muelle y 5 acompañando el stick): **siempre 1499–1500**, y DISARMED al terminar.
  - El residuo de 1567–1624 de 4.1c-2/3 **era de la cadena USB del SITL** (FS-i6X como joystick y `f4_mando_usb.py`), no de la emisora por radio.
  - Con `RC4_DZ`=20, el riesgo de guiñada acumulada en tierra en la placa es bajo. La [PROP] de comprobar RC4 se da por cumplida.
- **A3, brújula** (sala de la autora, **no** la del vuelo final; HUD de Mission Planner, rumbo del EKF con brújula y GPS de 4–6 satélites en interior). Las lecturas no eran estables (subían o bajaban mientras se miraban).

  | Posición | Rumbo | Esperado |
  |---|---|---|
  | Mirando a la pared, punto de despegue | 205 | — |
  | +90° | 313–319, subiendo | 295 |
  | +180° | 42, bajando | 25 |
  | +270° | 114, bajando | 115 |
  | De nuevo a la pared | 197, subiendo | 205 |
  | 1 m a la izquierda (mesa delante) | 222 → 215,7 | 205 |
  | 1 m a la derecha | 177, bajando | 205 |
  | A 40 cm de la pared | 214, subiendo | 205 |

  - Pasos de 90° medidos como +111/+86/+72/+83°.
  - **Entre 1 m a la izquierda y 1 m a la derecha, mirando igual, hay ~39° de diferencia.**
  - Conclusión provisional: en esta sala la brújula se desvía **±20–40° según la posición**. Una calibración no corrige una perturbación que cambia con la posición. Hay que repetirlo en la sala del vuelo. Es un apoyo fuerte a A-12 = 6 (visión).
- **A4, retardo de vídeo:** el primer intento **no es válido** (`retardo_video_20261204_223143.csv`).
  - Contraste escaso (gris 77 frente a 113) y solo 21 de 40 cambios detectados, todos blanco → negro. Retardos de 4–45 ms, repartidos en un periodo de fotograma, imposibles para una cadena analógica con captura (el intervalo entre fotogramas es de 31,8 ms).
  - Causa: la exposición automática de la cámara no mantiene el nivel absoluto, y el umbral fijo detectaba fluctuaciones.
  - Herramienta corregida: detecta el **escalón** respecto a la referencia de los 0,15 s anteriores, avisa con poco contraste y guarda las muestras en bruto (`…_muestras.csv`) para reanalizar. Se repite con la sala a oscuras, la cámara más cerca y el brillo de pantalla al máximo.
- **Placa:** 31,5 FPS reales en la captura.
- **A3, nota de la autora:** el portátil estuvo conectado por USB y cerca del dron durante las medidas. Al mover el dron cambiaba la distancia al portátil (metal, imanes, corrientes), lo que pudo aportar parte de la variación. En la sala final se medirá con el portátil fijo a ≥ 1,5–2 m y anotando `magfield` (Status) en cada posición, tras 15 s quieto.
- **A4, retardo de vídeo, repetición válida (05/12/2026, 11:32)** (`retardo_video_20261205_113257.csv` y `…_muestras.csv`):
  - Sala a oscuras, cámara a 15–25 cm de la pantalla; contraste bueno (gris 17 frente a 137). **40 de 40 cambios** detectados, a 31,5 FPS.
  - **Retardo hasta que AUD-05 tiene el fotograma: mediana 78 ms, p10 61, p90 97, mín 43, máx 131 ms.** Es una cota superior, porque incluye el retardo del monitor (~10–35 ms). Simétrico: a negro 79 ms, a blanco 78 ms.
  - [CALC] Retardo de la cámara a la pose en la Pixhawk ≈ 78 (vídeo) + proceso de AUD-05 (un ciclo, ~30–65 ms a 15–30 Hz) + enlace (~25–30 ms, §3.7 de AUDITORIA_03) ≈ **130–170 ms**, frente al `VISO_DELAY_MS` = 10 por defecto.
  - [PROP] Sesión B: `VISO_DELAY_MS` ≈ 100–150, comprobando en el banco las innovaciones de la visión (`XKF3`) con el dron movido a mano.
  - Para `Kp_z`, el retardo de vídeo es pequeño frente a los ~0,7 s entre orden y movimiento del SITL. El retardo real entre orden y movimiento solo se mide en vuelo (Fase 5).

## Decisión A-12 (05/12/2026) [DEC, delegada por la autora en el asistente: «lo que sea mejor para el trabajo, teniendo en cuenta el objetivo, los componentes y las instalaciones»]
**`EK3_SRC1_YAW = 6` (guiñada de la visión).** Motivos:
1. **Objetivo:** AUD-05 publica la pose en el marco de la pared (`AUD05_RUMBO_NORMAL_PARED_DEG`). Con la guiñada de la visión, el EKF adopta ese marco y la pose visual es coherente por construcción. Con la brújula, cualquier error de rumbo gira la pose visual respecto al EKF: 10° ≈ 14 cm laterales a 80 cm.
2. **Instalaciones [OBS, A3]:** en interior, la brújula se desvió ±20–40° según la posición y no se estabilizaba. Una calibración no corrige una perturbación que depende del punto.
3. **Componentes [SITL + COD, 4.2F]:**
   - Arma sin marcador (en la placa además `ARMING_CHECK 0`).
   - Antes del marcador, la guiñada es 0 más la deriva del giróscopo, lo que no afecta a ALT_HOLD, el modo de despegue.
   - Al aparecer el marcador, el EKF se alinea de golpe y ArduCopter compensa el salto sin girar (`check_ekf_reset`).
   - AUD-05 ya admite 1 y 6: no hay que cambiar código.
- **Riesgo residual:** si el marcador se pierde mucho tiempo, la guiñada deriva con el giróscopo. Se cubre con D-1 y la toma de mando inmediata.
- **Verificación, no condición:** en la sala final, medir la brújula con el portátil a ≥ 1,5 m y `magfield`. Si saliera estable (pocos grados), se documenta como alternativa, sin reabrir la decisión salvo un motivo concreto.

## 4.3, sesión B, cambios en la placa (plan, 05/12/2026)
Copia previa: `resultados/fase4/Param_Pixhawk_20261204_antes_4-3.param` (A1). Para volver atrás, se carga esa copia y se reinicia la placa.

| Parámetro | Antes (.param 25/11) | Después | Motivo |
|---|---|---|---|
| `VISO_TYPE` | 0 | **1** | R-10: visión por MAVLink (requiere reiniciar la placa) |
| `VISO_DELAY_MS` | 10 | **120** | A4: ~110–160 ms [CALC]; se ajusta con las innovaciones en B3 |
| `EK3_SRC1_POSXY` | 3 | **6** | Posición horizontal de la visión |
| `EK3_SRC1_VELXY` | 3 | **6** | Velocidad horizontal de la visión |
| `EK3_SRC1_POSZ` | 1 | 1 | Altura del barómetro (A-12 [DEC] 03/12) |
| `EK3_SRC1_VELZ` | 3 | **6** | Lo que exige AUD-05 |
| `EK3_SRC1_YAW` | 1 | **6** | A-12 |
| `EK3_SRC_OPTIONS` | 1 | **0** | Con 1 fusionaría también la velocidad del GPS, que en interior es mala (4–6 satélites) |

Sin tocar: `ARMING_CHECK` (0; la [PROP] de 786430 queda para la Fase 5), la brújula, el GPS y los failsafes.

**Pasos:**
- **B1:** cambiar los parámetros, reiniciar y comprobar los mensajes.
- **B2:** AUD-05 con la cámara real, la placa desarmada y sin hélices, delante del marcador. Comprobar:
  - «is using external nav data»;
  - la alineación de la guiñada;
  - la posición local;
  - la imagen congelada en vivo, que no debe saltar.
- **B3:** mover el dron a mano y comprobar las innovaciones (`XKF3`) para ajustar `VISO_DELAY_MS`, el umbral de D-2 y la guiñada en movimiento.
- **B4:** deriva del EKF con el marcador tapado.

### B1 (06/12/2026, 18:01–18:05) [OBS]
- La confirmación de Mission Planner muestra los 6 cambios esperados: `EK3_SRC_OPTIONS` 1→0, `EK3_SRC1_POSXY` 3→6, `EK3_SRC1_VELXY` 3→6, `EK3_SRC1_VELZ` 3→6, `EK3_SRC1_YAW` 1→6, `VISO_TYPE` 0→1. `VISO_DELAY_MS`=120 confirmado después en la lista completa de parámetros.
- Tras reiniciar: DISARMED / SAFE, «Ready to Arm», HUD «**Bad Vision Position**» (sin visión, esperado). **Rumbo 0°** (antes ~205° con la brújula): coincide con [COD], guiñada inicial 0 sin fuente de guiñada.
- Marco del vehículo **QUAD/X** (el SITL usaba `+`; no afecta a la visión).

### Herramienta de banco `herramientas/f4_banco_vision.py` (06/12/2026)
- Publica la visión de AUD-05 hacia la placa real **sin control**. Reutiliza `ProcesadorVision(iguales_max=3)`, `calcular_pose_externa_ned` y `PublicadorVisionMavlink` de AUD-05 sin modificarlo, y publica solo tras 10 medidas válidas seguidas.
- **No envía órdenes de movimiento, de modo ni de armado.** Solo pide telemetría (`REQUEST_DATA_STREAM`, no persistente) y **se cierra si ve el dron armado**.
- Registra la pose visual, la posición local del EKF, la guiñada, `EKF_STATUS_REPORT.flags` y los STATUSTEXT (`banco_vision_<fecha>.csv`).
- Comprobación [SINT] con la cámara virtual (dron a 100 cm): pose N 0,197 m (real 0,20), D −1,504 m (real −1,50), guiñada 1,9°. El mensaje `VISION_POSITION_ESTIMATE` se construye y se envía por el adaptador.

### B2 (06/12/2026, 20:00) [OBS] — `banco_vision_20261206_200049.csv`, vídeo «Fase 4 - 4.3 - B2»
**Montaje:**
- Sin hélices y desarmado. Visión por el receptor Skydroid; MAVLink por el WiFi del ESP8266 (`udpin:0.0.0.0:14550`, el enlace del vuelo).
- Marcador sobre una silla, paralelo, a la altura de la lente (93,2 cm; para AUD-05, 1,5 m). Lente a 100 cm del marcador, alineada en lateral.
- Argumentos: `--rumbo-pared 180 --offset-camara 0.105 0 0 --origen 1.105 0 1.5`.

**Cronograma:**
- 0–61,5 s: quieto.
- 61,5–67,2 s: lente tapada.
- 67,2–89 s: quieto.
- 29,8 FPS.

**Resultados:**
- **Arranque.** «EKF3 IMU0 yaw aligned» e «is using external nav data» a 1,1 s; «initial pos NED = −0.0, 0.0, −0.1».
  - Flags del EKF: 167 (`CONST_POS_MODE`) durante 1,2 s, después **831** (actitud, velocidades, posición horizontal relativa y absoluta, vertical) sin interrupción, **también con la lente tapada**.
- **Visión, 0–60 s quieto:**
  - Z 100,99 ± 0,05 cm (metro: ~100 cm);
  - lateral 1,2 cm;
  - N −0,012 / E 0,039 / D −0,055 m;
  - guiñada −2,6 ± 0,4°.
- **Seguimiento del EKF:**
  - EKF N −0,013, E 0,035 ± 0,016;
  - guiñada −2,56° frente a −2,56° de la visión.
  - **La guiñada de la visión manda (A-12 funciona en la placa real).**
- **Imagen congelada:** **0 falsos positivos** en 2 656 fotogramas.
  - Un solo PERDIDA_VIDEO de 1 fotograma al destapar (cambio de gris de 22 > 20, por la exposición automática) y otro al abrir la cámara.
- **Tapado 5,7 s (adelanto de B4):**
  - EKF N de −0,012 a **−0,151 m**, deriva que se acelera (≈ cuadrática, sesgo de aceleración/inclinación). E y guiñada estables.
  - Al destapar: 10 fotogramas para volver a publicar y **EKF de vuelta a ~0 en ≈ 1 s** (67,3 → 68,4 s).
- **Altura del EKF (hallazgo):**
  - EKF D baja de −0,12 a **−0,58 m** en 90 s, con la visión D constante en −0,05.
  - Es el barómetro (`EK3_SRC1_POSZ` 1). Ritmo decreciente: −0,08 m / 10 s al principio y −0,03 al final, compatible con el calentamiento de la placa tras conectar la batería.
  - No se reabre A-12. Se comprobará en B3 tras 5 min de calentamiento.

**Nota (06/12):** hasta B1 incluido, las antenas del receptor Skydroid estuvieron tumbadas sobre la mesa; desde B2, en «V» hacia arriba.
- No afecta al retardo medido en A4 (el enlace analógico no añade retardo según la señal).
- Tampoco a las repeticiones de fotogramas, que vienen de la capturadora.

### B3 (06/12/2026, 20:37) [OBS] — `banco_vision_20261206_203722.csv`, registro de la placa nº 92 (`LOG_DISARMED`=1 temporal, ya devuelto a 0), vídeo «Fase 4 - 4.3 - B3»
**Montaje:**
- Como en B2, pero se **mueve la mesa** con el dron encima: adelante y atrás, lateral, giros del dron sobre la mesa (llegaron a 25–39°) y tramos rápidos.
- El marcador, quieto. Duración 264 s; herramienta arrancada 5,7 min después del encendido.
- Descartado mover el marcador: la IMU no lo sentiría y el ajuste del retardo no tendría sentido.

**Resultados:**
- **EKF:** sano (831) los 264 s. **Ninguna medida de visión ignorada** (`VISP.Ign` = 0 en 4 053). Publicación a 15,7 Hz.
- **`VISO_DELAY_MS` = 120 se mantiene.**
  - En el eje N (adelante y atrás, hasta 0,28 m/s), la innovación de posición no depende de la velocidad (pendiente −0,01 s, r −0,10; rms 4 mm). Un error de retardo ≥ 30 ms se vería.
  - Correlación de velocidades: la visión llega ~110 ms después que la velocidad del EKF (incluye ~25 ms de la derivación entre poses).
  - El eje E no sirve para el retardo (ruido, ver abajo).
- **Ruido de la velocidad lateral de la visión (hallazgo):** con el dron quieto (final),
  - posición E σ 6,8 mm, pero **velocidad E σ 0,19 m/s** (Z 0,10; N 0,016);
  - innovación IVE rms 0,20 m/s.
  - **Causa [CALC]:** el temblor de la guiñada de solvePnP (σ ≈ 0,4°) multiplicado por el brazo de ~1 m da ~7 mm de temblor lateral. Al derivar a 20 Hz, 7 mm × √2 / 0,05 s ≈ 0,19 m/s.
  - Es **el doble de `VISO_VEL_M_NSE` (0,1)**. En el SITL era 0,08–0,13. Hay motivo concreto para la [PROP] b pendiente.
- **Rechazos esperados:**
  - 373 `RECHAZO_ANGULO` en los giros > 25°: AUD-05 no publica, correcto;
  - 86 `ARUCO_NO_DETECTADO` sueltos en movimiento.
- **Pérdida de vídeo:** 40 fotogramas, en ráfagas de 2–6 durante los movimientos. El brillo medio cae de ~125 a ~47 en un fotograma (visto en el vídeo: la imagen se oscurece de golpe). Es un fallo real de la imagen, no un falso positivo por movimiento. **0 falsos «congelada»** en 7 914 fotogramas.
- **Barómetro (explica la deriva de altura de B2 y B3):**
  - Del arranque del registro (74 s) a los 650 s, la temperatura del barómetro sube de 21,3 a 32,4 °C, y su altura de 0,87 a 2,6 m (presión −18 Pa). El EKF (PD) la sigue; la visión, constante (−0,03 m).
  - Ritmo: 0,012 m/s al principio, < 0,003 m/s después de 8 min, todavía sin estabilizar a los 11 min.
  - Es la deriva térmica del barómetro de la Pixhawk 1 al calentarse la placa.
  - **Efecto en el vuelo [CALC]:** AUD-05 ordena Vz = 0 y la altura la sostiene el EKF con el barómetro. Una deriva de 0,003–0,012 m/s supone 5–20 cm en una aproximación de ~15 s.
  - [PROP]: encender la placa ≥ 10–15 min antes del vuelo.

### B4, 1.er intento (06/12/2026, 21:28) [OBS] — NO VÁLIDO para la deriva — `banco_vision_20261206_212823.csv`, vídeo «Fase 4 -4.3 - B4»
- **Antes:** `VISO_VEL_M_NSE` 0,1 → **0,2** ([PROP] b de B3, aprobada) y `LOG_DISARMED` 0 → 1. Batería conectada ~15 min antes.
- **No apareció un registro nuevo en la placa:** la lista de Mission Planner sigue en el nº 92. Queda por aclarar.
- **Detección intermitente desde el primer segundo, sin tapar nada:**
  - con el marcador a la vista, solo el 40–75 % de los fotogramas son OK, alternando con `ARUCO_NO_DETECTADO`;
  - casi nunca hay 10 válidos seguidos, así que la visión **solo se publicó 98 veces en 143 s** (en B2 y B3, ~15 Hz continuos).
  - En el vídeo la imagen tiene franjas horizontales y los blancos del marcador salen grises (peor que en B3).
  - **Causa no confirmada.** Posibilidades:
    - (a) el emisor de vídeo, recalentado tras ~15 min encendido sin el aire de las hélices;
    - (b) la iluminación;
    - (c) el marcador.
- **Lo que sí se observa, sin visión sostenida:**
  - El EKF se va **metros** en 10–16 s: −3,1 m N y +3,2 m E; luego +4,7 m N y −3,7 m E. A ~5 s sin datos dice «**stopped aiding**» y congela la posición (flags 167, `CONST_POS_MODE`).
  - Al volver la visión: «is using external nav data» y reinicio de la posición a la visión.
  - Una deriva tan grande indica que el EKF **no llegó a converger** (velocidades y sesgos) con una visión tan escasa. No es comparable con los 14 cm en 5,7 s de B2.
- **Hay que repetir B4** con la visión estable antes del primer tapado.

### B4, 2.º intento (06/12/2026, 22:41) [OBS] — VÁLIDO — `banco_vision_20261206_224116.csv`, registro nº 93 (`2026-12-06 22-25-54.bin`), vídeo «Fase 4 - 4.3 - B4 - Video Project 34»
**Montaje:**
- Placa calentada **solo por USB**, sin batería (emisor y cámara apagados), ~15 min (22:22–22:37). Batería conectada a las 22:37, herramienta a las 22:41 (≈ 4 min con batería).
- Enlace por COM3. `VISO_VEL_M_NSE` 0,2 y `LOG_DISARMED` 1 confirmados; `LOG_DISARMED` devuelto a 0 al final.
- A las 22:37 hubo una comprobación previa de 39 s (`banco_vision_20261206_223743.csv`): 99 % de detección.

**Detección:**
- Con el marcador a la vista, **~100 % OK** y publicación continua (frente al 40–75 % del 1.er intento, con ~15 min de batería).
- Apoya, sin demostrarlo, que el fallo del 1.er intento fue el **calentamiento del emisor de vídeo** en tierra sin aire.

**Deriva del EKF con el marcador tapado ~10 s (3 veces, dron quieto en la mesa):**

| Tapado | a 2 s | a 5 s | a 8 s | a 10 s |
|---|---|---|---|---|
| 1 (35–45 s) | 0,09 m | 0,20 m | 0,34 m | 0,46 m |
| 2 (76–86 s) | 0,02 m | 0,06 m | 0,13 m | 0,22 m |
| 3 (115–126 s) | 0,10 m | 0,26 m | 0,51 m | 0,71 m |

- La deriva crece de forma aproximadamente cuadrática; equivale a ~0,01–0,015 m/s² de error de aceleración. B2, con `VISO_VEL_M_NSE` 0,1: 0,14 m a 5,7 s, del mismo orden.
- Sin visión, el EKF pasa a flags 37 (sin posición horizontal) en ~7 s. No llega al «stopped aiding», que sí sale en tapados más largos.
- Es una **cota inferior**: en vuelo se suman la vibración y la inclinación. En el SITL (4.2) eran ~0,2–0,3 m/s.

**Al destapar:**
- 10 fotogramas para volver a publicar.
- Salto de 0,2–1,2 m en el primer instante (reinicio a la visión) y error < 0,1 m en ~1,5–2 s.

**Arranque:** en los primeros ~10 s con visión, el EKF se separa hasta ~0,2 m (E) antes de converger, igual que en el ensayo de 22:37 (0,4 m N).

**Barómetro calentado por USB:**
- 21,2 °C → 28 °C en ~10 min, con la altura del barómetro de 1,0 a ~2,5 m.
- Después, estable (2,2–2,6 m) mientras la temperatura sube despacio hasta 30,4 °C, también tras conectar la batería.
- El desfase es fijo: EKF D ≈ −2,2/−2,5 m con el dron en la mesa.

**[PROP] para la Fase 5 (procedimiento, sin cambios de código):**
1. Calentar la placa por USB ≥ 15 min, con la batería desconectada.
2. Conectar la batería poco antes de despegar, para limitar el calentamiento del emisor en tierra.
3. Antes de pasar a GUIDED, ≥ 15–20 s de visión publicada continua.
4. Ante una pérdida de marcador > 2–3 s, toma de mando del piloto ([DEC] de 4.2), con la deriva medida aquí como cota inferior.

## 4.4 Cierre de la Fase 4 (06/12/2026)

### Resultados
| Parte | Resultado | Procedencia |
|---|---|---|
| 4.1 Lazo cerrado | AUD-05 sin modificar aproxima el dron simulado al marcador con 4 ejes (4.1c-5, 25 s en GUIDED). `Kp_z` = 0,008 aprobado. Gazebo (4.1b) no se hizo: la cámara virtual bastó | [SITL] |
| 4.2 Fallos | D-1 y D-2 funcionan. Imagen congelada: riesgo encontrado y corregido (`iguales_max=3`, aprobado). Tras la EMERGENCIA sin visión, el dron deriva: **toma de mando inmediata** [DEC] | [SITL] |
| A-12 | `EK3_SRC1_YAW = 6` [DEC]. Funciona en la placa real: «yaw aligned» al ver el marcador y guiñada del EKF = guiñada de la visión (B2) | [OBS] |
| Retardo | Vídeo 78 ms (mediana, cota superior). `VISO_DELAY_MS` = 120, confirmado con las innovaciones (B3) | [OBS] |
| Fusión en la placa | EKF sano (831) y sin medidas ignoradas, quieto y en movimiento (B2, B3) | [OBS] |
| Ruido de la velocidad lateral | σ 0,19 m/s → `VISO_VEL_M_NSE` = 0,2 (aprobado, B3) | [OBS] |
| Deriva sin marcador (banco, quieto) | 2–10 cm a 2 s; 6–26 cm a 5 s; 22–71 cm a 10 s. Cota inferior del vuelo | [OBS] |
| Imagen congelada en vivo | 0 falsos positivos en más de 19 000 fotogramas (B2–B4) | [OBS] |
| Barómetro | Deriva térmica de ~2,5 m al calentarse la placa; estable tras ~10 min (también por USB) | [OBS] |
| Emisor de vídeo | Con ~15 min de batería en tierra, la detección cae al 40–75 % (causa probable: calor, sin confirmar). Con ~4 min, ~100 % | [OBS] |

### Cambios de la fase
- **Código** (aprobados):
  - `percepcion.py`: detección de imagen congelada (`iguales_max`, desactivada por defecto);
  - AUD-05: una línea, `iguales_max=3`;
  - `test_percepcion.py`: +8 pruebas.
  - Resultado: 117/117 y `--test` 49/49 el 06/12.
- **Placa:**
  - `VISO_TYPE` 1;
  - `VISO_DELAY_MS` 120;
  - `VISO_VEL_M_NSE` 0,2;
  - `EK3_SRC1_POSXY/VELXY/VELZ` 6;
  - `EK3_SRC1_YAW` 6;
  - `EK3_SRC_OPTIONS` 0;
  - `LOG_DISARMED` 0.
  - Copia anterior: `resultados/fase4/Param_Pixhawk_20261204_antes_4-3.param`.
- **Herramientas:**
  - `f4_camara_virtual.py`, `f4_aud05_sitl.py`, `f4_mando_usb.py`;
  - `f4_retardo_video.py`, `f4_banco_vision.py`;
  - `f4_sitl_vision.parm`, `f4_sitl_a12_yaw6.parm`;
  - `f3_sitl_wsl.sh` (`SITL_RUMBO`).

### Dos aclaraciones pedidas por la autora (06/12)
**1. ¿Puede el dron «quedarse quieto» solo si pierde el marcador?** Depende de la duración.
- **Pérdidas cortas** (≤ 0,5 s, D-1): ya las tolera solas. Siguen con orden 0 y el EKF casi no se mueve (B4: ~1 cm en 0,5 s). Son las pérdidas típicas por vibración o por un fotograma malo (B3: `ARUCO_NO_DETECTADO` sueltos de 1–3 fotogramas).
- **Pérdidas largas** (> 0,5 s): EMERGENCIA enclavada y orden de velocidad 0. El dron se mantiene **aproximadamente** quieto unos segundos, con la deriva medida en B4: cota inferior de 6–26 cm a los 5 s.
- **Sin ninguna referencia de posición, el estacionario indefinido no es posible con estos sensores:** la IMU sola deriva cada vez más rápido.
  - Haría falta otro sensor de posición, por ejemplo flujo óptico con telémetro hacia el suelo. Es un cambio de hardware fuera del alcance actual; se anota como trabajo futuro.
- **Lo que sí se puede decidir en la Fase 5 [PROP]:**
  - qué hace la placa cuando el EKF pierde la posición: `FS_EKF_ACTION` = 1, aterrizar (actual), o 2, ALT_HOLD;
  - el tiempo de reacción del piloto.
  - La «toma de mando inmediata» significa en 1–2 s, no al instante.

**2. ¿«10 fotogramas válidos» o «15–20 s de visión»?** Son cosas distintas, y los 10 fotogramas no cambian.
- Los **10 fotogramas** (`FRAMES_VALIDACION_REQ`, 0,33 s) son la validación de AUD-05 antes de publicar y de controlar.
- Los **15–20 s** son el tiempo que tarda **el EKF de la placa** en converger cuando empieza a recibir visión (B4: separación de 0,2–0,4 m los primeros ~10 s).
- En la práctica basta con **arrancar AUD-05 con el dron en el suelo, viendo el marcador, ≥ 20 s antes de armar**. Es procedimiento, no código.

### Pendiente para la Fase 5
- Todo lo de la instalación final está en **`PREPARACION_PRUEBA_FINAL.md`**: brújula en la sala final, geometría, calentamiento, orden de arranque y propuestas por decidir.
- Siguen abiertos:
  - la divergencia esporádica de núcleos del EKF (C2, solo SITL);
  - si el armado reinicia la referencia de altura (sin comprobar en el código);
  - el retardo real entre orden y movimiento y `Kp_z` en vuelo;
  - el margen de despegue frente a la pared.
