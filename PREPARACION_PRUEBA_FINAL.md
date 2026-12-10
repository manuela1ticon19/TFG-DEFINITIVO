# Preparación de la prueba final en la instalación (Fase 5)

Lista práctica y procedimientos para la sala del vuelo final. Recoge los resultados de las Fases 4 y 5 (`AUDITORIA_04_PRUEBAS_REPRODUCIBLES.md`, `AUDITORIA_05_CONFIGURACION_VUELO.md`).
- **[PROP]**: propuesta todavía sin aprobar.
- **[DEC]**: decisión ya tomada (códigos D1–D15 de `AUDITORIA_05` §5.0).

Creado el 06/12/2026. Procedimientos 5.5–5.8 redactados el 09/12/2026, tras las pruebas en casa (sesiones 2–4).

**Orden de los pasos:**
1. §4: comprobaciones en la sala, **sin hélices** (5.5).
2. §7: práctica manual con cuerda (5.7a).
3. §8: vuelo manual en ALT_HOLD con AUD-05 publicando (5.7).
4. §9: primer vuelo en GUIDED (5.8).

No se pasa a un paso sin haber cumplido el criterio del anterior.

---

## 1. Material
- [ ] Dron F450 con las **hélices aparte**: no se montan hasta el momento del vuelo.
- [ ] Baterías 3S **cargadas de verdad**: **≥ 12,4 V en el multímetro (XT60)** y ≤ 0,05 V entre celdas, más una de repuesto. La placa marca 0,3–0,6 V de menos (`AUDITORIA_05` §5.4), así que la referencia es el multímetro.
- [ ] Multímetro y comprobador de celdas.
- [ ] Emisora FS-i6X con **pilas nuevas**: con pilas bajas da failsafes de radio (sesión 2).
- [ ] Portátil con su cargador; cable USB de la Pixhawk.
- [ ] Receptor de vídeo Skydroid (USB-C). Sus antenas siempre **en «V» hacia arriba**. Enchufado, es la cámara 0; sin él, AUD-05 abre la webcam del portátil.
- [ ] Marcador ArUco **ID 0, de 35,8 cm de lado**, plano y sin arrugas, con su margen blanco. Cinta para fijarlo.
- [ ] Soporte vertical rígido para el marcador si no va en la pared (pizarra con ruedas o tablero con trípode), con lastre (§3).
- [ ] Metro, cinta de carrocero para marcar el suelo, y **nivel o plomada** para dejar el marcador vertical.
- [ ] Cronómetro (móvil del tutor) para el límite de tiempo por batería.
- [ ] Móvil para grabar el vuelo (y cámara lenta para los motores).
- [ ] **Para la práctica con cuerda (§7):** ancla de ~10 kg, cuerda fina que no estire, tijeras y bridas o cinta. Peso del dron con batería: 1212 g.
- [ ] Este documento a mano.

## 2. Estado de la placa (comprobar en Full Parameter List)
**Regla:** los parámetros se cambian **solo en Full Parameter List**, con **coma decimal** (11,4; no 11.4) y Write Params. Nunca en los campos de Battery Monitor (incidente del 112, sesión 2). Tras cada cambio, guardar el `.param` en `resultados\fase5\`.

| Parámetro | Valor | Origen |
|---|---|---|
| `VISO_TYPE` / `VISO_DELAY_MS` / `VISO_VEL_M_NSE` | 1 / 120 / 0,2 | Fase 4 |
| `EK3_SRC1_POSXY` / `VELXY` / `VELZ` / `POSZ` / `YAW` | 6 / 6 / 6 / 1 / 6 | Fase 4, A-12 |
| `GPS_TYPE` | 0 (el módulo sigue conectado: lleva la brújula externa) | D14 |
| `COMPASS_USE` | 0 | D6 |
| `BATT_VOLT_MULT` | 10,71067 | D1, §5.4 |
| `BATT_ARM_VOLT` / `LOW_VOLT` / `CRT_VOLT` | **11,4** / 10,8 / 10,5 | D1 |
| `BATT_FS_LOW_ACT` / `BATT_FS_CRT_ACT` | 0 (aviso) / 1 (LAND) | D1 |
| `FS_THR_ENABLE` / `FS_GCS_ENABLE` | 3 (LAND) / 5 (LAND) | D5 |
| `RC7_OPTION` | 0 (sin RTL) | D5 |
| `GUID_TIMEOUT` / `GUID_OPTIONS` | 1 / 0 | D4 |
| `RC6_OPTION` | 31: parada de emergencia en el SWD | D11 |
| `ANGLE_MAX` / `PILOT_SPEED_UP` | 2000 / 50 | D12, D13 |
| `MOT_THST_HOVER` | 0,4066214. Si cambia solo tras pruebas sin hélices, restaurarlo | Sesión 3 |
| `ARMING_CHECK` | 786430 en 5.5 y 5.7a; **1 desde 5.7** | D2 |
| `LOG_DISARMED` | 0. **Solo 1 durante 5.5** (medida de la visión, §5.11) | §4 |
| `FLTMODE6` | 2 (ALT_HOLD) en 5.7a y 5.7; **4 (GUIDED) solo en 5.8** | D10 |

**Interruptores de la emisora en la placa real:**
- **SWC:** arriba = STABILIZE; centro = ALT_HOLD; abajo = GUIDED (ALT_HOLD mientras `FLTMODE6` = 2).
- **SWD:** arriba = normal; abajo = **motores parados**.
  - Para armar tiene que estar arriba; abajo, el armado se rechaza con «Motor Emergency Stopped».
  - Tras usarlo, **desarmar antes de volver a subirlo**.
- **Armar:** gas abajo y guiñada a la derecha. **Desarmar:** gas abajo y guiñada a la izquierda. El botón de seguridad debe estar en rojo fijo.

No es igual que en el SITL, donde arriba era LOITER y el SWD cambiaba a GPS.

## 3. Montaje en la sala
1. **Sala** (anotar las medidas en `AUDITORIA_05`):
   - **≥ 3,5 m libres** frente a la pared del marcador;
   - altura del techo;
   - sin corrientes de aire.
2. **Marcador:**
   - en la pared, o en un **soporte vertical rígido** en medio de la sala, con espacio libre detrás ([DEC 09/12]). Sirve:
     - una **pizarra con ruedas** (la mejor opción);
     - un tablero fino o cartón pluma atornillado a un trípode o a una silla;
     - **un atril de música no sirve**: está inclinado hacia atrás;
   - **vertical con ±2°**, comprobado con un nivel o una plomada. 10° de inclinación dan ~30 cm de error a 1,8 m [CALC];
   - plano y sin doblar; el soporte, **lastrado** (p. ej., con el ancla de 10 kg). El aire de las hélices no debe moverlo ni hacerlo vibrar;
   - **centro exactamente a 1,50 m del suelo**: es lo que asume AUD-05 (`ALTURA_CENTRO_ARUCO_M`). Si no puede ser 1,50, hay que cambiar el código, con aprobación;
   - luz uniforme, sin brillos ni reflejos;
   - pared sin otros marcadores.
3. **Punto de despegue (D7):**
   - frente al centro del marcador;
   - **lente a 1,70–1,80 m de la pared**: confirmado en casa que a ≥ 1,70 m el marcador se ve desde el suelo;
   - marcar con cinta la posición de las patas y la orientación.
4. **Línea de aborto (D8):** cinta en el suelo **a 0,70 m de la pared**. Si la lente la cruza, se toma el mando.
5. **Portátil:**
   - fuera de la zona de vuelo, a ≥ 2 m del dron y a un lado, nunca entre el dron y la pared;
   - con la WiFi «DRONE» y **sin conexión automática a otras redes**.
6. **Medidas para AUD-05** (en metros):

   | Variable | Valor |
   |---|---|
   | `AUD05_RUMBO_NORMAL_PARED_DEG` | **180** (convenio del SITL y del banco) |
   | `AUD05_CAMARA_OFFSET_X_M` / `_Y_M` / `_Z_M` | **0.105 / 0 / 0.053** (medido en la sesión 3) |
   | `AUD05_EKF_ORIGEN_X_WALL_M` | Distancia pared–lente medida **+ 0,105**. Ej.: lente a 1,70 → **1.805** |
   | `AUD05_EKF_ORIGEN_Y_WALL_M` | 0 si está centrado frente al marcador |
   | `AUD05_EKF_ORIGEN_Z_WALL_M` | **0.218** (centro de la Pixhawk posado) |

   En la terminal, los decimales van con **punto**.

## 4. Comprobaciones en la sala, sin hélices (5.5)
**Duración:** ~50 min. **Grabar la pantalla** desde T+0. Hélices **quitadas**.

Incluye la medida del retardo y del ruido de la visión en la placa (AUDITORIA_05 §5.11) [DEC 10/12]: se hace aquí en lugar de en casa.

| T | Acción | Criterio |
|---|---|---|
| −20 min | Montaje §3: medidas de la sala, marcador a 1,50 m, cinta de despegue y de aborto | Medidas anotadas |
| −15 min | Placa por **USB** (batería desconectada) para calentarla | — |
| 0:00 | Empezar a grabar. Emisora encendida (SWC arriba, SWD arriba, gas abajo). Dron en la marca, mirando al marcador. Receptor Skydroid enchufado | — |
| 0:30 | **Conectar la batería.** Mission Planner por la WiFi (UDP 14550), **no por COM3** | HUD con datos |
| 0:45 | Full Parameter List: **`LOG_DISARMED` = 1** → Write Params → Refresh Params. Así la placa graba el `.BIN` sin armar (§5.11) | Se queda en 1 |
| 1:00 | En otra terminal, la herramienta de banco por **COM3** (comando abajo) | «validas seguidas» sube sin parar; Z ≈ distancia pared–lente medida (±3 cm) |
| 2:00 | Esperar «EKF3 IMU0 is using external nav data» | EKF con posición |
| 3:00 | Mirar la altura del HUD durante **1 min** | Estable (±0,2 m). Si deriva, esperar más con la placa encendida |
| 4:00 | Luz: mover a una persona por la sala y encender o apagar luces si se puede | Sin pérdidas del marcador |
| 5:00 | **Cerrar la herramienta con q** | — |
| 5:30 | **Tiempo de reacción (D9):** el tutor dice «¡ya!» sin avisar 3 veces; la piloto pasa el SWC de abajo al centro | Medir en el vídeo (voz → modo en el HUD). Anotar los 3 tiempos |
| 7:00 | SWD abajo → intentar armar | Rechazado («Motor Emergency Stopped»). SWD arriba |
| 8:00 | **Desconectar Mission Planner y cerrarlo del todo**, también en el Administrador de tareas | — |
| 9:00 | **Arrancar AUD-05** (§5). Dron posado en la marca | VALIDANDO 10/10 y `VisTx: POSE_Y_VELOCIDAD_PUBLICADAS` ≥ 20 s |
| 9:30 | **Retardo y ruido (§5.11), dron desarmado en el suelo:** **quieto 30 s**, sin tocar nada | Z estable |
| 10:00 | **Guiñada a mano, 30 s:** girar el dron sobre la marca a izquierda y derecha, **±15°**, una ida y vuelta por segundo. El marcador no debe salir de la imagen | Sin BUSQUEDA |
| 10:30 | Quieto 10 s. Después, **cabeceo a mano, 30 s:** levantar un poco la cola y luego el morro, **±10°**, al mismo ritmo | — |
| 11:10 | **Quieto 30 s**. Dejar el dron otra vez en la marca, como estaba | — |
| 11:40 | **Ensayo con AUD-05**, igual que la sesión 4B: armar en ALT_HOLD → SWC abajo (GUIDED) 5 s → SWC al centro → desarmar → **q** | En GUIDED armado, `Disp: ESTADO_SISTEMA_STANDBY` y **sin orden** |
| 13:30 | Desconectar la batería. Medir con el multímetro en el XT60 | Anotar la tensión |
| 14:00 | Placa por **USB** y Mission Planner por **COM3**: DataFlash Logs → Download del último log, a `resultados\fase5\`. Después **`LOG_DISARMED` = 0** → Write → Refresh y guardar el `.param`. Cerrar Mission Planner | `LOG_DISARMED` en 0 |

**Comando de la herramienta de banco** (cambiar X por el origen medido):
```
$env:PYTHONIOENCODING="utf-8"; & "C:\ProgramData\Anaconda3\python.exe" herramientas\f4_banco_vision.py --conexion COM3 --indice 0 --rumbo-pared 180 --offset-camara 0.105 0 0.053 --origen X 0 0.218
```
La herramienta se cierra sola al armar (es su protección): no se arma mientras está abierta.

**Cable USB:** el del kit (corto) basta. El USB solo se usa en 5.5, sin hélices, y para descargar el `.BIN`; **en vuelo el dron va solo por la WiFi** y el portátil se queda a ≥ 2 m.
- El portátil cerca del dron solo afectaba a la brújula (ruido magnético en A3), que no se usa: `COMPASS_USE` 0 y guiñada de la visión.
- Si se quiere el portátil lejos también en 5.5, la herramienta funciona por la WiFi (`--conexion udpin:0.0.0.0:14550`) con Mission Planner cerrado.

**Brújula:** no se verifica. Con `COMPASS_USE` 0 y la guiñada de la visión (A-12), no influye.

**Análisis antes de 5.7:** `python herramientas/f5_retardo_vision.py <log>.BIN` (con `--eje cabeceo` para el tramo de cabeceo). Da el retardo real de la visión (frente a `VISO_DELAY_MS 120` y al modelo de 5.10) y el ruido de la velocidad en reposo (para `VISO_VEL_M_NSE`).

**Terminado si:**
- detección continua desde el suelo con Z ±3 cm;
- `.BIN` descargado y `LOG_DISARMED` otra vez en 0;
- enlace WiFi estable desde la posición del portátil;
- ensayo de AUD-05 sin órdenes en el suelo;
- tiempos de reacción anotados.

**Evidencias:** vídeo `Fase 5 - Sesion 5-5 - …mp4`, CSV de la herramienta, `registro_failsafe_dryrun.txt` y entrada en `AUDITORIA_05`.

## 5. Arranque de AUD-05 (común a 5.5, 5.7 y 5.8)
1. **Mission Planner cerrado del todo** ([DEC 09/12, D15]). Mission Planner y AUD-05 no pueden compartir la WiFi (UDP 14550), y en la sesión 4B AUD-05 solo conectó con Mission Planner cerrado.
2. WiFi del portátil = «DRONE» y receptor Skydroid enchufado.
3. Abrir una terminal en VS Code (en `TFG-DEFINITIVO`) y pegar **en una sola vez** (cambiar el origen X):
```
$env:PYTHONIOENCODING="utf-8"
$env:AUD05_HABILITAR_VUELO_AUTONOMO="1"
$env:AUD05_MAVLINK_CONFIG_VALIDADA="1"
$env:AUD05_VISION_EKF_VALIDADA="1"
$env:AUD05_MARCO_NED_VALIDADO="1"
$env:AUD05_EXTRINSECOS_CAMARA_VALIDADOS="1"
$env:AUD05_EKF_FUSION_CONFIRMADA="1"
$env:AUD05_RUMBO_NORMAL_PARED_DEG="180"
$env:AUD05_CAMARA_OFFSET_X_M="0.105"
$env:AUD05_CAMARA_OFFSET_Y_M="0"
$env:AUD05_CAMARA_OFFSET_Z_M="0.053"
$env:AUD05_EKF_ORIGEN_X_WALL_M="1.805"
$env:AUD05_EKF_ORIGEN_Y_WALL_M="0"
$env:AUD05_EKF_ORIGEN_Z_WALL_M="0.218"
& "C:\ProgramData\Anaconda3\python.exe" AUD-05_v5.22_vision_externa_candidata.py
```
   Si se abre otra terminal, hay que volver a pegar las variables.
4. **Comprobar en la ventana antes de armar:**
   - `FSM: VALIDANDO (10/10)`;
   - Z estable y igual a la distancia medida;
   - `VisTx: POSE_Y_VELOCIDAD_PUBLICADAS`;
   - **≥ 20 s** así: el EKF tarda ~10 s en converger (Fase 4, B4).
5. Si sale `TimeoutError: wait_ready`: comprobar los puntos 1 y 2 y volver a lanzar. No armar.
6. **Cerrar siempre con q** en la ventana de la cámara, con el dron **desarmado**. Nunca con el dron en el aire: a los 5 s sin AUD-05, la placa aterriza sola (failsafe de GCS, D5).

## 6. Lo que se sabe del comportamiento (para no sorprenderse)
**Marcador y visión:**
- **Pérdida corta del marcador (≤ 0,5 s):** se tolera sola, con orden 0 (D-1).
- **Pérdida más larga:** EMERGENCIA enclavada, orden 0 y deriva.
  - Banco, dron quieto: 6–26 cm a los 5 s. En vuelo, más.
  - Sin visión, a los ~7 s el EKF deja de tener posición horizontal, y la placa aplica `FS_EKF_ACTION` (LAND).
- **Giros de más de 25° respecto al marcador:** AUD-05 no publica (D-5).

**AUD-05 en el suelo:**
- Armado en el suelo, la placa está en STANDBY y AUD-05 **no ordena nada**: solo actúa en vuelo (ACTIVE) y en GUIDED (sesión 4B).

**Failsafes:**
- **Failsafe de radio** (emisora apagada o pilas bajas): LAND. En el suelo con gas a cero desarma en el acto. Después el modo se queda en LAND («LAND mode not armable»): **mover el SWC** para salir.
- **Failsafe de GCS:**
  - si se cierra la estación de tierra (Mission Planner o AUD-05) que estaba conectada, aparece «GCS failsafe on»: impide armar y, en vuelo, aterriza a los 5 s;
  - se quita al volver a conectar una estación de tierra.
- **Batería crítica (10,5 V en la placa):** aterriza sola; AUD-05 deja de ordenar.

**Batería:**
- La placa lee 0,3–0,6 V de menos: el LAND salta con ~11,0–11,3 V reales.
- **Sin Mission Planner no se ve el aviso de batería baja** (D15). Por eso hay límite de tiempo (§9).

**Altura y suelo:**
- **Altura:** el barómetro deriva al calentarse y luego se estabiliza.
  - Con la placa caliente, ≤ 0,3 cm/s: ~5 cm en una aproximación de 15 s. Fría, hasta 1,2 cm/s: ~20 cm.
  - En casa: 2,6 m en 38 s tras ~35 min conectada. Por eso se comprueba 1 min antes de armar.
- **Desarme automático:** 10 s posado y armado sin despegar (`DISARM_DELAY`).

## 7. Práctica de vuelo manual con cuerda (5.7a) [DEC 08/12/2026]
Primeros vuelos de práctica en ALT_HOLD, **sin marcador ni AUD-05**, en el centro de la sala.

### Montaje y reglas
1. **Dónde:** en el **centro de la sala**, con **≥ 3 m libres** hasta paredes, columnas y personas. Motivo: el único intento anterior acabó en choque con el dron a 0,8 m de la pared.
2. **Ancla:** ~10 kg, justo debajo del punto de despegue. El dron (~3 kg de empuje con los 4 motores [CALC]; pesa 1212 g) no debe poder arrastrarla.
3. **Atadura:**
   - a la **placa central inferior**, en un punto **centrado bajo el centro de gravedad**, nunca en un borde ni en una sola pata;
   - sin rozar la cinta de la batería ni el cable de la cámara.
4. **Cuerda:**
   - fina y que **no estire**; nada de gomas;
   - de una longitud que, tensa, deje la parte de abajo del dron a **~0,8–1,0 m** del suelo;
   - lo que sobra, estirado en el suelo y sin bucles;
   - comprobar que no puede llegar a las hélices.
5. **Regla del piloto:**
   - se vuela con la cuerda **floja**, a ~0,5–0,7 m;
   - **si la cuerda se tensa, bajar el gas en el acto; no pelear contra ella**. En ALT_HOLD, con la cuerda tensa la placa pide cada vez más potencia.
6. **Parada de emergencia (D11):** SWD abajo = motores parados. Solo ante un choque inminente.
7. **Placa:** `ARMING_CHECK` 786430 y `FLTMODE6` 2 (D10): así el SWC abajo también es ALT_HOLD y no se entra en GUIDED por error.
8. **Mission Planner** conectado por la WiFi, para ver la batería y los mensajes.
   - Si la WiFi se corta en vuelo, el failsafe de GCS aterriza (LAND) a los 5 s. A 0,6 m es seguro: dejar que aterrice.
9. **Esta cuerda no se usa en el vuelo con ArUco (GUIDED):** tirar desde abajo falsearía el control.

### Cronograma (por batería; grabar la pantalla y el vuelo con el móvil)
| T | Acción | Criterio |
|---|---|---|
| −15 min | Placa por USB para calentarla. Batería medida: **≥ 12,4 V** y ≤ 0,05 V entre celdas | Si no, no se vuela |
| −5 min | Montaje: ancla, cuerda atada y comprobada. **Hélices montadas** (plateadas en CW 1 y 2, negras en CCW 3 y 4) y apretadas. Nadie a menos de 3 m | — |
| 0:00 | Empezar a grabar. Emisora: SWC al **centro** (ALT_HOLD), SWD arriba, gas abajo. Conectar la batería. Mission Planner por la WiFi | HUD con datos; altura estable 1 min |
| 1:00 | Botón de seguridad → rojo fijo. **Armar** (gas abajo + guiñada a la derecha) | Motores al ralentí, giro uniforme |
| 1:10 | **Saltos:** subir despacio a 0,3–0,5 m (gas por encima de la mitad), gas a la mitad para mantener, bajar y posar. 5–10 veces | Despega recto y se posa sin rebotar |
| 4:00 | **Estacionario:** 20–30 s a ~0,6 m, gas en el centro; corregir solo con el stick derecho | Se mantiene en ±0,5 m |
| 5:00 | **Movimientos:** adelante y atrás, a los lados y giros lentos, volviendo siempre al centro | Controlado, cuerda floja |
| 7:00 | Aterrizar y **desarmar** (gas abajo + guiñada a la izquierda) | — |
| 7:30 | Desconectar la batería. Medir con el multímetro | Si **< 11,4 V** en reposo: cambiar de batería |

- **Tiempo máximo armado por batería: 6 min** [DEC 09/12], cronometrado por el tutor con el móvil.
  - Motivo: las baterías se recuperaron tras descargas profundas y no se sabe su capacidad real. Una batería dañada puede caer de golpe antes del aviso.
  - Entre vuelos, multímetro en el XT60: **< 11,4 V** en reposo (3,8 V por celda) → cambiar de batería.
  - Tras el primer vuelo se compara la tensión con la del principio. Si apenas baja, el límite se puede alargar con esos datos.
- **Secuencia de cuerda [DEC 09/12]:** primero con cuerda, para comprobar que todo funciona y que no se va a estrellar; después sin ella.
  1. 5.7a con cuerda;
  2. 5.7a sin cuerda;
  3. 5.7 con cuerda;
  4. 5.7 sin cuerda;
  5. 5.8, siempre sin cuerda.
- **Sin cuerda:** solo en otra batería y si todo lo anterior salió controlado. Mismo cronograma, en el centro de la sala.
- **Terminado si:** despegue, estacionario ≥ 20 s y aterrizaje controlados, sin tensar la cuerda.

## 8. Vuelo manual en ALT_HOLD con AUD-05 publicando (5.7)
**Objetivo:** comprobar con hélices que la visión llega continua al EKF en vuelo. AUD-05 **no ordena nada**: con `FLTMODE6` 2 no hay GUIDED.

- **Placa:** `ARMING_CHECK` **1** (D2) y `FLTMODE6` 2. Guardar el `.param`.
  - Si sale un aviso de prearmado nuevo, anotarlo y no volar hasta explicar su causa.
- **Cuerda [DEC 09/12]:** primero **con cuerda** y, si sale controlado, se repite **sin cuerda**.
  - Ancla bajo el punto de despegue (lente a ~1,75 m del marcador) y cuerda de ~1,2 m.
  - A ~0,8 m de altura, el dron solo puede alejarse √(1,2² − 0,8²) ≈ 0,9 m [CALC]: la lente queda a ≥ ~0,85 m del marcador, sin llegar a la línea de aborto.
  - Con cuerda, volar a ~0,8 m: el marcador se ve desde esa altura (se ve incluso desde el suelo a 1,70 m). Sin cuerda, subir hasta que la cámara quede a ~1,4–1,5 m.
  - Tiempo máximo armado por batería: 6 min (§7).

| T | Acción | Criterio |
|---|---|---|
| −15 min | Placa por USB para calentarla. Batería ≥ 12,4 V. Hélices montadas. Tutor frente a la pantalla de AUD-05 | — |
| 0:00 | Grabar. Dron en la marca (lente a 1,70–1,80 m). SWC centro, SWD arriba. Conectar la batería. **Mission Planner cerrado** | — |
| 0:30 | Arrancar AUD-05 (§5) | VALIDANDO 10/10 y pose publicada **≥ 20 s** |
| 1:30 | Armar en ALT_HOLD | Armado aceptado |
| 1:40 | Subir despacio hasta que la cámara quede a ~1,4–1,5 m. Gas al centro | — |
| 2:00 | **Estacionario ≥ 30 s** frente al marcador. El tutor lee en voz alta la Z y el estado cada ~5 s | Visión continua (sin EMERGENCIA), Z estable |
| 3:00 | Pequeños movimientos adelante y atrás (±20 cm). **Nunca más allá de la línea de aborto** | Z sigue al movimiento |
| 4:00 | Bajar, posar y desarmar | — |
| 4:30 | **q** en AUD-05. Desconectar la batería. Multímetro | — |

- **Terminado si:**
  - estacionario controlable ≥ 30 s;
  - visión continua con las hélices girando (vibraciones);
  - en el registro de la placa, sin avisos de EKF.
- **Después:** descargar el `.BIN` con Mission Planner por USB (DataFlash Logs) y guardarlo en `resultados\fase5\`.
  - **Antes de 5.8, analizarlo:** ruido de la velocidad de la visión (`VISV`) y diferencia entre la altura del EKF y la del barómetro. Con eso se decide `VISO_VEL_M_NSE` en la placa (0,2 actual frente a 5,0 del SITL; AUDITORIA_05 §5.10).

## 9. Primer vuelo con AUD-05 en GUIDED (5.8)
- **Placa:**
  - **`FLTMODE6` 4** (SWC abajo = GUIDED; D10) y `ARMING_CHECK` 1;
  - guardar `resultados\fase5\Param_Pixhawk_<fecha>_antes_5-8.param`.
- **Sin cuerda** (§7.9).
- **Roles (D9):**
  - **Piloto:** emisora, con la mano en el SWC durante todo el GUIDED.
  - **Tutor:** pantalla de AUD-05; avisa de viva voz de «EMERGENCIA», de pérdida del marcador o de que se cruza la línea de aborto.
- **Reglas de entrada en GUIDED, aprendidas en el SITL (AUDITORIA_05 §5.10) [SITL]:**
  - **Cámara a la altura del marcador ± 0,2 m.** A h ≈ 1,0 m el marcador sale del campo de visión vertical hacia los 76–86 cm (EMERGENCIA en PD 18:26). A 1,68 m y desplazado ~1 m en lateral se perdió nada más entrar (Realista 19:46).
  - **Marcador centrado en la imagen** (en lateral) antes de bajar el SWC.
  - **No tocar ni mover la ventana de AUD-05** después de arrancarlo: arrastrarla congela el bucle y produce EMERGENCIA por `PAUSA_CICLO_EXCESIVA`.
  - **EMERGENCIA en tierra:** SWC al centro (ALT_HOLD) hasta que vuelva a VALIDANDO 10/10. No despegar sin VALIDANDO 10/10.
  - **EMERGENCIA en GUIDED: SWC al centro**, nunca arriba (D9). Si no hay visión, el EKF de la placa pasa a LAND por sí solo (failsafe del EKF, observado en el SITL).

| T | Acción | Criterio |
|---|---|---|
| −15 min | Placa por USB para calentarla. Batería ≥ 12,4 V. Hélices montadas. Línea de aborto a 0,70 m marcada | — |
| 0:00 | Grabar pantalla y móvil. Dron en la marca. SWC centro, SWD arriba. Conectar la batería. **Mission Planner cerrado** | — |
| 0:30 | Arrancar AUD-05 (§5) | VALIDANDO 10/10 y pose publicada ≥ 20 s |
| 1:30 | Armar en ALT_HOLD. Subir hasta que la cámara quede a ~1,4–1,5 m. Estacionario 10 s | Estable, visión continua |
| 2:00 | **SWC abajo = GUIDED.** Soltar los sticks (gas al centro) | AUD-05 pasa a control y avanza a ≤ 0,30 m/s hacia los 80 cm |
| 2:00–2:20 | Vigilar. **Tramo de 20 s como máximo (D8)** | Se para en 80 ± 10 cm |
| 2:20 | **SWC al centro = ALT_HOLD.** Retroceder con el stick hasta la marca | — |
| 2:40 | Aterrizar y desarmar. **q** en AUD-05 | — |

- **Abortar en el acto** (SWC al centro y alejarse de la pared) si ocurre cualquiera de estas cosas:
  - EMERGENCIA en la pantalla;
  - pérdida del marcador de más de 1–2 s;
  - la lente cruza la línea de aborto;
  - oscilación;
  - cualquier duda.
- Si la caída es inevitable junto a la pared: **SWD abajo** (D11).
- **Tiempo máximo armado por batería: 4 min** [DEC 09/12], cronometrado por el tutor.
  - Es más corto que en la práctica porque sin Mission Planner no se ve el aviso de batería baja, y un aterrizaje automático junto a la pared es lo que se quiere evitar.
  - Medir con el multímetro entre vuelos (regla de 11,4 V, §7).
- **Terminado si:** 80 ± 10 cm mantenidos, o aborto limpio con la causa registrada.
- **Después:**
  - descargar el `.BIN`;
  - guardar el vídeo, `registro_failsafe_dryrun.txt` y el CSV fuera del repositorio;
  - escribir la entrada en `AUDITORIA_05`.
