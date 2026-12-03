# Fase 3 — Comunicaciones, controlador y arquitectura de órdenes

**Inicio:** 02/12/2026 · **Rama:** `Fase-3` · **Base:** Fase 2 cerrada (`AUDITORIA_02_VISION.md` §2.5, decisiones D-0 a D-5).

**Objetivo:** que AUD-05 aplique las decisiones de la Fase 2 y que la interfaz MAVLink/EKF quede definida contra ArduCopter 4.5.7, para probarla en la Fase 4.

Etiquetas: [OBS] hardware · [SITL] simulación · [SINT] prueba sintética · [CALC] calculado · [COD] leído del código o de la fuente · [DEC] decisión aprobada · [PROP] propuesta.

Pasos: P0 documento · P1 prueba desactualizada · P2 D-4 · P3 D-2 y D-5 · P4 D-1 · P5 R-10 · P6 R-38 · P7 R-06 · P8 SITL 4.5.7 (R-01, `system_status`) · P9 cierre. Orden: P1 → P2 → P3 → P4; P5 a P8 son independientes. Cada cambio de AUD-05 o `percepcion.py` se aprueba por separado.

## Resumen de la Fase 3 (cerrada el 03/12/2026)

| Paso | Resultado | Evidencia | § |
|---|---|---|---|
| P1 | Prueba desactualizada por D-0 corregida (SHA de la calibración oficial) | pytest [SINT] | 3.1 |
| P2 · D-4 | AUD-05 usa `percepcion.py`: sin copias propias ni calibración en el código; reloj `perf_counter` | `--test`, mutación, reproceso de 6 tomas idéntico a `procesar_offline` [SINT/OBS] | 3.2 |
| P3 · D-2, D-5 | `PERDIDA_VIDEO` y `RECHAZO_ANGULO` en `percepcion.py` | pytest 109/109, mutaciones; en vídeo real, D-2 elimina 11 Z erróneas (+10–12 cm) por interferencia y no da falsos positivos [SINT/OBS] | 3.3 |
| P4 · D-1 | Tolerancia de 0,5 s por tiempo (≈13 fotogramas perdidos) con orden 0 y sin publicar pose; historial de poses conservado; `TIMEOUT_POSE_EXTERNA_S` = 0,5 s | `--test` 49/49, 4 mutaciones; 0 cortes en las 19 tomas estáticas, frente a 2–13 antes [SINT/CALC] | 3.4 |
| P5 · R-10 | `VISO_TYPE` exigido = 1 (MAVLink; 3 es VOXL); tabla de parámetros EKF/VISO | Fuente 4.5.7 [COD] | 3.5 |
| A-12 | Altura del barómetro (decidida); guiñada brújula o visión → se decide en la Fase 4 (el marcador no se ve desde el despegue) | Fuente; visibilidad calculada; ruido de la guiñada visual 0,13–0,40° [COD/CALC/OBS] | 3.6 |
| P6 · R-38 | PC → dron ≈ 0,1–0,3 %, dron → PC ≈ 0,8–1,3 %, RTT mediano ~50 ms; duplicados solo en la bajada; la carga de AUD-05 (~67 % del enlace) no empeora | Banco ESP8266 [OBS] | 3.7 |
| P7 · R-06 | Desenchufar el receptor USB no bloquea `cap.read()` (`ret=False` en 47 ms): no hace falta hilo de captura | Banco [OBS] | 3.8 |
| P8 | R-01 (3527) confirmado en SITL 4.5.7 (7/7); `system_status`: CRITICAL con failsafes, STANDBY posado, ACTIVE en vuelo → A-15 mitigado; los umbrales de batería de 4S dejarían a AUD-05 sin control | SITL 4.5.7 + Mission Planner [SITL] | 3.9 |

**Decisiones de la autora en esta fase [DEC]:** D-1 medido por tiempo; durante el hueco de D-1 se conserva el historial de poses y no se publican poses inventadas; D-2 y D-5 en `percepcion.py`; `VISO_TYPE=1`; altura del EKF del barómetro; guiñada tras el SITL de la Fase 4; P8 con SITL 4.5.7 + Mission Planner y la prueba de guiñada en la Fase 4 (delegadas en el asistente).

**Archivos:** AUD-05 y `percepcion.py` (aprobados paso a paso), `test_percepcion.py`, `requirements.txt` (dronekit y pymavlink), herramientas nuevas `f3_reproducir_aud05.py`, `f3_enlace.py`, `f3_estado.py`, `f3_sitl_wsl.sh` y `f3_sitl_failsafes.parm`; vigilante en `c3_opencv_perdida_video.py`; IP de WSL admitida en `sitl_consigna_aud05.py`; `.gitattributes` (LF para WSL). La tabla §18 y §19 de AUDITORIA_01_ESTADOS están actualizadas.

**Pasa a la Fase 4 (SITL y banco reproducibles):** integración AUD-05 + SITL con las grabaciones; elegir la guiñada (brújula frente a visión con cambio de fuente SWD) despegando sin marcador; comportamiento del EKF durante el hueco de D-1 y con valores atípicos de guiñada; umbral de D-2 con movimiento; dudas del origen del EKF (AUDITORIA_01_REQUISITOS §14); riesgo residual de R-38 (rachas de hasta 0,8 s).

**Pasa a la Fase 5 (configuración, antes de volar):** batería (medida y umbrales de 3S: también necesarios para que AUD-05 tenga control), `VISO_TYPE=1` y `EK3_SRC1_*`, brújula (calibración in situ, *compassmot*, `COMPASS_USE`), deriva del barómetro (5 min en banco), `VISO_DELAY_MS` (retardo de vídeo sin medir), RTL sin mando en CH7 (A-13), `ARMING_CHECK=0` (R-34).

**No demostrado:** nada de esta fase se ha probado en vuelo ni con la Pixhawk dando órdenes. Los resultados SITL no son del dron real.

## 3.0 Estado de partida (02/12/2026)

| Elemento | Dato | Etiqueta |
|---|---|---|
| Git | `Fase-3` creada desde `main` (`7f3b355`, merge del PR #1) | [OBS] |
| Calibración | `calibracion_runcam.npz` SHA `fa1d5267…` (D-0); antigua `929a1803…` | [OBS] |
| AUD-05 `--test` | 45/45 (el documento de la Fase 1 decía 43/43: se añadieron pruebas después) | [SINT] |
| pytest | 86/87: `test_calibracion_real_y_fallo_sin_respaldo` esperaba la fx de la calibración antigua (prueba desactualizada por D-0) → P1 | [SINT] |
| DroneKit / pymavlink | Instalados en Anaconda; no figuran en `requirements.txt` → P9 | [OBS] |
| SITL WSL | Ubuntu-24.04, `~/src/ardupilot` en `Copter-4.5.7`, binario `build/sitl/bin/arducopter`; no ejecutado todavía | [OBS] |

### Hallazgos al revisar el código (antes de tocarlo)

| # | Hallazgo | Líneas AUD-05 | Efecto | Paso |
|---|---|---|---|---|
| H-1 | D-1 depende de más puntos que `TIMEOUT_POSE_EXTERNA_S`: la publicación exige 10 válidos consecutivos y el historial de poses se borra con un solo fotograma sin publicar; las poses caen por debajo de 10 y se pierde la disponibilidad | 446, 958, 983, 1007, 1278, 1282–1285, 2604–2605 | Con solo cambiar el tiempo, el primer hueco seguiría enclavando `DISPONIBILIDAD_PERDIDA_EN_CONTROL` | P4 |
| H-2 | Durante un hueco en control se ordena una velocidad decreciente (`factor_visibilidad`), no 0 | 1094–1096 | Contrario a D-1 | P4 |
| H-3 | El detector de AUD-05 no usa `CORNER_REFINE_SUBPIX`, el de `percepcion.py` sí; el Kalman de AUD-05 usa el `dt` del ciclo, no el tiempo entre medidas | 71–88, 1267 | La precisión medida en la Fase 2 (con `percepcion.py`) no corresponde hoy a AUD-05 | P2 |
| H-4 | `GestorPercepcion` exige 10 válidos tras cualquier pérdida (DEGRADADA → VALIDACION) | `percepcion.py` 284–295 | AUD-05 debe tomar de `percepcion` la medida por fotograma y decidir con su propia FSM; si no, D-1 no se cumple | P2 |
| H-5 | AUD-05 exige `VISO_TYPE=3`; en la fuente de `Copter-4.5.7` (`AP_VisualOdom.cpp`, `@Values: 0:None,1:MAVLink,2:IntelT265,3:VOXL(ModalAI)`) el valor para MAVLink es 1 | 885 | [COD] Corrección aprobada [DEC]: exigir 1; la placa se cambia en la Fase 5 | P5 |

Decisiones de la autora para esta fase (02/12/2026) [DEC]:
- Durante el hueco tolerado de D-1 (≤ 0,5 s) se conserva el historial de poses y la publicación se reanuda sin exigir 10 fotogramas nuevos. **Durante el hueco no se publica ninguna pose al EKF:** solo medidas reales.
- D-2 y D-5 se implementan en `percepcion.py`.
- `VISO_TYPE` exigido en el código = 1 (MAVLink).

## 3.1 P1 — Prueba desactualizada por D-0

`test_percepcion.py::test_calibracion_real_y_fallo_sin_respaldo` comprobaba `fx = 315.73` (calibración antigua). Ahora comprueba que se carga la calibración oficial por su SHA-256 (`fa1d5267…`), que es lo que define D-0. Sin cambios en `percepcion.py`.

**Resultado:** pytest 87/87 (02/12/2026) [SINT].

## 3.2 P2 — D-4: AUD-05 usa `percepcion.py` (02/12/2026)

### Cambio en AUD-05

| Antes | Ahora |
|---|---|
| Copias propias de detector (sin `CORNER_REFINE_SUBPIX`), selección de ID, `ValidadorVisual` (salto fijo de 40 cm) y `FiltroKalmanCinematico` (con el `dt` del ciclo) | `percepcion.ProcesadorVision`: detección con refinado subpíxel, validación MRE ≤ 8 px / 20–250 cm / salto ≤ 1200 cm/s·dt (40 cm a 30 FPS), Kalman con el tiempo real entre fotogramas. AUD-05 toma de cada fotograma `r.valida`, `r.z`, `r.rvec`, `r.x/y/z` (pose al EKF) y `r.z_est` (control) |
| `MTX_RUNCAM_CALIBRADA` / `DIST_RUNCAM_CALIBRADA` (calibración antigua escrita en el código) como respaldo y en las pruebas | Retiradas. `cargar_calibracion_optica()` usa `percepcion.cargar_calibracion` sobre `calibracion_runcam.npz`; sin `.npz` válido no hay respaldo y `main()` no arranca. El motivo registrado incluye el SHA-256 |
| `ejecutar_paso_logico` y `ejecutar_ciclo_control_integrado` recibían Kalman, validador, matrices, puntos 3D, detector, ID y distancia anterior | Reciben el `procesador`. La FSM, la disponibilidad, la publicación al EKF y el control no cambian |
| Reloj del bucle `time.monotonic()` | `time.perf_counter()`. En Windows `time.monotonic()` avanza a saltos de 15,6 ms: en C3, 6 de 5038 lecturas consecutivas tenían la misma marca de tiempo [OBS], y `percepcion` rechaza un tiempo no creciente (contaría como pérdida). El código anterior lo ocultaba con un `dt` mínimo de 1 ms |

Cambios de comportamiento que conviene conocer:
- **Rechazo en VALIDACION:** `percepcion` descarta la referencia entera (filtro incluido) ante cualquier rechazo durante la validación; antes el Kalman de AUD-05 conservaba el valor. Es más conservador. (UT-13c adaptada.)
- **Hueco breve:** el filtro de `percepcion` predice durante la pérdida (hasta 0,5 s) y se reinicia con la primera medida al recuperar. El control hoy sigue enclavando al primer fotograma perdido (D-1 se aplica en P4).
- **Pose rechazada:** si `calcular_pose_externa_ned` rechaza la orientación, el fotograma no cuenta como visión para la FSM, como antes, aunque `percepcion` ya haya filtrado esa medida.

### Pruebas

| Prueba | Resultado | Etiqueta |
|---|---|---|
| AUD-05 `--test` (pruebas adaptadas a la nueva interfaz; UT-18 sustituida por la prueba de D-4: sin copias locales y el ciclo entrega exactamente la medida y la estimación de `percepcion`) | 45/45 | [SINT] |
| Mutación: AUD-05 altera en 0,01 cm la estimación de `percepcion` | Detectada (UT-18d) | [SINT] |
| pytest `test_percepcion.py` | 87/87 | [SINT] |
| `herramientas/f3_reproducir_aud05.py` sobre las 6 tomas frontales d071–d140, comparado con `calnueva_*/registro.csv` (`procesar_offline`, calibración D-0) | 1804 fotogramas; 0 discrepancias de validez; \|ΔZ\| y \|ΔZ_est\| ≤ 0,00005 cm (redondeo del CSV) | [OBS] vídeo grabado + reproceso |
| Prueba de humo de `main()` en una copia fuera del repositorio: vehículo simulado en ALT_HOLD, vídeo d110 como cámara, 60 fotogramas y después `cap.read` falso | Calibración D-0 cargada; 60/60 fotogramas OK; 11 `VISION_POSITION_ESTIMATE` y 10 `VISION_SPEED_ESTIMATE` construidos con pymavlink; `FALLO_CAMARA` y cierre correctos; ninguna orden de movimiento | [SINT] |
| Línea base para P4: `--modo GUIDED` (selección y disponibilidad simuladas) con el código actual | d110: 2, a30: 4, a30v2: 13 enclavamientos `PERDIDA_VISION_EN_CONTROL` en 10 s; coincide con la columna N = 0 de la tabla 2.4 | [CALC] sobre vídeo grabado |

Nota para P4: los tiempos de los CSV de `f2_grabar.py` también se tomaron con `time.monotonic()` y están cuantizados a ~15,6 ms; para contar cortes se usan los tiempos nominales de 30 FPS, como en la Fase 2.

**Nueva herramienta:** `herramientas/f3_reproducir_aud05.py VIDEO [--fps 30 | --tiempos-csv CSV] [--modo ALT_HOLD|GUIDED] [--comparar registro.csv] [--salida CSV]`. Nunca conecta ni transmite.

## 3.3 P3 — D-2 y D-5 en `percepcion.py` (02/12/2026)

### Cambio
| Decisión | Implementación en `percepcion.py` | Motivo registrado |
|---|---|---|
| D-2, pérdida de vídeo | `ProcesadorVision._observar`: antes de detectar, gris medio < 60 **o** diferencia media absoluta con el fotograma anterior > 20 → no se detecta; cuenta como observación no válida (pérdida para D-1). Umbrales configurables (`gris_min`, `dif_max`) | `PERDIDA_VIDEO (gris …, dif …)` |
| D-5, ángulo | `ValidadorVisual.auditar(..., x=)`: atan(\|x\|/z) > 25° → rechazo. Se comprueba después de MRE y rango y antes del salto. `ProcesadorVision` pasa la `x` de `solvePnP` | `RECHAZO_ANGULO (…deg)` |

AUD-05 no cambia de lógica: recibe el rechazo como fotograma no válido. Solo se cambió el fondo de su fotograma sintético de prueba de negro a gris 128 (un fotograma negro es ahora `PERDIDA_VIDEO`). `procesar_offline.py` no se ha modificado y aplica D-2 y D-5 automáticamente; el detalle va en la columna `motivo`.

### Pruebas sintéticas
| Prueba | Resultado | Etiqueta |
|---|---|---|
| pytest: 22 pruebas nuevas (imagen oscura sin detección, ruido con gris normal y diferencia alta, transición ruido → imagen descartada y recuperación al fotograma siguiente, movimiento lento no es pérdida, la pérdida degrada la referencia, umbrales inválidos, ángulo en el validador (límite 46,6 cm a 100 cm) y en la cadena con verdad conocida 0–35°) | 109/109 | [SINT] |
| Mutaciones: D-2 desactivado / D-5 desactivado | 4 y 5 pruebas fallan: detectadas | [SINT] |
| AUD-05 `--test` | 45/45 | [SINT] |

### Efecto sobre los datos de la Fase 2 (mismos vídeos y tiempos, D-2 y D-5 activados frente a desactivados)
| Toma | Válidos sin D-2/D-5 → con D-2/D-5 | `PERDIDA_VIDEO` | `RECHAZO_ANGULO` | Observación |
|---|---|---|---|---|
| d071, d080, d093, d125, d140, a15, a30, a45, a30v2, a15v2 (×2), a00v2 (300) | sin cambios | 0 | 0 | Sin falsos positivos en imagen limpia |
| perd (oclusión con la mano) | 839 → 839 | 0 | 0 | La oclusión no se confunde con pérdida de vídeo (diferencia máx. 7,0) |
| d110 | 296 → 292 | 8 | 0 | Hay un fallo de vídeo real en la toma (gris mín. 40,5); se descartan 4 medidas correctas (desv. ≤ 0,3 cm) de los fotogramas afectados |
| a45v2 (193013) | 34 → 22 | 46 | 0 | **11 de las 12 medidas descartadas eran erróneas, +10 a +12 cm sobre la mediana**, y habían superado MRE, rango y salto |
| a45v2 (193146) | 164 → 160 | 18 | 0 | 1 medida errónea (+10,9 cm) y 3 correctas descartadas |
| a00v2 (301) | 118 → 118 | 12 | 0 | Interferencia, sin detecciones válidas en esos fotogramas |
| bizq (centro a ~26°), bder (~45°), bizqv2 (~47°) | 300 / 289 / 289 → 0 | 0–6 | todos | Efecto previsto de D-5: con 25°, la toma a ~26° queda fuera por poco |

Capturas sueltas de C3 (sin fotograma anterior, solo gris medio): las 18 con gris < 60 → `PERDIDA_VIDEO`; las 30 de imagen, no. [OBS] datos grabados + reproceso.

**Conclusión de P3:** D-2 y D-5 están implementados y probados. En los datos reales, D-2 no da falsos positivos en imagen limpia ni con oclusión. Además, elimina medidas erróneas de unos 10 cm producidas por la interferencia, que los filtros anteriores dejaban pasar. A cambio, descarta algunas medidas correctas en los fotogramas de transición, que pasan a contar como pérdida dentro de D-1. Queda pendiente: el umbral de diferencia (20) se fijó en estático y debe comprobarse con movimiento real en la Fase 4.

## 3.4 P4 — D-1: tolerancia de 0,5 s a la pérdida de visión en CONTROL_ACTIVO (02/12/2026)

### Cambio en AUD-05
| Punto | Antes | Ahora |
|---|---|---|
| `FSM_Seguridad.actualizar` | Un fotograma no válido en control → EMERGENCIA `PERDIDA_VISION_EN_CONTROL` | Se tolera mientras pasen < 0,5 s desde la última medida válida (`TIMEOUT_EMERGENCIA_S`); al llegar a 0,5 s → EMERGENCIA `PERDIDA_VISION_EN_CONTROL (t s)`. La disponibilidad se sigue vigilando durante el hueco. Una pausa sin hueco previo sigue siendo `WATCHDOG_FSM`. Nueva propiedad `en_hueco_vision` |
| Consigna en el hueco | Velocidad decreciente (`factor_visibilidad`) con la estimación | **0** en cada fotograma sin medida válida; nunca la predicción ni una pose antigua. Al volver la medida, consigna normal sin nueva validación |
| `TIMEOUT_POSE_EXTERNA_S` | 0,25 s | = `TIMEOUT_EMERGENCIA_S` (0,5 s): el publicador reinicia su historial solo con huecos ≥ 0,5 s |
| Historial de poses (ciclo) | Se borraba en cuanto un fotograma no se publicaba | Se conserva en el hueco tolerado de CONTROL_ACTIVO. Durante el hueco **no se publica nada** al EKF; al volver la medida se publica la pose real, y la velocidad se deriva de dos poses reales separadas por el hueco |
| `main()` | Borraba también el historial si no había Z (duplicado) | Lo gestiona solo el ciclo. La pantalla y el registro muestran `CONTROL_ACTIVO (HUECO x s)` |

**Precisión sobre D-1 [DEC 02/12/2026: se mantiene por tiempo].** La tolerancia se aplica por tiempo: 0,5 s desde la última medida válida, el mismo criterio con que `percepcion` caduca la referencia. A 29–30 FPS, el fotograma que llega a los 0,5 s ya enclava aunque sea válido. Por tanto, el hueco máximo tolerado es de **13 fotogramas perdidos** (la medida vuelve a los ~0,48 s), no de 15. El texto de D-1 dice «0,5 s (15 fotogramas)»; las dos formulaciones difieren en uno o dos fotogramas.

### Pruebas
| Prueba | Resultado | Etiqueta |
|---|---|---|
| AUD-05 `--test`: 4 pruebas nuevas F3-D1 (huecos de 1, 3 y 13 fotogramas con orden 0, sin publicar al EKF ni borrar el historial, y reanudación inmediata del control y de la publicación; 15 fotogramas → EMERGENCIA sin reanudación hasta el piloto; disponibilidad vigilada en el hueco; `PERDIDA_VIDEO` cuenta como hueco). Adaptadas a D-1: UT-01, 02, 09, 10 (ahora límite 0,49/0,50 s), 13, publicador y F1-R05 | 49/49 | [SINT] |
| Mutaciones: M1 sin tolerancia / M2 consigna con la predicción / M3 borrar historial en el hueco / M4 `TIMEOUT_POSE_EXTERNA_S` = 0,25 | 8 / 6 / 4 / 2 pruebas fallan: todas detectadas | [SINT] |
| pytest `test_percepcion.py` | 109/109 | [SINT] |
| `f3_reproducir_aud05.py --modo GUIDED` sobre las 20 tomas de la Fase 2 | **0 enclavamientos** en todas las tomas estáticas (antes: d110 2, a30 4, a30v2 13). Toma de oclusión con la mano: 1 enclavamiento (hueco de 0,50 s). Coincide con la columna N = 15 de la tabla 2.4 | [CALC] sobre vídeo grabado |
| Prueba de humo de `main()` (copia fuera del repositorio, vehículo simulado en ALT_HOLD) | Sin errores; 10 poses publicadas al EKF simulado | [SINT] |

**Pendiente de la Fase 4 (SITL):** comprobar que el EKF tolera 0,5 s sin pose externa con velocidad ordenada 0 (nota de AUDITORIA_02 §2.5) y cómo reacciona al recibir la velocidad derivada a través del hueco.

## 3.5 P5 — R-10: interfaz de visión externa con el EKF3 de 4.5.7 (02/12/2026)

Fuente: `~/src/ardupilot` en `Copter-4.5.7` (WSL), `AP_VisualOdom*.cpp`, `AP_NavEKF_Source.cpp` y `GCS_Common.cpp` [COD]. La placa no se ha tocado: los cambios de parámetros son de la Fase 5 y los hace la autora.

### Cambio en AUD-05
`verificar_configuracion_ekf_externa` exigía `VISO_TYPE=3`. Ahora exige **`VISO_TYPE=1` (MAVLink)** [DEC]. Motivo, según la fuente: `0:None, 1:MAVLink, 2:IntelT265, 3:VOXL(ModalAI)`. Con 2 o 3 se crea `AP_VisualOdom_IntelT265`, que realinea la guiñada y la posición del sensor con el AHRS, las rota y gestiona los saltos de la cámara VOXL. Con 1 se crea `AP_VisualOdom_MAV`, que pasa la pose tal cual al EKF (`writeExtNavData`). Es lo que corresponde a AUD-05, que publica la pose del cuerpo ya en NED. Prueba: F1-DISPONIBILIDAD con un caso nuevo, `VISO_TYPE=3` → no disponible; `--test` 49/49; la mutación que vuelve a exigir 3 se detecta.

### Parámetros que requiere la visión externa
| Parámetro | AUD-05 exige | Placa (`.param` 25/11) | Notas de la fuente 4.5.7 |
|---|---|---|---|
| `VISO_TYPE` | 1 | **0** | 1 = MAVLink. Requiere reinicio de la placa |
| `VISO_POS_X/Y/Z` | 0 | (no aplica con 0) | AUD-05 ya traslada la pose de la cámara al origen del cuerpo (`AUD05_CAMARA_OFFSET_*`); si se rellenaran también aquí, el offset se aplicaría dos veces |
| `VISO_ORIENT` | no se comprueba | — | 0 = Forward (por defecto). AUD-05 publica la orientación del cuerpo, no la de la cámara |
| `VISO_DELAY_MS` | no se comprueba | — | Por defecto 10 ms (rango 0–250). El retardo real (vídeo analógico, captura y proceso) **no está medido**: pendiente |
| `VISO_POS_M_NSE` / `VISO_YAW_M_NSE` / `VISO_VEL_M_NSE` | no se comprueban | — | Por defecto 0,2 m / 0,2 rad / 0,1 m/s. AUD-05 no envía covarianza útil (NaN, o nada con MAVLink 1, R-30): la fuente usa entonces el mínimo, es decir, estos valores. El ruido medido en la Fase 2 (0,03–0,12 cm en Z) es mucho menor, pero no incluye el vuelo |
| `VISO_QUAL_MIN` | no se comprueba | — | Por defecto 0. El mensaje entra con calidad 0, así que se usa siempre |
| `EK3_SRC1_POSXY` | 6 | **3** (GPS) | 6 = ExternalNav |
| `EK3_SRC1_VELXY` | 6 | **3** | AUD-05 publica `VISION_SPEED_ESTIMATE` |
| `EK3_SRC1_POSZ` | **1** (A-12, §3.6) | 1 (baro) | Barómetro. Deriva de más de 3 m respecto al arranque en una sesión de banco larga (Fase 1); la que importa es la de un vuelo (se pone a cero al armar): medir en la Fase 5 |
| `EK3_SRC1_VELZ` | 6 | **3** | |
| `EK3_SRC1_YAW` | 1 o 6 (A-12, §3.6) | 1 (brújula) | Se decide tras probar las dos opciones en SITL (Fase 4) |
| `EK3_SRC_OPTIONS` | no se comprueba | 1 (FuseAllVelocities) | Revisar en la Fase 5 junto con la fuente de velocidad |
| Origen del EKF | — | — | Sin GPS hay que fijarlo (`SET_GPS_GLOBAL_ORIGIN` o Mission Planner): ver AUDITORIA_01_REQUISITOS §14. AUD-05 no lo envía |

Relacionados, ya documentados y sin cambios: `ARMING_CHECK=0` (R-34), batería (R-37, R-53), RTL sin mando en CH7 (A-13) y R-42 (el EKF puede dar posición válida unos 7–10 s sin visión).

**Pendiente:** medir el retardo de la cadena de vídeo para `VISO_DELAY_MS` (Fase 4 o 5). Las fuentes de Z y de guiñada se decidieron después (§3.6). La fusión real se comprueba en SITL (Fase 4) y después en la placa.

## 3.6 A-12: fuentes de altura y guiñada del EKF (03/12/2026)

**Montaje de vuelo previsto (autora, 03/12/2026):** la prueba final será en la universidad. El dron despega del suelo a 120 cm de la pared; el centro del marcador está a 1,5 m de altura (coincide con `ALTURA_CENTRO_ARUCO_M = 1.5` y cierra la duda nº 4 de `00_TRANSICION_CHAT.md`). El piloto asciende y después la visión lo acerca a 80 cm.

**Decisión de la autora [DEC 03/12/2026]:**
- **Altura: barómetro (`EK3_SRC1_POSZ=1`).** Está disponible desde el suelo, y la visión solo daría altura con el marcador a la vista. AUD-05 no controla la altura, que corresponde al piloto o a AltHold.
- **Guiñada: se decide después de probar en SITL (Fase 4)** las dos opciones. AUD-05 admite `EK3_SRC1_YAW` = 1 o 6 hasta entonces.
  - *Brújula + rumbo medido in situ* (propuesta del asistente): disponible desde el suelo. El rumbo de pared se mide con la propia Pixhawk: dron en el punto de despegue mirando a la pared, rumbo H en Mission Planner, y `AUD05_RUMBO_NORMAL_PARED_DEG = (H + 180) mod 360`, porque la normal +X de la pared apunta hacia el dron. Requiere calibrar la brújula en el lugar y hacer *compassmot* (`COMPASS_MOT_*` = 0 en el `.param`). Un error de ~5° desvía ~3,5 cm lateralmente en los 40 cm de aproximación.
  - *Visión con cambio de fuente:* conjunto 1 (brújula + barómetro) para despegar y conjunto 2 (visión) activado con SWD (CH6, `RC6_OPTION=0`, libre) cuando se ve el marcador. Implica un salto de guiñada al cambiar y más parámetros.
  - La propuesta inicial (guiñada de la visión desde el principio) **se descarta**: el marcador no se ve desde el suelo y el EKF no tendría guiñada al despegar.

Recordatorio conceptual: los PID de la Pixhawk (posición → actitud → tasa → mezclador) controlan contra la estimación del EKF; `EK3_SRC1_*` solo elige de qué sensor sale cada estimación. AUD-05 no ordena guiñada (máscara 3527): la Pixhawk mantiene la estimada.

**Cambio en AUD-05:** `verificar_configuracion_ekf_externa` exige `EK3_SRC1_POSZ=1` (antes 1 o 6) y admite `EK3_SRC1_YAW` = 1 o 6 (rechaza otras, p. ej. 2 = GPS). Prueba: F1-DISPONIBILIDAD; `--test` 49/49 [SINT].

**Rumbo de pared (`AUD05_RUMBO_NORMAL_PARED_DEG`):** con guiñada de la visión es una convención (por ejemplo, 0), sin medida. Con brújula se mide en cada sitio (casa o universidad) como se indica arriba. El método no cambia entre lugares; solo el valor.

### Visibilidad del marcador en el montaje previsto [CALC] con la calibración D-0
Campo de visión real ±44,7° en vertical (con distorsión); margen de 3° en los bordes; dron nivelado; marcador de 35,8 cm centrado a 1,5 m.

| Distancia cámara–pared | Altura de la cámara con el marcador entero visible |
|---|---|
| 1,20 m (despegue) | 0,61–2,39 m |
| 1,00 m | 0,79–2,21 m |
| 0,80 m (referencia) | 0,97–2,03 m |

- Desde el suelo no se ve: el centro del marcador queda a 49° por encima del eje. La posición horizontal de la visión empieza cuando aparece el marcador; Stabilize y AltHold no la necesitan.
- **D-5 solo limita el ángulo horizontal.** Con la cámara baja, el marcador queda muy por encima del eje (37° a 0,6 m de altura y 1,2 m de distancia); en horizontal, ángulos así sobreestimaban la Z (+4 % a 45°). **Norma operativa [PROP]:** pasar a GUIDED con la cámara cerca de la altura del marcador (≈1,2–1,8 m). [PROP] Valorar extender D-5 al ángulo vertical (requiere decisión de la autora).
- D-5 lateral: ±56 cm a 1,20 m; ±37 cm a 0,80 m.

### Ruido de la guiñada visual (reproceso de los vídeos de la Fase 2) [OBS] vídeo grabado + [CALC]
Es la guiñada que AUD-05 publicaría (`calcular_pose_externa_ned`, marcador fijo y cámara fija).

| Tomas | Desv. típica | Rango p2–p98 | Observación |
|---|---|---|---|
| d071–d140 (frontal, limpia) | 0,14–0,40° | 0,6–1,6° | Ruido muy inferior al `VISO_YAW_M_NSE` por defecto (0,2 rad = 11,5°) |
| a15, a30, a45, a30v2 (marcador girado, limpia) | 0,13–0,26° | 0,5–1,0° | |
| a15v2, a45v2 (brillo o interferencia) | 0,15–0,97° | 0,6–2,7° | |
| perd (oclusión con la mano) | 1,17° | 2,6° | 2 de 839 fotogramas válidos con la guiñada desviada +12° y +21°, con la Z correcta (ΔZ ≤ 1,4 cm, MRE 1,5 y 4,5 px) |

- Solo es **ruido**: la exactitud absoluta del ángulo sigue sin validar (Fase 2: no hay referencia angular fiable).
- **Los filtros de Z no protegen la guiñada.** Hubo valores atípicos aislados durante la oclusión parcial (6 de unos 1100 fotogramas en las tomas difíciles con más de 3° de desviación; ninguno en las limpias). [PROP] Comprobar en SITL (Fase 4) si las puertas de innovación del EKF (`EK3_YAW_I_GATE`) los rechazan. Si no, valorar un filtro de salto de guiñada en `percepcion.py`, análogo al de Z. No se implementa ahora.

### Origen del EKF
El procedimiento de la etapa anterior (Mission Planner, *Set EKF Origin Here*, cerrar Mission Planner y arrancar Python) está analizado en AUDITORIA_01_REQUISITOS §14, con sus dudas abiertas (persistencia, necesidad para GUIDED, reparto del puerto 14550 y failsafe GCS). Se resuelven en SITL (P8 / Fase 4), no aquí.

### Pruebas añadidas a fases posteriores
- **Fase 4 (SITL):** guiñada de brújula frente a visión con cambio de fuente (SWD), con despegue sin marcador visible: alineación y saltos de guiñada al aparecer el marcador, innovaciones y avisos; valores atípicos de guiñada frente a las puertas del EKF; dudas de §14.
- **Fase 5 (banco, dron desarmado):** deriva del barómetro durante 5 minutos con el dron quieto. Calibración de la brújula y *compassmot* en el lugar de vuelo (si se elige brújula) y decidir `COMPASS_USE`.

## 3.7 P6 — R-38: pérdida PC → dron y enlace sin acuse (03/12/2026)

### Herramienta `herramientas/f3_enlace.py`
Solo transmite HEARTBEAT (1 Hz), TIMESYNC y una petición de telemetría `REQUEST_DATA_STREAM` (4 Hz, como DroneKit). Nunca envía consignas, no arma y no cambia de modo ni parámetros. Si ve el vehículo armado, se detiene.

| Medida | Cómo | Fuente 4.5.7 [COD] |
|---|---|---|
| Pérdida ida y vuelta y RTT | Peticiones TIMESYNC (`tc1 = 0`); ArduPilot responde con el mismo `ts1` | `GCS_MAVLINK::handle_timesync`; si falta hueco en su búfer de salida, no responde (cuenta como pérdida) |
| Pérdida dron → PC | Huecos en el número de secuencia MAVLink | — |
| Pérdida PC → dron (estimada) | 1 − (1 − p_ida y vuelta) / (1 − p_dron→PC) | Supone que la respuesta se pierde en la vuelta como el resto del tráfico |
| Carga de subida como AUD-05 | `--carga-hz`: TIMESYNC de relleno (`tc1 = 1`, `ts1 = 1`) que ArduPilot descarta sin responder | `handle_timesync`: `tc1 != 0` y `ts1 != sent_ts1` → `return` |

Comprobado en la fuente: la petición de telemetría **no guarda parámetros**; en Copter, `persist_streamrates()` es `false`, así que solo cambia las tasas en memoria. Dato de la placa: `SR1_*` = 0 en todos los flujos (`.param` 25/11). Sin una petición de la estación de tierra, el dron apenas envía telemetría por el ESP8266.

### Capacidad del enlace [CALC]
- AUD-05 a 30 Hz con MAVLink 1 (R-30): consigna 61 B + pose 40 B + velocidad 28 B = **129 B/ciclo = 3870 B/s** hacia el dron.
- `SERIAL1_BAUD=57` (57 600 baudios) ≈ 5760 B/s por sentido: **~67 % de ocupación en la subida**.
- Con MAVLink 2 serían 261 B/ciclo = 7830 B/s, que no cabrían.
- Bajada con telemetría a 4 Hz: ~3,4 kB/s en SITL (≈ 60 %).

### Comprobación en SITL 4.5.7 (WSL, desarmado, sin órdenes) [SITL]
| Ensayo | TIMESYNC | RTT mediana / p99 / máx | Dron → PC | Tráfico subida / bajada |
|---|---|---|---|---|
| 30 Hz, 30 s (WSL) | 900/900 | 3,4 / 19,4 / 23,1 ms | 0 % | 808 / 4211 B/s |
| 30 Hz, 20 s (Windows → IP de WSL) | 600/600 | 4,0 / 19,7 / 25,3 ms | 0 % | 784 / 4123 B/s |
| 30 Hz + relleno 131 Hz, 30 s | 900/900; relleno 3930 enviados, **0 respondidos** | 3,5 / 16,8 / 26,2 ms | 0 % | 3387 / 4213 B/s |

Solo valida la herramienta: el enlace del SITL es TCP local y no representa el ESP8266. Incidencia: el SITL lanzado en segundo plano desde Windows terminaba al recibir una conexión por `localhost`. Funciona arrancado con la entrada estándar desde `/dev/null` y conectando por la IP de WSL.

### Banco 1 (03/12/2026, autora): ESP8266, dron desarmado y sin hélices, Mission Planner cerrado [OBS]
Registros: `resultados/f3_enlace_20261203_112307_*` (reposo) y `..._113053_*` (carga).

| Ensayo (300 s) | Pérdida ida y vuelta | Rachas de pérdida (1 / 2–3 / 4–14 / ≥ 15) | Racha máx. | RTT mediana / p90 / p99 / máx | Subida / bajada |
|---|---|---|---|---|---|
| 1. Reposo, 30 Hz | **2,03 %** (183/9000) | 25 / 29 / 11 / 1 | 26 (0,87 s) | 50 / 124 / 165 / 689 ms | 855 / 4071 B/s |
| 2. Carga de AUD-05 (30 Hz + relleno 145 Hz) | **0,87 %** (78/9000) | 14 / 16 / 6 / 0 | 7 (0,23 s) | 60 / 137 / 173 / 240 ms | 3413 / 4423 B/s |

- La carga de subida equivalente a AUD-05 (3,4 kB/s, el 88 % de la objetivo) **no aumentó** la pérdida. La pérdida no parece limitada por capacidad a este nivel.
- Pérdida por minuto, ensayo 1: 1,2 / 1,0 / 4,1 / 1,7 / 2,2 %; ensayo 2: 1,4 / 1,2 / 0,5 / 1,1 / 0,2 %. Es variable.
- Latencia: el retardo típico de una orden es del orden de la mitad del RTT (~25–30 ms; p99 ~85 ms) [CALC, suponiendo simetría].
- **«Dron → PC 62–68 %» y «PC → dron −159 / −213 %» no son válidos.** Era un defecto de la herramienta: un paquete duplicado o atrasado contaba como ~254 perdidos. Indicio: llegaron 952 y 1134 TIMESYNC más que las respuestas emparejadas, cuando en SITL ArduPilot solo envió 2 peticiones propias en 20 s; probablemente son **respuestas duplicadas**. Corregido el mismo día: los duplicados y los atrasados se cuentan aparte y se guarda `_secuencia.csv`. Comprobado en SITL (0 perdidos, 0 duplicados). La pérdida dron → PC de referencia sigue siendo la de C2 (1,42 %, otra sesión).
- `SYS_STATUS.drop_rate_comm` = 0 todo el tiempo, como en C2.

### Banco 2 (03/12/2026, autora; mismo montaje, herramienta corregida) [OBS]
Registros: `resultados/f3_enlace_20261203_114943_*` (reposo) y `..._115447_*` (carga).

| Ensayo (300 s) | Ida y vuelta | Dron → PC (perdidos / recibidos) | **PC → dron (estimada)** [CALC] | Duplicados de bajada | RTT mediana / p99 / máx | Racha máx. ida y vuelta |
|---|---|---|---|---|---|---|
| 1. Reposo, 30 Hz | 1,34 % | **1,26 %** (487 / 38 160) | **0,09 %** | 3414 (8,9 %) | 48 / 160 / 599 ms | 23 (0,77 s) |
| 2. Carga de AUD-05 (3374 B/s de subida) | 1,11 % | **0,84 %** (328 / 38 814) | **0,28 %** | 3843 (9,9 %) | 56 / 162 / 302 ms | 6 (0,20 s) |

- **Duplicados: solo en la bajada.** Las 981 y 1164 respuestas TIMESYNC repetidas coinciden con los TIMESYNC de la misma secuencia (939 + 46 atrasados y 1129 + 46). Es el mismo paquete recibido dos veces (separación mediana de 0,4 ms), típico de los reintentos WiFi del ESP8266. ArduPilot nunca respondió dos veces a una misma petición: **no hay indicios de duplicación en la subida**. Para AUD-05 (DroneKit) un mensaje de telemetría repetido solo actualiza dos veces el mismo dato.
- **Huecos de bajada:** casi todos de 1 a 3 mensajes; máximo 51 (reposo) y 10 (carga). Rachas de ida y vuelta ≥ 15 (≥ 0,5 s): 1 en reposo, 0 con carga.
- Coherente con C2 (1,42 % de bajada, otra sesión) y con el banco 1 (ida y vuelta de 2,03 / 0,87 %).

### Conclusión de P6 (R-38)
- **Pérdida PC → dron ≈ 0,1–0,3 %** [CALC sobre OBS], en rachas cortas. La carga de AUD-05 no la aumenta.
- **Impacto en AUD-05:** la consigna se repite a 30 Hz, así que una orden perdida se sustituye a los ~33 ms. GUIDED mantiene la última recibida hasta `GUID_TIMEOUT = 3 s`. Con rachas de hasta ~0,2–0,8 s, en el peor caso medido la Pixhawk sigue con la orden anterior durante ese tiempo: a 0,30 m/s como máximo, ≤ 24 cm si la orden perdida fuera un 0 tras una consigna máxima. Es el mismo orden de magnitud que el margen de D-1 (≤ 15 cm en 0,5 s); queda como **riesgo residual aceptable a revisar en la Fase 4**, no se cambia código.
- **Retardo de una orden:** ~25–30 ms típico, ~80 ms al p99 (mitad del RTT, suponiendo simetría) [CALC].
- **Corte total del enlace:** AUD-05 lo detecta por el heartbeat (≥ 2 s, en la bajada) y el autopiloto por el failsafe de GCS (`FS_GCS_ENABLE=1`, 5 s, en la subida). El reparto del `SYSID_MYGCS` con Mission Planner queda en AUDITORIA_01_REQUISITOS §13.
- `SYS_STATUS.drop_rate_comm` sigue a 0: ArduPilot no informa de estas pérdidas. Para medirlas hace falta esta herramienta.
- **Estado de R-38:** medido. UDP sin acuse se mantiene, con el riesgo residual descrito.

## 3.8 P7 — R-06: ¿se bloquea `cap.read()` al desconectar el receptor USB? (03/12/2026)

### Qué haría AUD-05 en cada caso (lectura del código)
| Comportamiento de `cap.read()` al desenchufar | Respuesta de AUD-05 | Riesgo |
|---|---|---|
| Devuelve `ret=False` | EMERGENCIA `FALLO_CAMARA`, orden 0 si había enviado órdenes, y el programa termina (tabla §18, fila 7) | Cubierto |
| Devuelve imagen de ruido (`ret=True`) | D-2 → `PERDIDA_VIDEO`, que cuenta como hueco de D-1 (0,5 s) → EMERGENCIA | Cubierto (P3, P4) |
| Lanza una excepción | EMERGENCIA `EXCEPCION_BUCLE`, orden 0 y fin | Cubierto |
| **Se bloquea sin volver** | El bucle se congela: no se envían órdenes (ni el 0) y la FSM no corre. El heartbeat de DroneKit sigue en otro hilo, así que el failsafe de GCS **no** salta. La Pixhawk mantiene la última velocidad hasta `GUID_TIMEOUT = 3 s` y después se detiene. Hasta 0,9 m a 0,30 m/s. Solo el piloto (SWC) lo resuelve antes | **No cubierto** (R-06) |

C3 (30/11) no lo probó: apagar el emisor da ruido con `ret=True`, pero no se desconectó el USB (máximo `dt_lectura` 0,125 s).

### Herramienta
`herramientas/c3_opencv_perdida_video.py` con un vigilante añadido. Un hilo independiente avisa y registra cuando una llamada a `cap.read()` supera 0,5 s; si el bloqueo pasa de 20 s, guarda el resumen y termina el proceso (código 3). Las excepciones se registran sin abortar. Nuevo archivo `resultados/c3_bloqueos_<fecha>.txt`. Las medidas de C3 no cambian.

Prueba sintética (copia fuera del repositorio, cámara simulada) [SINT]: un bloqueo de 2 s se avisa mientras dura y se registra (2,05 s); 20 `ret=False` y 1 excepción se cuentan y la prueba sigue; un bloqueo indefinido termina el proceso a los 3 s (límite reducido para la prueba) con el resumen guardado.

### Prueba de la autora (03/12/2026): desenchufar y volver a enchufar el receptor Skydroid [OBS]
Montaje: receptor por USB (índice 0, MSMF, como AUD-05), dron emitiendo vídeo, sin hélices y desarmado. Registros: `resultados/c3_opencv_20261203_120906.csv` y `c3_bloqueos_20261203_120906.txt`; la autora conserva una grabación de pantalla (fuera del repositorio).

| Hecho | Resultado |
|---|---|
| Desenchufar (marca E1 a 20,2 s) | Última imagen a 21,109 s; primer `ret=False` a 21,156 s (**47 ms**). OpenCV avisa en cada lectura: `CvCapture_MSMF::grabFrame … can't grab frame. Error: -1072873822` |
| Lecturas fallidas | 3218, todas de ≤ 16 ms (resolución del reloj). **Ningún bloqueo** ni excepción |
| Lecturas de más de 0,5 s | Solo la primera, al abrir la cámara (0,67 s): arranque, no relacionada |
| Volver a enchufar (marca E2 a 46,2 s) | **No se recupera**: `ret=False` durante 26 s más, hasta el final (72,5 s). El objeto `VideoCapture` habría que cerrarlo y abrirlo de nuevo |
| Lecturas con imagen (antes) | Duración mediana 16 ms, máxima 79 ms |

### Conclusión de P7 (R-06)
- **Al desconectar el receptor, `cap.read()` no se bloquea: devuelve `ret=False` en < 50 ms.** Es el caso cubierto por AUD-05 (fila 7 de §18): EMERGENCIA `FALLO_CAMARA`, orden 0 si había enviado órdenes, y fin del programa. **No hace falta un hilo de captura**; AUD-05 no cambia.
- La falta de recuperación al volver a enchufar es coherente con esa política: tras un fallo de cámara se reinicia el programa (A-10).
- **Consecuencia operativa ya conocida:** al terminar AUD-05 deja de enviar heartbeat, y a los 5 s salta el failsafe de GCS (`FS_GCS_ENABLE=1`), salvo que Mission Planner siga conectado con el mismo `SYSID_MYGCS` (AUDITORIA_01_REQUISITOS §13). El piloto debe tomar el mando con SWC (fila 7 de §18).
- **Riesgo residual (R-06 / RQ-24):** solo se ha probado la desconexión del USB. Otros modos de fallo del controlador que sí bloquearan no están cubiertos, porque AUD-05 no tiene un vigilante independiente del bucle. No observado; no se implementa sin evidencia.
- **Estado de R-06:** probado en banco para la desconexión del receptor; sin bloqueo.

## 3.9 P8 — SITL 4.5.7: R-01 y `system_status` con failsafes (03/12/2026)

### Decisiones del asistente (delegadas por la autora)
- **Montaje:** SITL ArduCopter **4.5.7** (el firmware del dron) en WSL, con **Mission Planner** conectado por TCP. La autora arma, cambia de modo y despega como en el dron. MAVProxy no hace falta. El SITL de Mission Planner es 4.7.3 y ya se usó para R-01 (26/11).
- **Alcance de P8:** prueba 1 (R-01 con la máscara 3527 en 4.5.7) y prueba 2 (`system_status` con failsafes). La **prueba 3** (guiñada de la brújula frente a visión con cambio de fuente, despegando sin marcador) **pasa a la Fase 4**: necesita alimentar el SITL con poses visuales, que es la integración AUD-05 + SITL propia de esa fase.

### Predicción desde la fuente 4.5.7 [COD]
- `GCS_MAVLINK_Copter::vehicle_system_status()`: **CRITICAL** si `any_failsafe_triggered()` (radio, batería, GCS, EKF, terreno, ADSB o estima); si no, **STANDBY** si `land_complete` (posado); si no, **ACTIVE**.
- **Consecuencia para A-15:** AUD-05 exige `ACTIVE` (`evaluar_disponibilidad_control`). Con el dron armado **en el suelo** y SWC en GUIDED, el estado sería STANDBY: **no habría control ni órdenes hasta el despegue**. Esto mitiga el riesgo aceptado en A-15 / fila 18 de §18, pendiente de confirmar en el SITL.
- **Batería:** `AP_BattMonitor::check_failsafes()` marca `_has_triggered_failsafe` en cuanto, armado, la tensión baja del umbral (tras `BATT_LOW_TIMER`), **aunque la acción sea 0**, y no se borra hasta el desarmado. Con los umbrales de 4S de la placa (`BATT_LOW_VOLT=14,4`) y una 3S, una vez corregida la medida de tensión (Fase 5), `system_status` sería CRITICAL y **AUD-05 nunca estaría disponible**. Refuerza que R-37/R-53 bloquean también el control, no solo la seguridad.

### Herramientas
| Archivo | Función |
|---|---|
| `herramientas/f3_sitl_wsl.sh` | Arranca el SITL 4.5.7 en WSL (parámetros borrados en cada arranque, `copter.parm` + `f3_sitl_failsafes.parm`), con la salida a `/tmp/sitl_f3/sitl.log`, e imprime la IP. Puertos 5760 (Mission Planner), 5762 y 5763 (herramientas) |
| `herramientas/f3_sitl_failsafes.parm` | Failsafes como en la placa: `FS_THR_ENABLE=1`, `FS_GCS_ENABLE=1`, `FS_GCS_TIMEOUT=5`, `FS_EKF_ACTION=1`, `FS_EKF_THRESH=0,8`, `GUID_TIMEOUT=3`, `SYSID_MYGCS=255` |
| `herramientas/f3_estado.py` | Registra `system_status`, modo, armado y avisos, con marcas escritas por la autora. **Nunca envía HEARTBEAT** (sysid 254), así que no oculta el failsafe de GCS. Envía un TIMESYNC de relleno cada 5 s, ignorado por ArduPilot, porque los STATUSTEXT solo se envían a canales que han recibido algún paquete (`packetReceived`, `statustext_send_channel_mask`) |
| `herramientas/sitl_consigna_aud05.py` | Además de 127.0.0.1, admite la IP privada de WSL (172.16–31.x.x) en los puertos 5762/5763. El aislamiento se sigue acreditando con `SIM_SPEEDUP` y el firmware |
| `.gitattributes` | `*.sh` y `herramientas/*.parm` con finales LF, para que bash en WSL los lea tras un clon en Windows |

Incidencias resueltas al montar: el SITL terminaba al recibir una conexión si su salida iba a una consola en segundo plano (ahora va a un archivo), y el reenvío de `localhost` de WSL fallaba (se usa la IP de WSL).

### Comprobación del montaje (asistente, sin armar ni dar órdenes) [SITL 4.5.7]
Conexión desde Windows por la IP de WSL de las dos herramientas a la vez: correcta (`sitl_consigna_aud05.py --capturar`: firmware Copter-4.5.7 estable, `SIM_SPEEDUP=1`). Observado de paso con `f3_estado.py`, con el dron desarmado en el suelo:
- Sin ninguna estación de tierra, `system_status` = STANDBY. Al conectar y desconectar una herramienta que envía HEARTBEAT como sysid 255, a los ~5 s aparece `GCS Failsafe` → **CRITICAL**, y `PreArm: GCS failsafe on` **impide armar**. Al volver el heartbeat: `GCS Failsafe Cleared` → STANDBY.
- Registros: `resultados/f3_estado_20261203_122553.csv` y `..._122729.csv`.

### Prueba 1: R-01 (máscara 3527) en SITL 4.5.7 (03/12/2026, autora) [SITL 4.5.7]
La autora pasó a GUIDED, armó y despegó a 1,5 m en Mission Planner; `sitl_consigna_aud05.py --ensayo` envió el plan B a 4 Hz (152 consignas) y la autora aterrizó en LAND. Un primer intento no llegó a empezar: el dron se desarmó solo 10 s después de armar, porque el despegue no llegó a tiempo (`Arming motors` a 15,8 s y `Disarming motors` a 25,7 s), y la herramienta terminó sin enviar nada.

Registros: `resultados/captura_b_20261203_125520.csv` y `evaluacion_b_20261203_125713.csv`.

| Fase | Máscara / consigna | Avance / lateral medios (m/s) | Resultado (modelo) |
|---|---|---|---|
| reposo_inicial | 3527 / 0 | +0,000 / +0,000 | NO RESPONDE (NO RESPONDE) ✔ |
| avance_3527 | 3527 / +0,30 | **+0,310** / −0,010 | RESPONDE (RESPONDE) ✔ |
| reposo_1 | 3527 / 0 | +0,007 / −0,010 | NO RESPONDE ✔ |
| retroceso_3527 | 3527 / −0,30 | **−0,280** / −0,010 | RESPONDE ✔ |
| reposo_2 | 3527 / 0 | +0,010 / −0,010 | NO RESPONDE ✔ |
| avance_3559 | **3559** / +0,30 | **+0,000** / +0,000 | NO RESPONDE ✔ |
| reposo_final | 3527 / 0 | +0,010 / −0,010 | NO RESPONDE ✔ |

**Resultado: 7/7 fases válidas y coherentes con el modelo de la fuente.** R-01 queda **confirmado en SITL 4.5.7**, la versión del dron (antes solo en 4.7.3). No es prueba en la Pixhawk real.

Observado de paso con `f3_estado.py` (`resultados/f3_estado_*`, sesión de la prueba 2): armado en GUIDED **en el suelo**, `system_status` = **STANDBY**; pasa a **ACTIVE** al despegar (5 s después de armar) y vuelve a STANDBY al posarse tras LAND (`SIM Hit ground`, `Disarming motors`). Coincide con la predicción de la fuente para A-15.

### Prueba 2: `system_status` con failsafes (03/12/2026, autora) [SITL 4.5.7]
La autora provocó cada situación en Mission Planner (despegues en GUIDED a 1,5 m y en el último caso a ~15 m; `SIM_RC_FAIL`, Disconnect y parámetros `BATT_*`). `f3_estado.py` registró sin enviar HEARTBEAT. Registros: `resultados/f3_estado_20261203_124221.csv` (prueba 1 y primeros pasos) y `..._131718.csv` (resto). Primer registro cortado a los 1800 s por la duración máxima de la herramienta (corregido: 2 h y aviso al cerrarse por tiempo); el failsafe de radio en vuelo se repitió.

| Situación | `system_status` | Modo | Avisos y observaciones |
|---|---|---|---|
| Desarmado en el suelo | STANDBY | — | |
| **Armado en GUIDED en el suelo** (4 veces) | **STANDBY** | GUIDED | Pasa a ACTIVE 3–6 s después de armar, al despegar. Sin despegue, se desarma a los 10 s |
| En vuelo normal | ACTIVE | GUIDED | |
| **Failsafe de radio** en vuelo (`SIM_RC_FAIL=1`) | **CRITICAL** | → **RTL** | `Radio Failsafe`. En tierra sigue CRITICAL y `PreArm: Radio failsafe on` impide armar hasta `Radio Failsafe Cleared` → STANDBY |
| **Failsafe de GCS** en vuelo (Mission Planner desconectado) | **CRITICAL** a los ~5 s | → **RTL** | `GCS Failsafe`. Al reconectar: `GCS Failsafe Cleared` → ACTIVE, pero el modo sigue en RTL |
| **Batería con los umbrales de la placa** (`BATT_LOW_VOLT=14,4`, `BATT_CRT_VOLT=14`, acciones 0; SITL a 12,6 V) | **CRITICAL** | **sigue en GUIDED** | `Battery 1 is low 12.60V` → `Battery Failsafe`; después `critical`. Tras LAND y desarmar **sigue CRITICAL** y `PreArm: Battery failsafe` impide armar |

### Conclusiones de P8
1. **R-01:** máscara 3527 confirmada en SITL 4.5.7 (7/7 fases). Pendiente solo en la placa real.
2. **`system_status` (fila 10 de §18 de la Fase 1: «falta verificar en SITL»):** coincide con la fuente. CRITICAL con cualquier failsafe, STANDBY posado, ACTIVE en vuelo. AUD-05, que exige ACTIVE, **retira la disponibilidad con cualquier failsafe**: en control enclava `DISPONIBILIDAD_PERDIDA_EN_CONTROL` y, si además el modo pasa a RTL o LAND, `SALIDA_DE_GUIDED_A_<modo>` (A-9). Verificado [SITL]; sin cambios de código.
3. **A-15 (fila 18):** con el dron armado en el suelo en GUIDED, `system_status` = STANDBY, así que **AUD-05 no tiene disponibilidad ni envía órdenes hasta el despegue**. El riesgo aceptado queda mitigado por el código actual. La norma operativa (bajar SWC tras el despegue) se mantiene como buena práctica. [SITL; en el dron real, `land_complete` depende de la detección de aterrizaje de la placa.]
4. **Batería (R-37 / R-53), consecuencia nueva:** con los umbrales de 4S de la placa y una 3S medida correctamente, el failsafe de batería salta a los ~10 s de armar, **aunque su acción sea 0**. `system_status` queda en CRITICAL hasta reiniciar, así que **AUD-05 nunca tendría control**. Con `ARMING_CHECK=0` la placa podría armar igualmente. Corregir los umbrales es **requisito** de la Fase 5, no solo de seguridad.
5. **Failsafe de GCS:** salta a los 5 s sin HEARTBEAT del sysid 255. Mientras Mission Planner o AUD-05 (DroneKit) envíen heartbeat, la caída del otro no se detecta (§13 de AUDITORIA_01_REQUISITOS).
6. **Prueba 3** (fuente de guiñada): pasa a la Fase 4.
