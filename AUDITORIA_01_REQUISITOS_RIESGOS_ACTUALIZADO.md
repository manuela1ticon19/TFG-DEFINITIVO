# AUDITORÍA 01 — Requisitos, arquitectura, riesgos y configuración

**Fecha:** 2026-11-25 · **Antecedente:** `AUDITORIA_00_INVENTARIO.md` · **Programa auditado:** `AUD-05_v5.22_vision_externa_candidata.py` ("AUD"; `:n` = línea; SHA-256 `3db2c88d…298e`, igual que en la Fase 0)

Sustituye a la versión anterior de este documento, conserva sus identificadores (R-01 a R-51, RQ-01 a RQ-48, C-01 a C-18, D-01 a D-16) y los amplía.

Este documento no aprueba el sistema ni afirma que sea apto para vuelo. No se ha modificado código ni parámetros, ni se ha conectado con ningún vehículo. No contiene procedimientos de preparación, armado ni activación.

| Evidencia | Significado |
|---|---|
| **[S]** | Reproducido ejecutando código o cálculo con datos ficticios, sin conexión |
| **[F]** | Leído en el código fuente `ArduPilot/ardupilot`, etiqueta `Copter-4.5.7` |
| **[D]** | Documentación oficial ardupilot.org (página viva, no ligada a 4.5.7) |
| **[L]** | Leído en las bibliotecas instaladas: DroneKit 2.9.2, pymavlink 2.4.49 |
| **[P]** | Leído en `Param_Pixhawk_2511.param` |
| **[H]** | Leído en `COMPONENTES DRON.md`; no comprobado físicamente |
| **[C]** | Deducido del código; no ejecutado |
| **[?]** | Hipótesis o supuesto |

Los simulacros [S] no se guardan en el repositorio y no representan dinámica, EKF ni enlace reales. Todo [F] depende de que el firmware cargado sea 4.5.7, lo que no está comprobado. Los [S] de R-01 a R-05 proceden de la versión anterior de este documento y no se han repetido; los de reloj, geometría y cierre de DroneKit son de esta revisión. Pruebas internas del AUD repetidas ahora: **33/33** (no equivalen a seguridad).

---

## 1. Resumen ejecutivo

**Estado general.** El AUD y la configuración aportada de la Pixhawk no forman hoy un sistema coherente. Con ese `.param`, el programa no llegaría a controlar [S], pero por incompatibilidad y no por diseño.

1. **R-01 a R-05 confirmados**, con matices. El desencadenante realista de R-03 es un hueco de visión de 0,25 a 0,5 s, no un error de envío.
2. **No existe autorización del operador (R-12).** Estar en GUIDED basta. Tras desenclavar, el control vuelve solo en 20 frames [S].
3. **El AUD no lee canales RC, y `vehicle.channels` de DroneKit tampoco se actualizaría** con la configuración actual (R-56): espera `RC_CHANNELS_RAW`, que 4.5.7 no envía en un puerto MAVLink 2 [F][L].
4. **Posible conflicto de SWD (R-54).** El canal 7 tiene asignado RTL. Si SWD está en él, accionarlo ordena RTL; al devolverlo estando en RTL, el autopiloto vuelve al modo que marque el canal 5, **que puede ser GUIDED** [F].
5. **RTL en interior (R-35)** por fallo de radio o de GCS, con ascenso si hay posición válida.
6. **`ARMING_CHECK=0` (R-34).**
7. **Batería contradictoria (R-53).** El documento de componentes indica LiPo **3S** (12,6 V a plena carga); los parámetros corresponden a **4S** (16,8 V). Además, el multiplicador de tensión es inverosímil (R-37).
8. **Errores de envío invisibles (R-38, R-59).** "OK_ENVIADO" significa "encolado"; los errores UDP se descartan y al cerrar se pierden mensajes pendientes [S][L].
9. **Reloj demasiado grueso (R-52).** Con Windows y Python 3.11, `time.monotonic()` avanza a saltos de ≈15,6 ms [S]. Junto con el limitador, a 30 FPS se publicarían ≈16 poses/s, con errores de velocidad de hasta el 32 % incluso con poses exactas.
10. **Los 0,5 s no se aplican a la pérdida de visión.** El AUD se enclava al **primer** frame sin marcador; los 0,5 s vigilan pausas del bucle.
11. **El reposicionamiento manual previsto es incompatible con el AUD**, que exige desarmar para desenclavar (C-19).
12. **Skydroid no aparece** en el documento de componentes, el código ni el `.param` (C-20).

**Barreras accidentales.** R-01, R-36 y las autodeclaraciones impiden hoy parte del funcionamiento. Retirar una antes de resolver R-03, R-04, R-12, R-35, R-38 y R-41 **aumenta** el riesgo.

**Propuesta:** cuatro estados y una causa registrada (§9), autorización como condición separada y publicación de navegación desacoplada del control.

---

## 2. Revisión de R-01 a R-05

### R-01 · Máscara de la consigna

| | |
|---|---|
| Código | AUD:95 (3559), 498-500 (envío), 1506-1517 (prueba que la da por buena) |
| ¿Bien formulado? | **Sí**, para 4.5.7 |
| Clasificación | **Defecto confirmado [F][D]** frente a 4.5.7. No probado en el vehículo; firmware no verificado |
| Evidencia | `vel_ignore` es cierto si está activo cualquiera de los bits Vx, Vy, Vz; con 3559 posición, velocidad y aceleración quedan ignoradas → `mode_guided.init(true)`. Documentación: "Vel and/or Accel all 3 axis must be provided"; velocidad = **3527** |
| Consecuencia | Ninguna consigna actúa como velocidad. Cada mensaje (hasta 30 Hz) reinicia los controladores de GUIDED: `init_xy_controller`, `init_z_controller` y modo de guiñada. Su efecto sostenido es desconocido [?] |
| Evidencia adicional | SITL de la misma versión; log `GUIP`/`PSC*`; versión real |
| Se resuelve si | La consigna es interpretada, en SITL, con la dirección, magnitud y cese esperados, y la prueba usa el criterio del receptor |
| Riesgo oculto al corregir | Las órdenes pasarían a actuar: R-03, R-04, R-07, R-18, R-19 y R-41. Activar Vz exige decidir el control vertical, hoy inexistente (`vz=0` pasaría a ser una orden) |
| Estado (26/11/2026) | Corregido en el código: máscara 3527 (Vz activa a 0). Las tablas de interfaz de este documento describen el código previo (3559). **Fuente:** en `Copter-4.5.7` (leído) y `Copter-4.7.3` (indicadores leídos literalmente; la rama final, solo en resumen) cada grupo se ignora si tiene activo cualquiera de sus bits. Con 3559, en 4.5.7 se ejecuta `init(true)` y en 4.7.3 `hold_position()`; ambas ponen a cero la consigna de velocidad. La diferencia es exclusiva de la implementación de ArduPilot: según la semántica MAVLink por campo, el bit 5 solo ignoraría Vz. **Comprobación de conexión y telemetría SITL (26/11/2026, 19:29:59–19:31:02 +0100): satisfactoria.** `herramientas/sitl_consigna_aud05.py --telemetria`, solo lectura, sin consignas transmitidas. Mission Planner SITL ArduCopter 4.7.3 estable (no es la versión del dron, 4.5.7), TCP 127.0.0.1:5762, `SIM_SPEEDUP` presente; vehículo desarmado en STABILIZE. GLOBAL_POSITION_INT, VFR_HUD y ATTITUDE: 4 Hz, 240 actualizaciones cada uno, hueco máximo 0,251 / 0,281 / 0,251 s, sin duplicados ni retrocesos. STATUSTEXT ≥ WARNING: ninguno. EKF_STATUS_REPORT: flags 831 en los 240 mensajes. Velocidad horizontal estimada: mediana/máximo 0,01/0,01 m/s. Registro: `resultados/diagnostico_r01_20261126_192959.csv` (y `_consignas`, `_telemetria`). **Alcance:** acredita el enlace de lectura y la observación de telemetría en SITL 4.7.3; la tasa de 4 Hz es la que solicita DroneKit al conectar. No es prueba de respuesta a consignas. **Prueba B (26/11/2026, 21:36:30 +0100): completada en SITL 4.7.3, coherente con la fuente.** Emisor solo para SITL autorizado por la autora (`--ensayo`): la herramienta no arma, no cambia de modo ni despega; la autora pasó a GUIDED, armó y despegó a 1,5 m en Mission Planner. Siete fases a 4 Hz, SET_POSITION_TARGET_LOCAL_NED en marco 9, 152 consignas registradas con la telemetría en un mismo archivo y reloj. En todas: GUIDED, armado, altura 1,49 m, EKF flags 831 constantes, sin STATUSTEXT ≥ WARNING, hueco máximo entre consignas 0,265 s. Velocidad estimada en ejes del cuerpo (segunda mitad de cada fase): 3527 +0,30 → **+0,279 m/s**; 3527 −0,30 → **−0,310 m/s**; **3559 +0,30 → −0,011 m/s**; reposos (3527, 0) ≤ 0,02 m/s en valor absoluto. Registro: `resultados/captura_b_20261126_213737.csv` y `consola_ensayo_b.txt`; grabación de pantalla conservada por la autora. **Evaluación formal** (`--evaluar`, 26/11/2026 22:45): `resultados/evaluacion_b_20261126_224552.csv`, **7/7 fases válidas y OK** (RESPONDE con 3527 ±0,30; NO RESPONDE con 3559 y en los reposos), resultado "FASES VÁLIDAS Y COHERENTES CON EL MODELO", con consignas del registro propio de la herramienta (mismo reloj); coincide con la agregación manual previa del CSV. Criterios de diseño, no validados: RESPONDE si avance ≥ 50 % de la orden y |lateral| ≤ 0,10 m/s; NO RESPONDE si |v| ≤ 0,10 m/s. **No demostrado:** el mecanismo interno (no se recibió POSITION_TARGET_LOCAL_NED; `hold_position()` es deducción de la fuente), los bytes transmitidos y el aterrizaje (fuera del registro). **Alcance:** R-01 confirmado en SITL 4.7.3; sin prueba en 4.5.7 ni en la Pixhawk; R-01 no validado en el dron |

### R-02 · Entrada en GUIDED con publicación activa

| | |
|---|---|
| Código | 893-898 (reinicio), 1095-1097 (10 frames), 827-830 (cadencia), 1101-1110 (enclavamiento) |
| ¿Bien formulado? | **Sí, con precisión:** requiere haber publicado justo antes y más de 0,25 s entre poses |
| Clasificación | **Defecto confirmado [S]** en la lógica del AUD |
| Evidencia | 15, 25, 29, 30 y 39 FPS: emergencia y enclavamiento. 41 y 60 FPS: control. Si el programa arranca ya en GUIDED, no ocurre. **También ocurre al salir** de GUIDED durante `VALIDACION` (R-44) |
| Consecuencia | Con cámara de 30 FPS, el paso normal a GUIDED anula el sistema hasta reiniciar el proceso |
| Evidencia adicional | FPS reales y prueba en SITL con modos reales |
| Se resuelve si | Ningún cambio de modo permitido provoca un enclavamiento por sí mismo, a cualquier cadencia especificada |
| Riesgo oculto | Mantener la publicación durante la transición puede permitir alcanzar control sin autorización (R-12). Arrancar en GUIDED como rodeo también elude la señal de cambio de modo |

Contexto: estando armado, 4.5.7 no admite entrar en GUIDED sin posición válida; **desarmado se admite siempre** [F].

### R-03 · Órdenes tras un fallo de publicación

| | |
|---|---|
| Código | 1101-1110, 1112-1115, 1124-1138; contradice 524-529 |
| ¿Bien formulado? | **Parcialmente.** La consecuencia es correcta; la causa propuesta (error de envío) es poco realista |
| Clasificación | **Defecto confirmado [S]** en la lógica; consecuencia física **pendiente** |
| Evidencia | Hueco de **0,30 s en `CONTROL_ACTIVO`, con marcador visible:** emergencia, transporte enclavado, orden bloqueada; última enviada +0,30 m/s. Los errores reales de envío no llegan al programa (R-38) |
| Consecuencia | Si la consigna fuera efectiva, continuaría hasta `GUID_TIMEOUT` = 3 s [P][F]: hasta unos 0,9 m de avance nominal, sin contar frenado. Con R-01 presente, no actuaría como velocidad. Otra vía sí envía ceros: el cierre del programa |
| Evidencia adicional | SITL con huecos de 0,1 a 1 s; registro de consignas recibidas |
| Se resuelve si | Para cada fallo está definida y probada la última orden, quién la emite y en cuánto tiempo cesa, incluso con el PC muerto |
| Riesgo oculto | Enviar 0 depende de la posición/velocidad del EKF, que puede carecer de fuente (R-05, R-42). "Cero" no equivale a "detenido" |

### R-04 · Supervisión de EKF, heartbeat y enlace

| | |
|---|---|
| Código | 339 (única consulta, en `VALIDACION`), 298-323 y 344-345 (control sin consulta), 798 (heartbeat < 2 s), 2004 |
| ¿Bien formulado? | **Sí** |
| Clasificación | **Defecto confirmado [S]** |
| Evidencia | 60 ciclos con navegación inválida: sigue en control y envía +0,30 m/s |
| Matiz | `last_heartbeat` lo actualiza el hilo de entrada; si ese hilo muere, el valor puede **quedar congelado** como reciente [L] (R-39). Corregir solo el punto de consulta no bastaría |
| Consecuencia | Control mantenido con EKF degradado, parámetros cambiados o enlace perdido |
| Evidencia adicional | SITL: corte de enlace, EKF degradado, muerte de hilo |
| Se resuelve si | Cada condición se evalúa en cada ciclo con antigüedad propia y un fallo retira el permiso en un tiempo acotado |
| Riesgo oculto | Una supervisión estricta con enclavamiento irreversible agrava R-05 |

### R-05 · Pérdida de visión y enclavamiento

| | |
|---|---|
| Código | 317-323, 1016 (no procesa imagen enclavado), 1095-1097 (no publica), 254-281 |
| ¿Bien formulado? | **Sí** en software; la reacción del EKF era hipótesis |
| Clasificación | Enclavamiento: **comportamiento confirmado [S]**, en parte deliberado (UT-02, UT-09). Retirada de navegación: **defecto de diseño probable**. Efecto en el vehículo: **pendiente** |
| Evidencia | 1 frame perdido; después 60 ciclos con marcador: 0 publicaciones; ceros en cada ciclo |
| Consecuencia | Los ceros se envían mientras desaparece la fuente de posición. En 4.5.7, sin otra ayuda, el EKF3 declara agotada la posición tras 7 s, o 10 s con ayuda de velocidad [F]. **Hasta entonces puede seguir informando posición válida por inercia** (R-42). Después, `FS_EKF_ACTION=1` lleva a LAND [P], sin posición fiable |
| Evidencia adicional | SITL: deriva y estados en 0-15 s tras cortar visión |
| Se resuelve si | Están separadas "autorización de control" y "publicación de navegación", con política aprobada (§7) |
| Riesgo oculto | Seguir publicando tras una emergencia puede inyectar falsos positivos; reanudar tras un hueco provoca un salto de pose con `reset_counter=0` fijo (R-30) |

### Síntesis

| ID | Hecho confirmado | Hipótesis restante | Depende de |
|---|---|---|---|
| R-01 | 4.5.7 ignora la consigna | Efecto del `init` repetido | Firmware real, D-07 |
| R-02 | Enclavamiento por debajo de ≈40 FPS | FPS efectivos del vídeo analógico | R-52 altera el umbral |
| R-03 | Orden 0 bloqueada | Movimiento residual real | R-01, `GUID_TIMEOUT` |
| R-04 | Sin vigilancia en control | Reacción del vehículo | R-39, R-42 |
| R-05 | Un frame enclava y corta la visión | Deriva y reacción del EKF | R-30, R-42, D-04 |

### Correcciones al inventario 00 y a la versión previa

- **R-03:** causa reformulada como arriba.
- **R-27, confirmado y agravado [S]:** a 30 FPS con 2 ms de jitter, el limitador deja pasar ≈19 poses/s con reloj ideal y ≈16 con el real.
- **R-30:** la covarianza NaN y `reset_counter` **no llegan a enviarse**: pymavlink usa aquí el dialecto MAVLink 1 [S]. El autopiloto aplica su mínimo `VISO_POS_M_NSE`.
- **R-32:** hay un tercer tiempo efectivo, 0,25 s de cadencia (R-41).
- **R-49:** la vía PC-Pixhawk está documentada (Wi-Fi ESP8266 [H]); faltan puerto y velocidad.
- **C-15:** resuelta en documentos (RunCam Nano 2 [H]); no demuestra que la calibración sea de esa unidad y su capturadora.

---

## 3. Análisis del archivo `.param`

`Param_Pixhawk_2511.param`: 1000 líneas, formato Mission Planner, sin duplicados, SHA-256 `716922c4…c918`. Añadido tras el inventario 00. **No contiene versión de firmware.** `FORMAT_VERSION=120` y la presencia de `FS_EKF_FILT`, `TKOFF_THR_MAX` y `GPS_TYPE` son coherentes con Copter 4.5.x; no lo demuestran. Es una fotografía: no prueba lo que hay ahora en la placa.

### 3.1 Configuración identificada

| Área | Valores | Interpretación 4.5.7 |
|---|---|---|
| Vehículo | `FRAME_CLASS=1`, `FRAME_TYPE=1`, `BRD_TYPE=2` | Quad X; tipo de placa 2 |
| Estimador | `AHRS_EKF_TYPE=3`, `EK3_ENABLE=1`, `EK3_IMU_MASK=1` | EKF3, una IMU |
| Fuentes 1 | POSXY=3, VELXY=3, VELZ=3, POSZ=1, YAW=1 | GPS, GPS, GPS, barómetro, brújula |
| Fuentes 2 y 3 | 0 salvo POSZ=1 | Sin navegación horizontal |
| `EK3_SRC_OPTIONS` | 1 | Fusiona todas las velocidades |
| GPS | `GPS_TYPE=1`, `SERIAL3/4_PROTOCOL=5` | Automático; puertos asignados |
| Otros sensores | `FLOW_TYPE`, `RNGFND*`, `PRX*`, `BCN_TYPE` = 0 | Sin flujo óptico, telémetro, proximidad ni balizas |
| Modos (canal 5) | 1-3 y 5: Stabilize; 4: AltHold; **6: Guided** | Guided con PWM ≥ 1750 |
| Auxiliares | **`RC7_OPTION=4` (RTL)**; resto 0 | Ninguna autorización, parada de motores ni cambio de fuente EKF |
| GUIDED | `GUID_OPTIONS=0`, `GUID_TIMEOUT=3`, `WP_YAW_BEHAVIOR=2` | Armado por mando no admitido en GUIDED; 3 s |
| Radio | `FS_THR_ENABLE=1`, `FS_THR_VALUE=975`, `RC3_MIN=1004` | **RTL siempre** |
| GCS | `FS_GCS_ENABLE=1`, `TIMEOUT=5`, `FS_OPTIONS=16` | **RTL**, salvo modos de piloto; GUIDED no es uno de ellos |
| EKF | `FS_EKF_ACTION=1`, `THRESH=0,8` | LAND |
| Navegación a estima | `FS_DR_ENABLE=2` | RTL |
| RTL | `ALT=1500`, `CONE_SLOPE=3`, `CLIMB_MIN=0` | Asciende a máx(2 m, altura actual, 3 × distancia a home), con tope de 15 m |
| Batería | `FS_LOW_ACT=0`, `FS_CRT_ACT=0` | Solo aviso |
| Geocerca | `FENCE_ENABLE=0` | Desactivada |
| Evitación | `AVOID_ENABLE=3` | Sin sensor ni geocerca activa, no protege |
| Armado | **`ARMING_CHECK=0`**, `ARMING_RUDDER=2` | Solo comprobaciones obligatorias; armado/desarmado con guiñada |
| Enlace | `SERIAL0` 115200, `SERIAL1` 57600 (MAVLink 2) | Vía real del PC sin identificar |
| Identidad | `SYSID_MYGCS=255`, `SYSID_ENFORCE=0` | Acepta órdenes de otros ID |
| Registro | `LOG_DISARMED=0` | No registra desarmado |

### 3.2 Aparentemente incompatible

| Elemento | El AUD exige (781-790) | `.param` |
|---|---|---|
| `VISO_TYPE` | 3 | **0** |
| `VISO_POS_X/Y/Z` | 0 | **Ausentes** (se ocultan con `VISO_TYPE=0` [?]) |
| `EK3_SRC1_POSXY` / `VELXY` / `VELZ` | 6 | **3** |

Resultado con el `.param` cargado en un mock: `PARAMETRO_EKF_INCOMPATIBLE:VISO_TYPE=0.0` [S]. Suponiendo resuelta cada condición, la siguiente también falla.

Además:

- **Visión externa no utilizable:** con `VISO_TYPE=0` no hay controlador que la procese [F].
- **Arquitectura indoor sin fuente horizontal:** sin GPS no habría posición. Armado, GUIDED sería rechazado. **Con un fix de GPS, en cambio, GUIDED podría aceptarse con posición GPS** ajena a la visión.
- **Failsafes RTL** en un sistema indoor (R-35).
- **`BATT_VOLT_MULT=4,161155E+34`**, sin sentido físico. El motor recorta la tensión a `MOT_BAT_VOLT_MAX` [F], de modo que la compensación actúa como batería llena; la vigilancia de tensión no es fiable.

### 3.3 Dudosa

| Parámetro | Duda |
|---|---|
| `VISO_TYPE=3` (exigido por el AUD) | 3 = VOXL; usa el controlador IntelT265, que **alinea inicialmente la guiñada con el AHRS y rota pose y velocidad** [F]. El 1 es MAVLink genérico. Con 3, el rumbo manual del AUD podría quedar alterado |
| `EK3_SRC1_YAW=1` | Brújula en interior; debe concordar con `AUD05_RUMBO_NORMAL_PARED_DEG`. El AUD acepta 1 o 6 sin comprobar esa concordancia |
| `EK3_SRC1_POSZ=1` | Barómetro para Z mientras el AUD publica Z visual; referencias distintas |
| `COMPASS_PRIO3_ID=131594` | Brújula sin dispositivo asociado (`DEV_ID3=0`) |
| `INS_USE2=1`, `INS_ACC2_ID=0` | Segunda IMU habilitada sin acelerómetro identificado |
| `FS_THR_VALUE=975` | Margen de 29 µs; depende de la salida del receptor al perder señal |
| `WP_YAW_BEHAVIOR=2` | Cada `init` pone guiñada en "mirar al siguiente punto". Efecto a 0,3 m/s no determinado |
| `WPNAV_SPEED=1000` y afines | 10 m/s y 2,5 m/s de ascenso para funciones del autopiloto, desproporcionados en interior |
| `BRD_SAFETY_MASK=16368`, `BRD_SAFETYOPTION=3` | Papel del interruptor de seguridad sin verificar |

Añadidos en esta revisión:

| Parámetro | Observación |
|---|---|
| `BATT_ARM_VOLT=14,7`, `LOW=14,4`, `CRT=14,0`, `MOT_BAT_VOLT_MAX=16,8`, `MIN=13,2` | Valores de **4S**; batería documentada **3S** [H]. Bien medida, una 3S cargada (12,6 V) estaría por debajo del umbral crítico; `ARMING_CHECK=0` y las acciones a 0 lo ocultan |
| `RC5`-`RC8` | Calibrados en 999-2000 y con reposo en el extremo bajo: **al menos 4 canales auxiliares activos** al calibrar. RC9-RC16 conservan valores por defecto |
| `FLTMODE1/4/6` = Stabilize/AltHold/Guided | Coherente con un **selector de 3 posiciones** en el canal 5 (≈1000/1500/2000), compatible con SWC. El archivo no nombra interruptores |
| `RC7_OPTION=4` | RTL; interruptor físico desconocido (R-54) |
| `RC_OPTIONS=32` | Solo el bit 5 [F]; **no ignora** los *overrides* RC por MAVLink. `RC_OVERRIDE_TIME=3` s |
| `SR1_*=0`, `SR2_*=0` | Sin telemetría periódica por defecto en los puertos de radio; DroneKit la solicita al conectar, a 4 Hz [L] |
| `INS_GYR_ID`, `INS_ACC_ID` | Un solo sensor, tipo MPU6000 [F]; los segundos a 0. **Sin IMU redundante** (R-63) |
| `COMPASS_DEV_ID` / `_ID2` | Tipos QMC5883L e IST8310 [F]; solo se usa la primera |
| `SERIAL1/2_BAUD=57`, MAVLink 2 | Debe contrastarse con la velocidad del ESP8266 |
| `NTF_BUZZ_TYPES=5` | El zumbador del autopiloto está configurado (§11) |

### 3.4 Requiere verificación (no interpretable solo con el archivo)

Firmware y compilación; placa; receptor, protocolo y su failsafe; asignación física de SWC y SWD; puerto y velocidad del ESP8266; presencia del GPS; celdas y origen del multiplicador; fecha y vía de captura; si los `VISO_*` ausentes están ocultos o no compilados.

### 3.5 Validación dependiente de pruebas

| En tierra, sin hélices | En simulación |
|---|---|
| Recepción de visión y signos | Reacción a R-01, R-03, R-05 |
| Salida del receptor al apagar el mando | RTL/LAND con y sin posición |
| Tensión medida frente a multímetro | Tiempos del EKF al perder visión |
| Concordancia brújula-rumbo | Failsafe GCS con dos emisores 255 |
| Canales 5 a 8 frente a interruptores | Saltos de pose y reinicios |
| Ancho de banda y latencia del Wi-Fi | Guiñada en GUIDED |

Ancho de banda nominal de subida a 30 Hz: 3870 B/s [S], frente a ≈5760 B/s útiles a 57600 baudios, sin contar telemetría.

*Comprobación C2 (registrada el 30/11/2026), enlace Wi-Fi ESP8266, Mission Planner por UDP 14550, dron en banco, sin AUD-05:* sesión continua de 317 s registrada en `resultados/2026-11-30 19-39-46.tlog`, analizada fuera de línea con pymavlink (solo lectura).
- **Pérdida dron → PC** (por número de secuencia MAVLink, componente 1/1): 215 de 15 136 paquetes, **1,42 %**; por minuto 3,16 / 0,26 / 2,54 / 0,41 / 0,00 / 2,20 %. En ráfagas: hueco de 101 paquetes a t ≈ 12 s (durante la descarga de parámetros) y huecos de 10–12 a t ≈ 177–179 s.
- **HEARTBEAT del autopiloto:** 357; intervalo máximo 1,9 s.
- **Ocupación:** 1613 B/s medios dron → PC (≈28 % de ≈5760 B/s) con las tasas pedidas por Mission Planner (`SR2_*`=0 en el `.param`); 33 B/s PC → dron.
- **Otros datos del registro:** 1593 paquetes duplicados idénticos, de origen no determinado, excluidos del cálculo; 52 llegadas desordenadas. `SYS_STATUS.drop_rate_comm`/`errors_comm` y `RADIO_STATUS` (componente 240) valen 0 en toda la sesión, así que no informan de la pérdida. La hora de llegada al PC agrupa paquetes; solo se usa el caudal medio.
- **Cálculo, no medida:** telemetría (≈1,6 kB/s) + visión a 30 Hz (3870 B/s [S]) ≈ 5,5 kB/s, ≈95 % de la capacidad nominal.
- **Alcance:** no mide la pérdida PC → dron, la latencia ni el enlace con carga de visión; es una sola sesión, con el dron en banco. No identifica físicamente el puerto ni la velocidad UART del ESP8266. RQ-43 queda parcialmente informado.

*Comprobaciones en banco (30/11/2026), sin hélices ni armado, Mission Planner 1.3.83 por UDP 14550 (ESP8266); capturas de pantalla conservadas por la autora:*
- **Firmware:** `ArduCopter V4.5.7 (2a3dc4b7)`, placa reportada como "Pixhawk1", ChibiOS `6a85082c`. Confirma 4.5.7 en el dron: la prueba B de R-01 (SITL 4.7.3) no se ha hecho con esta versión.
- **Interruptores** (Radio Calibration, solo observación): SWC → CH5 ≈1000 / 1500 / 2000, con los modos Stabilize / AltHold / Guided observados; coincide con `FLTMODE1=0`, `FLTMODE4=2`, `FLTMODE6=4` del `.param`. SWD → CH6 ≈1000 / 2000. SWA y SWB no movieron ningún canal visible. **Ningún interruptor movió CH7**: con la configuración actual de la emisora, `RC7_OPTION=4` (RTL) no tiene mando asociado (A-13).
- **Batería:** LiPo **3S** 4200 mAh. Con multímetro, 11,2 V en total (celdas 3,75 / 3,76 / 3,77 V). Mission Planner mostraba **655,34 V** (y 2,0 A): un valor sin sentido físico, coherente con `BATT_VOLT_MULT=4,161155E+34` (R-37). La pila es 3S y no 4S, así que los umbrales 4S del `.param` (`BATT_ARM_VOLT=14,7`, `BATT_LOW_VOLT=14,4`, `BATT_CRT_VOLT=14`) no corresponden a ella (R-53). No se ha medido la corriente de forma independiente.
- **Rumbo, en la habitación de ensayo:** morro hacia el ArUco → **216°** (HUD, 215,95°). Tras girar 90° con el costado derecho hacia el ArUco → 131,6°, es decir 84,4° en el sentido esperado. Vale solo para esa habitación: debe repetirse en el lugar de vuelo.
- **Otros datos de las capturas:** GPS u-blox detectado ("GPS 1: u-blox saving config"), sin fix y con 0 satélites. Con el dron inmóvil sobre una mesa (patas a 0,77 m del suelo), la altitud mostrada era de 3,0–3,4 m. Mission Planner la refiere al punto de arranque, que estaba en la misma mesa, así que se interpreta como deriva barométrica, no como altura sobre el suelo. Durante la prueba de rumbo se mostraban "FAILSAFE" y "NO RC Receiver" (`FS_THR_ENABLE=1`) con la emisora apagada, que solo se encendió para leer los interruptores: es la respuesta esperada a la falta de emisora.

---

## 4. Análisis de hardware

Fuente: `COMPONENTES DRON.md` [H], contrastado con [P] y código. No se ha inspeccionado el dron.

| Elemento | Relación con la arquitectura | Por verificar |
|---|---|---|
| Pixhawk 2.4.8 | Lazo interno; una IMU según [P] | Placa, firmware, compilación con visión externa |
| F450, 4 motores 2212, 4 ESC | Coherente con Quad X | Masa y empuje del montaje actual |
| LiPo 3S 4200 mAh, Power Module | Capacidad coherente con `BATT_CAPACITY`; celdas **no** (R-53) | Celdas y calibración |
| GPS NEO-M8N con brújula | El EKF está en GPS; un fix puntual podría usarse | Si sigue montado; interferencias |
| FlySky FS-i6X / FS-iA6B | Única intervención independiente del PC | Protocolo, canales, failsafe, SWC, SWD |
| RunCam Nano 2 | Vídeo analógico | PAL o NTSC: **25 o 30 FPS** |
| TBS Unify 5,8 GHz | Emisor de vídeo | Receptor y capturadora **no documentados** |
| ESP8266 2,4 GHz (punto de acceso) | MAVLink 2 UART↔Wi-Fi; sustituye a los 433 MHz | Puerto, baudios, destino UDP, clientes |
| **Skydroid** | Receptor de vídeo conectado al PC: así se usó en C1 (30/11), según la autora | Modelo exacto y recorrido de la señal hasta OpenCV (D-17) |
| Ordenador | Lazo externo | Equipo y sistema que se usarán |

| Enlace | Banda | Función | Fallo propio |
|---|---|---|---|
| RC FlySky | 2,4 GHz | Intervención manual | Depende del failsafe del receptor |
| Telemetría Wi-Fi | 2,4 GHz | Visión, consignas y estado | Pérdida o latencia variable |
| Vídeo | 5,8 GHz | Percepción | Nieve, imagen congelada o pantalla fija |
| USB | — | Configuración y diagnóstico | Condiciones distintas de las inalámbricas |

- **RC y Wi-Fi comparten 2,4 GHz:** intervención manual y lazo externo podrían degradarse a la vez (R-60) [?].
- **Vídeo y telemetría son caminos distintos:** pueden perderse por separado y sus latencias no son comparables.
- **Perder el vídeo analógico puede no producir error de cámara** (R-57) [?]: la nieve equivale a "sin marcador"; la imagen congelada se aceptaría como válida.
  - *Comprobación C1 (registrada el 30/11/2026), visual, sin AUD-05 ni OpenCV:* receptor Skydroid en el PC, aplicación Cámara de Windows, marcador ArUco y móvil con cronómetro ante la cámara, cronómetro del PC como referencia; grabación de pantalla de ≈2 min 12 s conservada por la autora. Se observaron cuatro transiciones de imagen reconocible a **señal muy degradada (ruido y líneas horizontales)**, hacia t ≈ 11–12, 57–58 y 141–142 s, y recuperaciones hacia t ≈ 41–42 y 83–84 s; cada cambio, en ≈1–2 s según la observación visual. La sesión incluyó el apagado y encendido del dron; no se registró por separado qué transición corresponde a cada maniobra. **No se observó congelación de la imagen** en esta comprobación, y la aplicación no mostró aviso de "sin señal" según la descripción de la grabación. **Alcance:** describe lo que entrega el receptor a la aplicación Cámara; no demuestra cómo reacciona OpenCV/AUD-05 (si entrega esos fotogramas degradados como válidos o da error), ni excluye la congelación en otras condiciones. No se atribuye causa técnica. RQ-63 queda parcialmente informado (pérdida → señal degradada observada; congelación no observada).
  - *Comprobación C3 (30/11/2026), OpenCV, sin AUD-05 ni dron en vuelo:* `herramientas/c3_opencv_perdida_video.py` abre la cámara como AUD-05 (índice 0, backend MSMF, 640×480, buffer 1, `DICT_4X4_50`). Registro `resultados/c3_opencv_20261130_231541.csv` (170 s, 5039 lecturas) y JPG en `resultados/c3_frames_20261130_231541/`. Eventos marcados por la autora: E1 (30,2 s) y E3 (90,1 s), desconexión de la batería; E2 (60,2 s) y E4 (120,4 s), reconexión; E5 (151,9 s), tercera desconexión de la batería. No se probó a desenchufar el receptor USB, que era opcional.
    - **`cap.read()` devolvió `ret=True` en las 5039 lecturas**, a ≈30 FPS, también con el emisor apagado. Tiempo de lectura máximo 0,125 s, salvo la primera lectura (0,73 s). La pérdida del emisor **no produce error de cámara**: OpenCV entrega el ruido como fotogramas válidos, y en AUD-05 no se activaría la rama `FALLO_CAMARA` (`ret` falso).
    - **Sin congelación:** como máximo 3 fotogramas idénticos seguidos (≈0,1 s), sobre todo con imagen normal.
    - **El ruido se distingue de la imagen:** media de gris ≈27–30 frente a ≈115–125, y diferencia entre fotogramas ≈27–33 frente a ≈2–6.
    - **Detecciones ArUco espurias:** 13 fotogramas en 170 s. Nueve fueron con ruido (IDs 3, 17, 24, 37) y cuatro con imagen normal (IDs 17, 37). Hubo un fotograma con ID 0 (el `ID_ARUCO_OBJETIVO` de AUD-05) a t=153,6 s, durante la transición posterior a E5.
    - **El marcador real, visible y ocupando casi todo el encuadre, no se detectó con imagen normal** (0 detecciones de ID 0). Análisis posterior de los 19 JPG con imagen normal:
      - Por comparación visual, el impreso coincide con el ID 0 de `DICT_4X4_50`.
      - No se detecta con ningún diccionario, ni corrigiendo la distorsión con `calibracion_runcam.npz`, ni variando los parámetros del detector.
      - Se descarta el texto superpuesto como causa única: solo aparece en los primeros ≈30 s, y los fotogramas sin él tampoco se detectan.
      - En la imagen umbralizada, el contorno exterior del marcador está curvado por la lente y roto en el lado derecho por arrugas y reflejos del impreso.
      - Hipótesis principal, no demostrada: marcador demasiado cercano (ocupa ≈⅔ del encuadre), no plano y con brillos.
      - Se repite en la Fase 2 con el marcador plano, mate y más lejos.
    - **Transiciones** de 2,5–4 s tras cada marca. Incluyen la acción manual, por lo que no se atribuyen al receptor.
    - **Alcance:** una sesión en banco con este receptor y este PC. No ejecuta AUD-05 ni mide su respuesta de estados.
- **Skydroid:** confirmado por la autora (30/11) como el receptor de vídeo usado en el PC en C1. No interviene en la telemetría (ESP8266) ni en el mando (FlySky). Falta el modelo exacto y cómo entrega la señal a OpenCV (índice o dispositivo de captura).
- **USB** (telemetría periódica activa en `SR0_*`, nula en `SR1_*`) no reproduce el enlace inalámbrico: una prueba por USB no lo valida. La coexistencia de USB, batería y Wi-Fi debe comprobarse en la documentación de la placa.

---

## 5. Arquitectura conceptual y arquitectura real

| Aspecto | Intención | Implementación real | Juicio |
|---|---|---|---|
| Lazo externo | Python a ≈30 Hz | Un hilo, marcado por `cap.read`; sin frecuencia garantizada | Parcial |
| Visión | RunCam + ArUco | `VideoCapture(0)`, ID 0, 640×480, `solvePnP` | Implementado, no verificado |
| Consigna | Cinemática desde Python | `vx = clip(0,015·(Z−80), ±0,30)` m/s | Rechazada en 4.5.7 (R-01) |
| Ejes externos | — | Solo longitudinal; `vy=0`, `vz` ignorada, guiñada no mandada | D-07 |
| Lazo interno | Pixhawk | Actitud, altura, posición, mezcla y salidas | Externo al AUD |
| Estimación | EKF con visión | Configurado para GPS (C-05) | Contradictorio |
| Operador | SWC / SWD | Ningún canal leído | No implementado |
| Enlace | Skydroid "cuando corresponda" | `udpin:0.0.0.0:14550` | No evaluable |

| Sentido | Mensaje | Unidades y marco | Observación |
|---|---|---|---|
| PC→FC | `VISION_POSITION_ESTIMATE` | m, rad; NED construido con rumbo de pared | Reloj de pared; sin covarianza |
| PC→FC | `VISION_SPEED_ESTIMATE` | m/s; NED | Diferencia de dos poses |
| PC→FC | `SET_POSITION_TARGET_LOCAL_NED` | m/s; `BODY_OFFSET_NED`; máscara 3559 | R-01 |
| PC→FC | `HEARTBEAT`, petición de flujos y parámetros | ID 255 | Los genera DroneKit, no el bucle |
| FC→PC | Modo, armado, EKF, posición local, parámetros | Caché | Sin edad (R-21) |

La distancia va en **cm** y la consigna en **m/s**: `Kp_z` mezcla ambas. Es coherente, pero frágil.

```mermaid
flowchart LR
  CAM[Cámara y 5,8 GHz] --> PER[Percepción Python]
  PER --> KAL[Z filtrada] --> CON[Consigna vx]
  PER --> POS[Pose NED] --> EKF[EKF3]
  RUM[Rumbo, extrínsecos y origen manuales] --> POS
  BRU[Brújula y barómetro] --> EKF
  IMU[IMU] --> EKF
  EKF --> GUI[GUIDED: velocidad]
  CON --> GUI
  GUI --> ACT[Actitud y motores]
  IMU --> ACT
  RC[Emisora RC] --> MODO[Modo] --> ACT
```

El diagrama representa la **intención**; con el `.param` aportado la pose no entraría en el EKF.

**La misma cámara alimenta la consigna y la posición con la que el autopiloto la ejecuta.** En interior no hay otra fuente horizontal: un error de visión es un fallo de modo común. Es la dependencia estructural más importante.

---

## 6. Análisis conceptual de SWC y SWD

### 6.1 Lo que existe

| Pregunta | Respuesta |
|---|---|
| ¿Lee el AUD canales RC? | **No.** Solo el modo y, para desenclavar, armado y heartbeat |
| ¿Qué es SWC? | Probablemente el canal 5 (modo), que interpreta la **Pixhawk** [P][?] |
| ¿Qué es SWD? | No consta. Candidatos: canales 6, 7 u 8; **el 7 es RTL** |
| ¿Podría leerlo? | No con `vehicle.channels` en MAVLink 2 (R-56). `RC_CHANNELS` existe, pero DroneKit no lo procesa por defecto [F][L] |
| ¿Con qué retardo? | Pixhawk → Wi-Fi → PC, a 4 Hz solicitados: hasta ≈250 ms más el enlace |

Consecuencias de 4.5.7 [F]:

- El interruptor de modo actúa **solo al cambiar** de posición durante 200 ms. Tras un failsafe u otra orden, **SWC puede no coincidir con el modo activo** (R-64).
- Al devolver RC7 estando en RTL se reaplica el modo de SWC; si marca GUIDED, se solicita GUIDED (R-54).
- En Stabilize el empuje sale directamente de la palanca: si no es coherente al recuperar el mando, el cambio es inmediato (R-55). Pasar a manual **no es neutro** y debe evaluarse por modo.

### 6.2 Condiciones que deben distinguirse

| Condición | Quién la conoce | No implica |
|---|---|---|
| Programa iniciado o conectado | PC | Enlace vigente |
| Percepción disponible | PC | Fusión por el EKF |
| Armado | Autopiloto | En vuelo, ni autorizado |
| Modo de vuelo | Autopiloto | Posición de SWC; autorización |
| **Autorización** | Operador | Armado, modo o control |
| Control activo | PC | Movimiento ejecutado |
| Incidencia | PC | Vehículo seguro |
| Desenclavar ("rearme" del AUD) | PC | Armar; autorizar |

`autorizacion_operador=True` (AUD:2111) se fija al pulsar `r` y solo desenclava. En GUIDED el control vuelve 20 frames después [S]. Reiniciar el proceso borra todos los enclavamientos. Se conservan el último modo, los parámetros en caché, la geometría y la cola de envío.

### 6.3 Requisitos de una autorización no accidental, ambigua ni persistente

1. Se concede por **cambio** (flanco), no por nivel; un nivel activo al arrancar o reconectar no vale.
2. Solo se acepta con condiciones previas válidas y visibles.
3. Vale para **una** transición y caduca.
4. Toda incidencia prolongada o grave la anula.
5. Dato ausente, antiguo o fuera de rango equivale a no autorizado.
6. Salir de GUIDED la anula, y la revocación **no depende del PC**.
7. Concesión, uso y anulación quedan registrados con su causa.
8. El interruptor no tiene otra función en el autopiloto.

### 6.4 ¿Aporta SWD una mejora real?

| Opción | A favor | En contra |
|---|---|---|
| **A.** Solo SWC: salir y volver a GUIDED tras reconocer la incidencia | Sin hardware nuevo; actúa en la Pixhawk | Un gesto concentra modo y autorización; posible desajuste (R-64) |
| **B.** SWC + confirmación en el PC | Separa actos; registro directo | Obliga a soltar el mando o a un segundo operador |
| **C.** SWC + SWD por flanco | Acto deliberado sin soltar el mando | Depende de telemetría, R-54 y R-56 |
| **D.** Todo en el autopiloto | Independiente del PC | Más complejo; fuera del alcance actual |

SWD mitiga un riesgo real (reanudación implícita) **solo con los ocho requisitos**; como interruptor de nivel añadiría ambigüedad. No debe ser el medio de revocación, que corresponde a SWC. **Recomendación:** especificar la autorización con independencia del medio, partir de A o B y dejar C condicionada a resolver R-54 y R-56. Decisión **D-03**.

---

## 7. Pérdida de visión

### 7.1 Comportamiento actual

| Caso | `VALIDACION` | `CONTROL_ACTIVO` |
|---|---|---|
| 1 o varios frames perdidos | `BUSQUEDA`; reintenta | Emergencia inmediata |
| Hueco sin frames < 0,25 s | Continúa | Continúa |
| Hueco 0,25-0,5 s | Cuenta a 1; si publicaba, **fallo de transporte** [S] | **Fallo de transporte, sin 0** [S] |
| Hueco ≥ 0,5 s | Emergencia | Emergencia |
| Pérdida prolongada | `BUSQUEDA` indefinida | Emergencia permanente |
| Detección inválida (MRE, rango, salto) | Como pérdida | Como pérdida |
| Dato obsoleto (buffer, imagen congelada) | **No detectado** | **No detectado** |
| Falso positivo coherente | Aceptado; puede publicarse tras 10 | Aceptado y usado |
| Recuperación | 10 frames | No existe |
| Recuperación tras emergencia | — | Solo con rearme, desarmado |
| Cámara devuelve fallo | Emergencia y fin | Igual, con intento de 0 |
| `cap.read` bloqueado | Sin reacción | Sin reacción; heartbeat de DroneKit sigue |

Una imagen congelada produce Z constante y 10 observaciones "válidas": ninguna capa comprueba que la imagen cambie [C].

`TIMEOUT_EMERGENCIA_S` vigila **pausas del ciclo**. La pérdida de marcador en control se enclava con un frame (AUD:317). La atenuación `factor_visibilidad` de 0,5 s es inalcanzable [C].

### 7.2 Pérdida breve (hipótesis: < 0,5 s)

- **Pérdida de detección:** no hay marcador válido en un frame.
- **Pérdida de capacidad de estimación:** ya no se puede acotar el error. Depende de tiempo, velocidad, calidad previa y causa; **no se deduce de contar frames**.

| Dato durante la pérdida | Vigencia |
|---|---|
| Actitud y velocidad angular | Válidas si la IMU lo es |
| Altura barométrica | Disponible, con deriva |
| Última Z y pose | Antiguas; solo referencia |
| Predicción del Kalman | Supone velocidad constante e **ignora consigna e inclinación**; error sin medir |
| Velocidad publicada | Inválida a través del hueco |
| Posición del EKF | Incertidumbre creciente; puede seguir "válida" ≈7-10 s (R-42) |
| Modo, armado, EKF en caché | Solo con antigüedad conocida |

Continuar con estimaciones puede mantener movimiento sin observación, ocultar un falso positivo o causar un salto de pose al volver.

Una causa probable cerca del marcador es **geométrica** (R-62): con la calibración actual y el marcador centrado en el eje óptico, este deja de caber en vertical por debajo de **≈28 cm**, aunque el validador admite 20 cm. A 80 cm el margen antes de recortarlo es de ≈**20° hacia abajo y 28° hacia arriba** de la imagen [S, sin distorsión]; `ANGLE_MAX` es 30°.

Condiciones candidatas para que la recuperación sea **aceptable**: solo falla la detección (no enlace, cámara ni EKF); imágenes recientes y cambiantes; última observación fiable y lejos del límite geométrico; heartbeat y EKF vigentes; duración y **frecuencia acumulada** acotadas (pérdidas de 0,4 s repetidas no deben eludir el límite); piloto disponible.

Inhibiciones: no tratar predicciones como medidas; no publicar poses predichas; no derivar velocidad a través del hueco; no dar por recuperado un único frame; no generar control nuevo sin volver a validar.

La consigna durante la recuperación es **D-04**. Alternativas, sin selección:

| Alternativa | Ventaja | Riesgo |
|---|---|---|
| Mantener la última orden | Tolera pérdidas breves | Movimiento sin observación |
| Consigna 0 | Intención clara de parar | Necesita EKF con fuente válida; no es parada física |
| Cesar la consigna | El autopiloto decide por `GUID_TIMEOUT` | La orden previa puede durar 3 s |
| Predicción acotada | Continuidad | Estimación sin medida; deriva |
| Seguir publicando visión con control retirado | Preserva navegación | Puede propagar falsos positivos |
| Dejar de publicar | Evita datos dudosos | El EKF navega por inercia y luego falla |
| Cambio de modo a uno sin posición | No depende de visión | Deriva; exige piloto inmediato |
| Aterrizar | Termina el vuelo | Sin posición, deriva; obstáculos |
| RTL | Predeterminado actual | Asciende y requiere home válido: inadecuado a priori en interior |
| Devolver el mando al piloto | Decisión humana | Tiempo de reacción; depende de RC |

Pueden combinarse por fases; no son equivalentes.

### 7.3 Pérdida prolongada (hipótesis: ≥ 0,5 s)

El principio previsto es razonable: recuperar el marcador no debe bastar.

| Tema | Riesgo | Requisito |
|---|---|---|
| Estimaciones persistentes | EKF "válido" por inercia | No usar ese indicador como prueba única |
| Estabilización | Se confunde con posición | Separarlas (§8) |
| Comunicaciones | Coincide con pérdida de Wi-Fi | Distinguir la causa |
| Intervención | Tiempo de reacción y R-55 | Medir y caracterizar el traspaso |
| Recuperación de visión | Falso positivo o salto | Nueva validación y contraste con el EKF |
| Reautorización | Interruptor activo | §6.3 |
| **Reposicionamiento en vuelo** | **El AUD no desenclava armado** | C-19, D-13 |
| Navegación durante la incidencia | El AUD deja de publicar: la visión no ayuda al EKF a recuperarse | RQ-14, D-05 |
| Incidencia no recuperable | Reiniciar el programa la borra | RQ-12 |

### 7.4 Condiciones que deben impedir considerar el sistema recuperado

Enlace o datos obsoletos; EKF no confirmado o en discrepancia con la visión; cámara sin imágenes nuevas; validación incompleta; marcador, calibración o geometría distintos; salto de pose sin gestionar; cambio de modo no reconocido; reinicio del PC o del autopiloto; mensajes pendientes o errores de transmisión; incidencia sin reconocer; autorización anterior a la incidencia; causa no recuperable.

---

## 8. Pérdida de visión frente a pérdida de capacidad de estabilización

| Capa | Necesita | ¿La afecta perder el marcador? |
|---|---|---|
| Velocidad angular y actitud | IMU, motores | No directamente |
| Altura | Barómetro, IMU | No (con `POSZ=1`) |
| Guiñada | Brújula | No, pero dudosa en interior (R-48) |
| **Velocidad y posición horizontal** | Visión o GPS | **Sí: única fuente prevista en interior** |
| Navegación hacia el marcador | Visión y Python | Sí |

Perder el marcador **no implica** perder la estabilización en actitud, pero pasado un tiempo elimina la retención horizontal: un vehículo estabilizado puede derivar hacia un obstáculo. GUIDED depende de esa capa; AltHold y Stabilize no. Con `FS_EKF_ACTION=1`, el failsafe EKF actúa **solo en modos que requieren posición** [F].

| Situación | ¿Diferente en lo fundamental? | Causa |
|---|---|---|
| Marcador perdido, resto disponible | Caso base | **V** Percepción |
| Visión perdida y datos obsoletos o imagen congelada | Mismo riesgo, peor detección | **V** |
| Fallo de cámara o vídeo | Igual para el control | **V** |
| Python caído o bloqueado | Sí: el PC no puede reaccionar ni avisar | **E** Lazo externo |
| Fallo de comunicación PC-Pixhawk | Para el vehículo equivale al anterior | **E** |
| Estimación interna degradada | Sí: modos con posición no fiables | **N** Navegación |
| Pérdida de estabilización | Sí: fuera del alcance del PC | **G** Grave |
| Fallo o reinicio del autopiloto | Sí | **G** |
| RC perdida o piloto no disponible | Sí: elimina la última barrera y se suma a cualquiera | **O** Operador |

Nueve situaciones se reducen a **cinco causas**. Para E y G la protección no puede residir en Python.

---

## 9. Propuesta conceptual de simplificación de estados

La clasificación sugerida (normal, recuperación, intervención, no recuperable) es casi suficiente, con dos matices: "normal" mezcla *sin controlar* y *controlando*, de riesgos opuestos; y "no recuperable" describe **si se puede salir** de la incidencia, por lo que basta un atributo.

| Estado | Significado | Caracterización | Información necesaria | Riesgo |
|---|---|---|---|---|
| **ESPERA** | Sin control externo; incluye buscar y validar | Condiciones o autorización incompletas | Percepción, modo, EKF, enlace | Tomarlo por "seguro" |
| **CONTROL** | Control externo permitido | Condiciones vigentes **en cada ciclo** y autorización usada | Todas, con antigüedad | Fallo no detectado |
| **RECUPERACIÓN** | Pérdida breve solo por causa V | Límites de §7.2 | Duración, frecuencia, última medida | Movimiento sin observación |
| **INCIDENCIA** | Enclavada; requiere operador | V prolongada, E, N, G u O | Causa, instante, `recuperable` sí/no | Creer que el vehículo está detenido |

`BUSQUEDA` y `VALIDACION` pasan a ser el **progreso** de ESPERA. Los dos enclavamientos actuales se unifican en INCIDENCIA con causa.

```mermaid
stateDiagram-v2
    [*] --> ESPERA
    ESPERA --> CONTROL: condiciones vigentes y autorización nueva
    CONTROL --> RECUPERACION: solo causa V breve
    RECUPERACION --> CONTROL: revalidación dentro del límite
    RECUPERACION --> ESPERA: retirada del operador
    RECUPERACION --> INCIDENCIA: límite superado u otra causa
    CONTROL --> INCIDENCIA: E, N, G, O o dato no fiable
    CONTROL --> ESPERA: retirada del operador
    ESPERA --> INCIDENCIA: E, N, G u O
    INCIDENCIA --> ESPERA: reconocida, resuelta y recuperable
```

Las transiciones son conceptuales y no definen la respuesta del vehículo.

| Transición | Debe impedirla |
|---|---|
| ESPERA → CONTROL | Cualquier condición de §7.4; autorización antigua; armado o modo desconocidos |
| RECUPERACIÓN → CONTROL | Salto de pose; otra causa; límite acumulado |
| INCIDENCIA → ESPERA | `recuperable = no`; causa presente; sin reconocimiento |
| INCIDENCIA → CONTROL | **Siempre prohibida** |

Reglas transversales: (1) la autorización es una condición, no un estado; (2) publicar navegación depende de la validez de la pose, no del estado de control; (3) todo cambio registra estados, causa y tiempo; (4) reiniciar el proceso no borra una incidencia sin reconocer.

Alternativas: 3 estados (RECUPERACIÓN dentro de INCIDENCIA; parecido al AUD, muy sensible a un frame) o 5 (FALLO GRAVE aparte; no añade transiciones si existe `recuperable`). **Recomendación: 4.** Aprobación **D-18**.

---

## 10. Supervisión temporal

### 10.1 El umbral de 0,5 s

Quince frames a 30 Hz son 0,5 s **nominales**. Lo relevante es el tiempo desde la última observación real hasta que cesa el movimiento:

`d ≈ v·(t_imagen + t_umbral + t_proceso + t_enlace + t_reacción) + frenado + deriva`

| Término | Conocimiento actual | Cómo medirlo |
|---|---|---|
| Imagen (analógico, captura, buffer) | Desconocido | LED o cronómetro frente a la cámara |
| FPS y jitter | Desconocidos; 25 o 30 | Histograma de intervalos con reloj fino |
| Procesamiento | Desconocido | Por fase: p50, p95, p99 y máximo |
| Reloj | ≈15,6 ms [S] | — |
| Enlace | Desconocido | Ida y vuelta con marca de tiempo |
| Supervisión | Un ciclo; **ilimitada si `cap.read` se bloquea** | Inyección de bloqueo |
| Persistencia de la consigna | 3 s (`GUID_TIMEOUT`) | SITL |
| Intervención humana | Desconocida | Simulador con operador |
| Velocidad | La consigna se limita a 0,30 m/s; **la velocidad real no** | Log del autopiloto |
| Distancia libre | 80 cm cámara-marcador menos el voladizo | Medida por escenario |

Ejemplo **ilustrativo con supuestos no medidos**: a 0,30 m/s el umbral consume 0,15 m. Con 0,2 s de imagen y enlace y 1,5 s de reacción se alcanzan 2,2 s, es decir **0,66 m**, sin frenado ni deriva. Con un voladizo de 0,35 m solo habría 0,45 m libres a 80 cm. En ese caso **0,5 s no garantizan la separación y el término dominante es la intervención**, no el umbral.

Métricas para decidir: duraciones de pérdida en uso normal; falsas incidencias por umbral (0,1 a 1 s); error de predicción frente a duración; latencia p99 de extremo a extremo; deriva máxima en SITL; distancia consumida por escenario. El umbral debe justificarse por distancia y error, y puede variar entre escenarios (D-14).

### 10.2 Reloj (R-52) [S]

| FPS | Poses/s, reloj ideal | Poses/s, reloj real | Velocidad derivada con reloj real (verdadera: 0,300 m/s) |
|---|---|---|---|
| 25 | 25,0 | 14,0 | 0,244 a 0,315 |
| 30 | 19,2 | 16,0 | 0,204 a 0,329 |
| 60 | 23,1 | 20,8 | 0,206 a 0,332 |

Publicador real del AUD, 2 ms de jitter, poses exactas. También afecta al `dt` del Kalman. En el mismo equipo, `perf_counter` ofrece 0,1 µs. Depende de Windows y Python 3.11: debe repetirse en el equipo final.

### 10.3 Tres tiempos contradictorios

0 s (un frame), 0,25 s (publicación: enclava transporte y bloquea el 0) y 0,5 s (ciclo). Deben sustituirse por una política única (RQ-13).

---

## 11. Avisos al operador

Hoy: texto en consola y ventana, color verde o rojo y ningún sonido. Todo lo que no es `CONTROL_ACTIVO` aparece en rojo, incluida la búsqueda normal: el color no distingue una incidencia.

| Nivel | Cuándo | Visual | Sonoro (a estudiar) |
|---|---|---|---|
| Información | Cambio de estado; listo para autorizar | Texto y color | Tono único |
| Atención | RECUPERACIÓN | Ámbar y duración | Pulsos cortos |
| **Incidencia** | Causa V, E o N | Rojo y **causa en palabras** | Patrón continuo hasta reconocer |
| **Grave** | G, O o no recuperable | Pantalla diferenciada | Patrón distinto hasta reconocer |

Cuatro patrones bastan. La pantalla debería mostrar estado, causa, modo leído **y su antigüedad**, autorización, edad de la imagen, EKF, enlace y batería.

Limitaciones del aviso desde Python: no suena si el proceso se bloquea; un sonido síncrono **bloquea el ciclo**; depende del audio del equipo; el piloto mira al dron; y un aviso sobre el enlace llega con su retardo.

| Alternativa | ¿Detecta bloqueo del programa? | Comentario |
|---|---|---|
| Sonido asíncrono en el mismo proceso | No | Sencillo |
| **Proceso vigía** que avisa si falta un latido | Sí, incluida la caída | Coste bajo-medio; no detecta la caída del PC |
| Zumbador de la Pixhawk | Independiente del PC | Eventos propios del autopiloto |
| Mission Planner con voz | Independiente del AUD | Reparto del enlace (§14) |
| Alarma de la emisora | Independiente del PC | Por verificar en FS-i6X |

Recomendación: **señal por ausencia** (vigía) más pantalla, manteniendo los avisos del autopiloto. El aviso nunca emite órdenes, su fallo no altera el control y se registran petición, emisión y reconocimiento (D-20).

---

## 12. Registro persistente

### 12.1 Situación actual [C]

Un único `registro_failsafe_dryrun.txt`, en modo añadir y con búfer de línea.

- Se abre **después** de conectar y calibrar: los bloqueos y fallos de arranque no se registran en él.
- Sin versión, hashes, parámetros, hora por línea ni identificador de sesión.
- No guarda MRE, esquinas, pose, resultado de publicar visión (`estado_vision_tx`), **motivo del rechazo del EKF** (se descarta, AUD:2004), heartbeat, batería ni actitud.
- **Un error de escritura (disco lleno) termina el programa** con emergencia: el registro puede causar una incidencia (R-58).
- Escribe y hace `print` dentro del ciclo. En Windows, seleccionar texto en la consola o arrastrar la ventana podría detenerlo [?].
- El nombre sugiere un ensayo sin control, aunque se use con control.

### 12.2 Propuesta

Una carpeta por sesión, creada **antes** de cualquier conexión:

```text
registros/2026-11-25_175911_a3f2/
  sesion.json     configuración y entorno; se completa al cerrar
  eventos.jsonl   un evento por línea
  ciclos.csv      una fila por frame
  resumen.txt     legible; se genera a partir de los anteriores
  autopiloto/     .BIN, .param y .tlog copiados tras la prueba
```

JSONL para eventos heterogéneos, CSV para análisis y gráficas, TXT para lectura y redacción. El TXT se deriva de los otros para que haya una sola fuente de datos.

| Archivo | Contenido |
|---|---|
| `sesion.json` | ID; inicio y fin (UTC y reloj de alta resolución); motivo de cierre; commit y SHA-256 del programa y del npz; Python y bibliotecas; variables `AUD05_*`; cámara; firmware e ID si están; parámetros leídos; estado inicial; escenario; **clase de ensayo** (offline, SITL, banco, físico) |
| `eventos.jsonl` | Arranque, cierre, reinicios, transiciones con causa, incidencias, recuperaciones, autorización, reconocimiento, cambios de modo y armado, conexión, errores y trazas, avisos, supervisores, inhibiciones |
| `ciclos.csv` | Frame; t de captura, proceso y envío; dt; ID, MRE, Z cruda y filtrada, velocidad y covarianza; motivo de rechazo; estado y causa; modo, heartbeat, EKF y sus edades; pose; resultado de publicar; consigna calculada, solicitada y **encolada**; batería; cola y descartes |

Debe escribirse "encolada", nunca "ejecutada".

### 12.3 Calidad

| Aspecto | Criterio |
|---|---|
| Separación | El ciclo entrega a una cola **acotada** y un hilo escribe. Cola llena: se descarta la fila y **se cuenta**; nunca bloquea. Eventos críticos con prioridad |
| Fallo de escritura | Se avisa; no cambia el estado de control |
| Cierre inesperado | Volcado cada ≈1 s y por evento crítico. Sin marca de fin = sesión interrumpida |
| Integridad | SHA-256 al cerrar; no se reabren sesiones |
| Rotación | Una carpeta por sesión; sin borrado automático; comprobar espacio al iniciar |
| Volumen | ≈300 B × 30 Hz ≈ 9 kB/s ≈ **0,5 MB/min** (estimación) |
| Rendimiento | p99 del ciclo con y sin registro |
| Vídeo | Opcional y separado: lo más útil para reproducir la percepción y lo más costoso (D-19) |
| Sincronía | Pares hora del PC / tiempo del autopiloto para alinear con el `.BIN` |
| Repositorio | Datos pesados fuera de Git; índice de ensayos versionado |

Un hilo no cubre el bloqueo del intérprete: el `.BIN` es la fuente independiente, hoy sin datos estando desarmado (R-51).

---

## 13. Comunicaciones

| Evento | Situación | Requisito |
|---|---|---|
| Pérdida de enlace | Solo antes de control | RQ-20 |
| Heartbeat obsoleto | Valor que puede congelarse | RQ-21 |
| Estado del autopiloto obsoleto | Caché sin edad | RQ-22 |
| Cámara sin datos | Sin límite de tiempo | RQ-23 |
| Bucle bloqueado | Sin watchdog independiente | RQ-24 |
| Excepción | Emergencia y cierre; parada no confirmada | RQ-25 |
| Tiempo incoherente | `dt` acotado; sin edad de captura | RQ-26 |
| Fallo de transmisión | **No observable con DroneKit** | RQ-27 |
| Reinicio de PC o autopiloto | Sin memoria ni detección | RQ-28 |
| Cambio inesperado de modo | Solo GUIDED / no GUIDED | RQ-29 |

Evidencia de DroneKit [L]:

- `send_mavlink` → `MAVWriter` → **cola sin límite**. El hilo de salida captura los errores; **solo un fallo al codificar llega al programa**. `resultado_transporte="OK_ENVIADO"` significa "encolado".
- Si ese hilo muere por error, los envíos siguen "correctos"; tras una congestión podría emitirse una ráfaga de órdenes antiguas.
- `vehiculo.flush()` equivale a `commands.upload()`: **subida de misión**. Sin misión modificada no hace nada; no confirma envíos.
- Sin heartbeat 30 s, el hilo de entrada termina y el error queda en un atributo que el AUD no consulta.
- Heartbeat propio cada segundo, ID 255, independiente del bucle principal.

En 4.5.7 el failsafe GCS mira el último heartbeat de `SYSID_MYGCS` (255) [F]. **Mission Planner y el programa comparten ese ID por defecto**: mientras uno viva, la caída del otro no se detecta; y si el bucle se bloquea con el proceso vivo, tampoco.

Añadidos:

- El socket UDP **descarta los errores de envío** y transmite a **todas** las direcciones que le hayan escrito [L].
- Usa `SO_REUSEADDR`: en Windows dos programas pueden abrir 14550, con reparto no garantizado (R-61) [L][?].
- **Al cerrar se descartan los mensajes pendientes [S]:** con tres en cola y 2 ms por envío solo salió uno. El 0 de cierre suele tener margen mientras se liberan cámara y ventanas, pero no está garantizado (R-59).
- Si el hilo de salida muere, los mensajes siguen acumulándose sin enviarse ni avisar [L].

**Qué puede unificarse.** Un mecanismo de **"dato con marca de tiempo y antigüedad máxima"** cubre heartbeat, modo, armado, EKF, posición, RC, batería, imagen y pose. Un **"latido vigilado desde fuera del hilo"** cubre bloqueos de cámara, bucle, registro e hilos de DroneKit.

**Qué debe seguir siendo independiente.** (1) Supervisión de Python, en otro proceso; (2) protección ante PC caído, en el autopiloto; (3) intervención, por RC; (4) coherencia visión-EKF, que no es una cuestión de antigüedad; (5) reinicios, que se detectan por discontinuidad; (6) imagen congelada, que llega a tiempo pero no cambia.

---

## 14. Mission Planner y EKF Origin

### 14.1 Procedimiento anterior frente al código

| Elemento | ¿En el código? |
|---|---|
| Fijar EKF Origin | **No.** No se envía `SET_GPS_GLOBAL_ORIGIN` ni se consulta el origen |
| Desconectar Mission Planner | **No.** Solo un puerto, 14550, que sería el motivo plausible [?] |
| Iniciar después Python | Solo es compatible; no se comprueba el orden |
| Referencias a Mission Planner | Mensajes y comentarios (775, 805, 1885) |

### 14.2 Conceptos que pueden confundirse

| Concepto | Qué es | Quién lo fija |
|---|---|---|
| **Origen EKF** | Latitud/longitud/altura del cero del marco local | GPS, GCS o script |
| **Home** | Referencia de RTL y altura relativa | Autopiloto/GCS |
| **Origen local NED** | El mismo cero, en metros | EKF |
| `AUD05_EKF_ORIGEN_X/Y/Z_WALL_M` | Posición de ese cero **respecto a la pared**, medida a mano | Operador |
| Altura del marcador | 1,5 m fijos en el código | Constante |
| Origen del cuerpo | Punto de referencia de los offsets | Operador; en el EKF, la IMU |

Dependencia crítica: con visión externa, **el cero horizontal lo define la propia pose publicada**: el EKF inicia su posición con ella [F]. El valor `AUD05_EKF_ORIGEN_*` es una convención que debe ser coherente, no un dato leído del EKF. Fijar el origen geográfico no establece la relación con la pared.

### 14.3 Qué se sabe

- Documentación: "If no GPS is attached … the EKF origin must be set before the EKF can start estimating its position"; visión a 4 Hz o más; se prefiere `ODOMETRY` [D].
- Código 4.5.7: `readyToUseExtNav` exige alineación de inclinación, datos y fuente ExternalNav; **no comprueba el origen**. La posición geográfica sí lo necesita [F]. Esto matiza la frase anterior: estimación local y posición global son distintas.
- Si ya hay origen, `SET_GPS_GLOBAL_ORIGIN` se ignora [F]. Con POSXY=GPS y ayuda absoluta se rechaza.
- El mensaje visto en el firmware no guarda el origen en parámetros; su persistencia tras reinicio no se ha verificado. La documentación cita un script Lua; `SCR_ENABLE=0` [P].
- Con `VISO_TYPE=0` y fuentes GPS, **el procedimiento antiguo no bastaría con la configuración actual** para usar visión.

### 14.4 Incertidumbres

| Cuestión | Tierra | SITL | Docs |
|---|---|---|---|
| ¿Persiste el origen al desconectar Mission Planner? ¿Y al reiniciar? | X | X | |
| ¿Es necesario para LOCAL_POSITION y para GUIDED? | X | X | X |
| ¿Home se fija automáticamente con ese origen? | X | X | X |
| ¿Qué ocurre si aparece un fix GPS después? | | X | X |
| ¿Cómo se reparte 14550? ¿Qué vía física usa el PC? | X | | |
| ¿Cesar Mission Planner dispara el failsafe GCS antes de iniciar Python? | X | X | X |
| ¿Se conserva la fusión al reiniciar Python? | X | X | |
| Coherencia de brújula, rumbo de pared y alineación VISO | X | X | X |

Sobre la sexta: el failsafe se evalúa si alguna vez se vio un GCS 255; con 5 s sin heartbeat se activa, aunque **desarmado no ejecuta acción** [F].

Con el enlace ESP8266 [H], desconectar Mission Planner pudo deberse a compartir el puerto 14550 (R-61) o a un límite de clientes del módulo [?]. No puede concluirse que el procedimiento histórico siga siendo necesario ni suficiente.

---

## 15. Contradicciones

| ID | Contradicción | Evidencia |
|---|---|---|
| C-01 | Maestro: pérdida con watchdog 0,5 s. AUD: emergencia al primer frame. `percepcion.py`: degradación hasta 0,5 s | Maestro §4E; AUD:317; `percepcion.py` |
| C-02 | 0,5 s de ciclo frente a 0,25 s de publicación | AUD:87, 102, 829 |
| C-03 | La pasarela permite 0 enclavada; el ciclo lo bloquea | AUD:524 / 1113 |
| C-04 | Máscara "solo Vx/Vy" frente a 4.5.7 | AUD:93-95; §2 |
| C-05 | El AUD exige ExternalNav y VOXL; `.param`: GPS y VISO desactivado | AUD:783-789; [P] |
| C-06 | Indoor sin GPS; failsafes RTL con GPS y home | [P] |
| C-07 | Maestro §4G: GUIDED y transmisión reales **no son objetivo** de esta fase; AUD y la auditoría los tratan | Maestro; AUD |
| C-08 | Maestro: AUD es copia que no debe alterarse. Fase actual: es el **programa principal** | Maestro §7; encargo |
| C-09 | "Rearme supervisado" no distingue desenclavar y autorizar | AUD:254, 2111 |
| C-10 | Se comprueba "enlace_verificado" con un valor que puede congelarse | AUD:183; [L] |
| C-11 | Maestro: salto según dt real; AUD: 40 cm fijos | Maestro §4C; AUD:401 |
| C-12 | Altura: AUD publica Z visual y acepta barómetro en el EKF | AUD:787 |
| C-13 | UT-15f simula un error de envío que DroneKit no propaga | AUD:1471; [L] |
| C-14 | Comentario: 10 observaciones antes de publicar "canal separado"; un fallo de ese canal detiene el control | AUD:1091-1110 |
| C-15 | README: calibración sin confirmar, RunCam; AUD: "RunCam Nano 2" | README; AUD:72 |
| C-16 | Maestro y README no mencionan autorización, SWD, armado ni failsafes RTL | — |
| C-17 | AUD emite covarianza NaN por diseño; no se transmite | AUD:835; [S] |
| C-18 | Maestro: versión 4.5.7 "en la comprobación aportada"; `.param` sin versión | Maestro §3 |
| C-19 | Intención: intervención manual, reposicionamiento y reautorización. AUD: desenclava solo **desarmado**; fallo de transporte, nunca en el proceso | Encargo; AUD:254-281 |
| C-20 | Skydroid figura en el encargo, no en componentes, código ni `.param`; el enlace documentado es ESP8266 | [H][P] |
| C-21 | Batería 3S frente a parámetros 4S | [H][P] |
| C-22 | El validador admite 20 cm; el marcador centrado no cabe por debajo de ≈28 cm | AUD; [S] |
| C-23 | Publicación prevista a 30 Hz; ≈16 Hz efectivos | §10.2 |
| C-24 | Constante "segundos máximos sin visión" = 0,5 s; emergencia real en un frame | AUD:87, 317 |
| C-25 | `requirements.txt` fija NumPy 2.2.6 sin DroneKit; el entorno que ejecuta el AUD usa 1.26.4 y DroneKit | Inventario 00 §5 |
| C-26 | Maestro: PyMAVLink; AUD y componentes: DroneKit | Maestro §3; [H] |
| C-27 | Componentes cita YOLOv8, fuera del alcance actual | [H] |
| C-28 | Registro: el maestro pide reproducibilidad; el AUD no identifica sesión ni versión | Maestro §4F; §12 |

C-15 está resuelta en documentos. C-07 y C-08 quedan resueltas por el encargo (AUD modificable y GUIDED dentro de alcance), pero **maestro y README no se han actualizado** (D-01, D-02).

---

## 16. Matriz de requisitos

Estados: **IV** implementado, no verificado · **P** parcial · **NI** no implementado · **X** contradictorio · **PD** pendiente de decisión · **NE** no evaluable. **Ningún requisito alcanza "Implementado y verificado".** Los valores temporales (T) se fijarán por decisión (D-14).

| ID | Requisito | Justificación | Estado | Evidencia | Riesgo si no se cumple | Verificación |
|---|---|---|---|---|---|---|
| RQ-01 | Firmware y placa coinciden con una lista aprobada; si no, no hay control | Interpretación depende de versión | NI | AUD sin consulta | R-01, R-10 | Prueba con versión distinta |
| RQ-02 | La configuración leída coincide con una referencia con hash | `.param` incompatible | P | 781-797 parcial | R-36 | Alterar cada parámetro en mock/SITL |
| RQ-03 | Ninguna condición crítica depende solo de autodeclaración | Variables persisten | X | 1866-1886 | R-11 | Inspección y prueba negativa |
| RQ-04 | Calibración ligada a cámara, resolución y error documentados | Otra cámara pasa | P | 541-638 | R-16 | Cámara/npz incorrectos |
| RQ-05 | Sin autorización explícita y vigente no se emite movimiento, aun en GUIDED | Modo ≠ autorización | NI | §6 | R-12 | Matriz modo × autorización |
| RQ-06 | Autorización activa al arrancar o reconectar no se acepta sin nuevo acto | Interruptor olvidado | NI | — | R-12, R-43 | Arranque con señal activa |
| RQ-07 | El piloto revoca en un tiempo ≤ T definido, sin depender del PC | Autoridad final | NE | Canal 5 [P] | R-45 | Banco y SITL |
| RQ-08 | Estados de §6.2 representados y registrados por separado | Confusión | P | FSM | R-12 | Revisión y pruebas |
| RQ-09 | No hay movimiento si el estado de armado/vuelo no es conocido y admitido | No consultado | NI | — | R-13 | Matriz armado × orden |
| RQ-10 | Desenclavar no restituye autorización ni control | Recuperación implícita | X | [S] 20 frames | R-43 | Rearme en GUIDED |
| RQ-11 | Tras rearme se descartan medidas, colas y temporizadores antiguos | Datos conservados | P | 254-281 | R-43 | Inspección tras rearme |
| RQ-12 | El reinicio del proceso no borra un incidente sin reconocimiento | Elude enclavamiento | NI | — | R-43 | Reinicio en emergencia |
| RQ-13 | Política de pérdida única, por duración y tipo, aprobada | Tres reglas | X | C-01, C-02 | R-05, R-41 | Matriz de huecos |
| RQ-14 | Publicación de navegación y autorización de control son independientes | Acoplamiento | X | 1095-1110 | R-02, R-05 | Fallo de cada canal |
| RQ-15 | Cada imagen tiene edad estimada; superada la máxima, no se usa | Buffer | NI | 1952-1953 | R-07 | Retardo inyectado |
| RQ-16 | Se detecta imagen repetida o congelada | Falsa validez | NI | — | R-07 | Vídeo congelado |
| RQ-17 | Tasas de falso positivo y rechazo medidas con datos reales | Umbrales preliminares | NE | Sin grabaciones | R-20, R-28 | Conjunto etiquetado |
| RQ-18 | Error y latencia de la estimación acotados en el rango de uso | Retardo conocido | NE | Simulación | R-19 | Ensayo con referencia |
| RQ-19 | La orden se interpreta con signo, eje y magnitud esperados | Máscara | X | R-01 | R-01 | SITL |
| RQ-20 | Pérdida de enlace detectada en ≤ T durante control | Solo antes | NI | 339 | R-04 | Corte en SITL |
| RQ-21 | Edad del heartbeat medida de forma que no se congele si muere un hilo | Caché | X | [L] | R-39 | Matar hilo de entrada |
| RQ-22 | Modo, armado y EKF con edad; obsoletos = desconocidos | Caché | NI | 1958 | R-21 | Detener mensajes |
| RQ-23 | Lectura de cámara acotada en tiempo | Bloqueo | NI | 1952 | R-06 | Cámara que no responde |
| RQ-24 | Un supervisor independiente detecta bucle bloqueado | Hilo único | NI | — | R-06, R-40 | Bloqueo inyectado |
| RQ-25 | Excepción en cualquier fase lleva a un estado definido y registrado | Parada sin confirmar | P | 2129-2193 | R-14 | Inyección por fase |
| RQ-26 | Tiempos monótonos coherentes y traza a captura | Reloj de pared | P | 826, 833 | R-08 | Salto de reloj |
| RQ-27 | Se distingue encolado, transmitido y recibido; órdenes caducan | Cola | X | [L] | R-38 | Socket caído, congestión |
| RQ-28 | Reinicio del autopiloto o PC detectado; invalida el permiso | Sin detección | NI | — | R-04 | Reinicio en SITL |
| RQ-29 | Todo cambio de modo tiene transición definida y no enclava por sí mismo | R-02 | X | [S] | R-02, R-44 | Todas las transiciones |
| RQ-30 | Ante PC muerto, el vehículo cesa el movimiento en ≤ T | `GUID_TIMEOUT` | NE | 3 s [P] | R-03 | SITL |
| RQ-31 | Tras cada fallo, la última orden y su cese están definidos | Orden persistente | X | [S] | R-03 | Matriz de fallos |
| RQ-32 | EKF, fusión real y discrepancia con visión se vigilan en cada ciclo | Solo antes | NI | 339 | R-04, R-29, R-42 | SITL con degradación |
| RQ-33 | Ningún failsafe automático provoca ascenso o desplazamiento no admisible indoor | RTL | X | [P][F] | R-35 | SITL por failsafe |
| RQ-34 | El armado exige comprobaciones previas aprobadas | Desactivadas | X | `ARMING_CHECK=0` | R-34 | Banco |
| RQ-35 | Tensión de batería fiable, con acción definida | Valor inverosímil | X | [P] | R-37 | Multímetro |
| RQ-36 | Límites espaciales y de altura independientes del programa | Sin geocerca | NI | [P] | R-46 | SITL |
| RQ-37 | Marco, rumbo, extrínsecos y origen verificados con movimiento conocido | Manual | NI | 644-677 | R-17, R-48 | Banco, desplazar a mano |
| RQ-38 | Fuente y guiñada del EKF coherentes con la pose publicada | Brújula/rumbo | NE | [P] | R-10, R-48 | Banco y log |
| RQ-39 | Origen EKF y home con estado conocido antes de operar | No consultado | NI | §14 | R-35 | SITL y banco |
| RQ-40 | Saltos o reinicios de pose notificados y gestionados | Contador ausente | NI | [S] | R-30 | Hueco y reanudación |
| RQ-41 | Incertidumbre y velocidad publicadas caracterizadas | Diferencia cruda | NI | 847-861 | R-09 | Ruido medido |
| RQ-42 | El failsafe GCS distingue programa y estación | Mismo ID | X | [L][F] | R-40 | Cerrar cada uno |
| RQ-43 | Enlace con margen de ancho de banda y latencia medidos | Desconocido | NE | 3870 B/s | R-49 | Medida |
| RQ-44 | Registro con versión, configuración, hashes, tiempos, decisiones y órdenes | Texto libre | P | 1941-2090 | R-25 | Reconstrucción de ensayo |
| RQ-45 | Registro del autopiloto disponible en pruebas en tierra | Desactivado | NI | `LOG_DISARMED=0` | R-51 | Banco |
| RQ-46 | Entorno del AUD reproducible y pruebas sobre el código que emite | Duplicado | NI | Inventario §5 | R-31, R-33 | Instalación limpia |
| RQ-47 | Una sola implementación de percepción, trazable | Dos | PD | Inventario §4 | R-19, R-32 | Comparación |
| RQ-48 | Solo emisores autorizados pueden enviar órdenes | UDP abierto | NI | 1904; `SYSID_ENFORCE=0` | R-24, R-47 | Emisor ajeno |
| RQ-49 | Autorización por flanco, de un solo uso, con caducidad y anulada por incidencia | Persistencia | NI | §6.3 | R-12, R-43 | Matriz de flancos y niveles |
| RQ-50 | El canal de autorización tiene una única función y antigüedad conocida | RC7=RTL; DroneKit | NI | [P][F][L] | R-54, R-56 | Banco: interruptor, canal y mensaje |
| RQ-51 | El traspaso a manual se caracteriza por modo, incluida la palanca | Stabilize directo | NE | [F] | R-55 | Simulador y SITL |
| RQ-52 | La discrepancia entre SWC y modo activo es visible | Cambio solo por flanco | NI | [F] | R-64 | SITL con failsafe |
| RQ-53 | Cuatro estados con causa y recuperabilidad; INCIDENCIA→CONTROL prohibida | Simplicidad | PD | §9 | R-05, R-43 | Tabla estado × evento |
| RQ-54 | Las pérdidas breves repetidas se acumulan en ventana | Evitar elusión | NI | §7.2 | R-05 | Secuencias intermitentes |
| RQ-55 | Reloj con resolución ≤ 1 ms para dt, edades y velocidad | 15,6 ms | NI | [S] | R-52 | Medida en el equipo final |
| RQ-56 | Rango de trabajo compatible con campo de visión y actitud | 28 cm | X | [S] | R-62 | Barrido con marcador real |
| RQ-57 | Avisos visuales y sonoros por nivel, sin bloquear el ciclo | Operador | NI | §11 | R-06 | Ensayo con bloqueo |
| RQ-58 | El bloqueo de Python se avisa desde fuera del proceso | Independencia | NI | §11 | R-06, R-40 | Detener y congelar el proceso |
| RQ-59 | Registro por sesión desde antes de conectar, con metadatos | TFG | NI | §12 | R-25 | Reconstruir un ensayo |
| RQ-60 | Un fallo o lentitud del registro no altera el control y deja constancia | Acoplamiento | X | AUD:2091 | R-58 | Disco lleno, escritura lenta |
| RQ-61 | Cierre inesperado: pérdida ≤ 1 s y sesión marcada | Persistencia | NI | §12 | R-25 | Matar el proceso |
| RQ-62 | Alineación temporal entre registro y `.BIN` | Análisis | NI | §12 | R-25 | Evento común |
| RQ-63 | Se distinguen pérdida de vídeo, nieve e imagen congelada | Analógico | NI | §4 | R-57 | Apagar el emisor de vídeo |
| RQ-64 | Celdas, medida y umbrales de batería coherentes | 3S/4S | X | [H][P] | R-53 | Inspección y multímetro |
| RQ-65 | Coexistencia RC/Wi-Fi caracterizada | 2,4 GHz | NE | [H] | R-60 | Medida sin hélices |
| RQ-66 | Cada equipo de enlace identificado, con función y puerto | Skydroid | NE | C-20 | R-65 | Inventario físico |

---

## 17. Matriz de riesgos

Se mantienen los IDs. "↑" = elevado respecto a la Fase 0. No hay rebajas.

| ID | Clase | Riesgo | Cambio / nota |
|---|---|---|---|
| R-01 | Crítico | Máscara rechazada | Confirmado [F][D] |
| R-02 | Crítico | Entrada en GUIDED enclava | Confirmado; < 40 FPS |
| R-03 | Crítico | Sin 0 tras fallo de publicación | Reformulado |
| R-04 | Crítico | Sin vigilancia en control | Confirmado |
| R-05 | Crítico | Un frame retira la navegación | Confirmado en software |
| R-06 | Alto | `cap.read` sin límite | Agravado por R-40 |
| R-07 | Alto | Imágenes antiguas | Incluye congelada |
| R-08 | Alto | Reloj de pared | — |
| R-09 | Alto | Velocidad por diferencia | — |
| R-10 | Alto | `VISO_TYPE=3` | Rotación/alineación confirmadas [F] |
| R-11 | Alto | Autodeclaraciones | — |
| R-12 | **Crítico ↑** | Sin autorización | Control sin acto del operador [S] |
| R-13 | Alto | `armed` no consultado | — |
| R-14 | Alto | Emergencia no cambia modo | — |
| R-15 | Alto | Valor por defecto abierto | — |
| R-16 | Alto | Otra cámara | — |
| R-17 | Alto | Geometría manual | — |
| R-18 | Alto | Z de cámara | — |
| R-19 | Alto | Retardo Kalman | — |
| R-20 | Alto | Ambigüedad de pose | Pendiente de medir |
| R-21 | Alto | Estado incoherente en caché | — |
| R-22 | Medio | Primer ciclo lento | — |
| R-23 | Medio | E/S en el ciclo | — |
| R-24 | Medio | Puerto 14550 abierto | Ver R-47 |
| R-25 | Medio | Registro pobre | Concretado en §12 |
| R-26 | Medio | 40 cm sin dt | — |
| R-27 | **Alto ↑** | Limitador 30 Hz descarta poses | Confirmado [S]: ≈16-19 de 30 |
| R-28 | Medio | IDs duplicados | — |
| R-29 | Medio | Cuenta envíos | — |
| R-30 | Medio | Covarianza y contador | Corregido: no se transmiten |
| R-31 | Medio | Archivos sin versionar | Ahora también auditorías y `.param` |
| R-32 | Medio | Criterios discrepantes | Ver R-41 |
| R-33 | Medio | Pruebas no representativas | Ver C-13 |
| **R-34** | **Crítico** | `ARMING_CHECK=0` | [P][F] |
| **R-35** | **Crítico** | RTL por radio, GCS (GUIDED), RC7 o estima: ascenso indoor con posición válida; sin posición pasa a LAND (radio/GCS) | [P][F] |
| **R-36** | Alto | Configuración incompatible con el AUD; hoy impide control. Cambiarla retira esa barrera | [S][P] |
| **R-37** | Alto | Batería no vigilada | [P][F] |
| **R-38** | **Crítico** | Errores de envío no observables; cola sin límite ni caducidad | [L] |
| **R-39** | Alto | Heartbeat congelable | [L] |
| **R-40** | Alto | Failsafe GCS ciego al bloqueo del programa; ID compartido | [L][F] |
| **R-41** | **Crítico** | Hueco 0,25-0,5 s enclava transporte y bloquea el 0 | [S]; combina con R-03 |
| **R-42** | Alto | EKF puede informar posición válida ≈7-10 s sin visión | [F]; falta SITL |
| **R-43** | Alto | Rearme o reinicio restituye control implícitamente | [S][C] |
| **R-44** | Medio | Salir de GUIDED en `VALIDACION` enclava transporte | [S] |
| **R-45** | Alto | Guided en un extremo del interruptor; sin LAND/BRAKE, única asignación auxiliar RTL | [P] |
| **R-46** | Alto | Sin geocerca, proximidad ni telémetro | [P] |
| **R-47** | Medio | `SYSID_ENFORCE=0` y escucha en toda la red | [P][C] |
| **R-48** | Alto | Brújula indoor frente a rumbo manual | [P]; efecto [?] |
| **R-49** | Pendiente | Saturación del enlace | Vía: ESP8266 [H]; puerto y baudios sin verificar; C2 (30/11): pérdida dron→PC 1,42 % en ráfagas, ocupación ≈28 % sin visión, ≈95 % calculada con visión a 30 Hz (§ 3) |
| **R-50** | Pendiente | Guiñada (`WP_YAW_BEHAVIOR=2`) y pérdida del marcador; efecto del `init` repetido | [F][?] |
| **R-51** | Bajo | `LOG_DISARMED=0` | [P] |
| **R-52** | Alto | Reloj de 15,6 ms: dt, velocidad y cadencia erróneos | [S]; depende del equipo |
| **R-53** | Alto | Parámetros 4S con batería documentada 3S | [H][P]; banco (30/11): 3S confirmada (11,2 V con multímetro); Mission Planner muestra 655,34 V (§ 3) |
| **R-54** | **Crítico** | RC7=RTL posiblemente en SWD; su retorno puede solicitar GUIDED | [P][F]; interruptor físico [?] |
| **R-55** | Alto | Traspaso a Stabilize con palanca incoherente | [F]; efecto sin caracterizar |
| **R-56** | Alto | RC no legible con `vehicle.channels` en MAVLink 2 | [F][L] |
| **R-57** | Alto | Pérdida de vídeo sin error; imagen congelada aceptada | [C][?]; C1 (30/11): señal degradada, sin congelación observada en la app Cámara; C3 (30/11): OpenCV entrega el ruido con `ret=True` a 30 FPS, sin congelación, con detecciones ArUco espurias (§ enlaces) |
| **R-58** | Medio | Registro, consola o ventana detienen o terminan el ciclo | [C][?] |
| **R-59** | Alto | Errores UDP ocultos; mensajes descartados al cerrar | [S][L] |
| **R-60** | Pendiente | Coexistencia RC/Wi-Fi en 2,4 GHz | [H][?] |
| **R-61** | Medio | Dos programas en 14550 | [L][?] |
| **R-62** | Medio | Marcador recortado por distancia o actitud | [S] geométrico |
| **R-63** | Medio | Una sola IMU efectiva | [P][F] |
| **R-64** | Alto | Posición de SWC distinta del modo activo | [F] |
| **R-65** | Reducido | Función de Skydroid: receptor de vídeo en el PC (confirmado por la autora, 30/11; usado en C1); modelo sin identificar | C-20 |

Cambios de prioridad: **R-12** sube a Crítico porque se obtiene control sin acto del operador [S]; **R-27** sube a Alto al confirmarse [S]. **R-54** es Crítico de forma cautelar: un gesto pensado para confirmar podría ordenar RTL y después GUIDED; se revisará al conocer el interruptor.

---

## 18. Decisiones pendientes

En negrita, las prioritarias para la Fase 02.

| ID | Decisión | Recomendación |
|---|---|---|
| D-01 | ¿Dónde se modifica el AUD? | En una rama, conservando el hash original |
| D-02 | Actualizar el alcance del maestro | Sí, tras aprobar este documento |
| **D-03** | Autorización: A, B, C o D; canal de SWD | Base A o B; C condicionada |
| D-04 | Consigna en pérdida breve y prolongada | Decidir tras medir |
| **D-05** | ¿Publicación independiente del control? | Sí, según validez de la pose |
| **D-06** | Fuente horizontal, vertical y de guiñada | Una por eje, documentada |
| **D-07** | Ejes externos; quién mantiene altura, lateral y guiñada | Cerrar antes de tratar R-01 |
| D-08 | Respuesta de cada failsafe en interior | Estudiar en SITL |
| D-09 | Modos accesibles con SWC | Tras caracterizar R-55 |
| D-10 | Reparto de enlace e ID con Mission Planner | Un responsable por puerto |
| D-11 | ¿DroneKit o pymavlink? | Evaluar por R-38, R-56 y R-59 |
| D-12 | Percepción única | `percepcion.py` como candidata, tras comparar |
| **D-13** | Desenclavar en vuelo o solo desarmado; memoria de incidencias | Sin resolver (C-19) |
| D-14 | Tiempos y distancias máximas | Según medidas |
| D-15 | Qué sustituye a las autodeclaraciones | Comprobaciones con evidencia |
| **D-16** | Firmware de referencia | Confirmar versión y placa |
| **D-17** | Identidad y función de Skydroid | Dato necesario |
| **D-18** | Cuatro estados y cinco causas | Aprobar |
| D-19 | Registro de §12; ¿grabar vídeo? | Aprobar; vídeo opcional |
| D-20 | Proceso vigía para avisos | Especificar en Fase 02 |

**Información que falta:** versión y placa según Mission Planner; canales de SWC y SWD; celdas de la batería; modelo y función de Skydroid; receptor y capturadora de vídeo; si el GPS está montado; puerto y velocidad del ESP8266; procedencia de la calibración; fecha y vía de captura del `.param`.

**No verificado:** firmware, hardware físico, latencias, FPS, reacción del EKF, failsafes, ejes y signos, RC y cualquier comportamiento en vuelo. No se han inspeccionado las carpetas externas (`TFG`, `TFG-DRON-2026`, copias) ni los `.docx` del escritorio.

---

## 19. Propuesta de siguiente fase

**Fase 02 — Especificación y plan de verificación**, sin código ni vehículo:

1. Aportar la información de §18 y cerrar D-03, D-05, D-06, D-07, D-13, D-16, D-17 y D-18. D-04 y D-14 quedan pendientes de medida.
2. Especificar la tabla estado × evento, la autorización y las causas.
3. Fijar criterios de aceptación medibles para los RQ ligados a riesgos críticos.
4. Especificar registro y avisos.
5. Diseñar el plan de pruebas offline y SITL (R-01, R-03, R-05, R-35, R-40, R-42, R-64).

Orden posterior sugerido: reloj, cámara y registro **offline** → percepción única → lógica de estados con pruebas → transporte y consigna **conjuntamente** → SITL → banco sin hélices. R-01 no debe corregirse de forma aislada.

Quedan fuera parámetros, código de control, conexión con el vehículo y procedimientos de vuelo. **No se avanza a la Fase 02 sin revisión de este documento.**


---

## 20. Decisiones y correcciones de alcance comunicadas el 25/11/2026

Este apartado prevalece sobre propuestas anteriores que contradigan las decisiones aquí recogidas. No implica que los requisitos estén implementados ni validados.

### 20.1 Hardware/configuración de referencia

- Controladora: **Pixhawk 2.4.8**. Captura de Mission Planner aportada muestra ArduCopter **V4.5.7**; tratarla como evidencia documental, con verificación independiente aún pendiente.
- Batería: **3S1P, 4200 mAh**, no 4S. El `.param` descargado el 25/11/2026 a las 17:43 debe contrastarse con la batería real y su monitorización. El estado de almacenamiento informado (3,80–3,85 V/celda) no es requisito de software de percepción/control.
- GPS: sigue instalado. No asumir operación exclusivamente sin GPS; revisar las fuentes EKF efectivamente configuradas y requisitos del modo/arquitectura.
- SWC: CH5, configurado y comprobado. Se contempla como solicitud de autonomía sin confirmación extra en PC, pero el código debe verificar solicitud nueva, estado, condiciones y coherencia; el mero modo GUIDED no se considerará autorización por sí mismo.
- SWD: CH6, pero **queda descartado en esta versión**. No añadir dependencia de SWD.
- Skydroid: receptor/sistema de vídeo confirmado; falta identificar el modelo exacto y verificar el recorrido de la señal hasta Python (incluida capturadora y dispositivo de captura). No asumir fuente de cámara.
- PC: durante el trabajo con el dron se conecta a Wi-Fi «DRONE» y pierde Internet en esa conexión. Vídeo y telemetría se deben auditar como enlaces separados.
- Calibración RunCam mediante tablero de ajedrez: `calibracion_runcam.npz` se fecha **05/10/2026**; MRE reportado **0,3341 px** en el material de calibración, no incluido como metadato en el NPZ. Vídeo de la calibración y registros de ensayos previos permanecen fuera del repositorio por ahora. No modificar ni sustituir matrices sin revisión/aprobación.

### 20.2 Estados y arquitectura: criterio de revisión

La usuaria no exige nombres literales BUSQUEDA/VALIDACION/ACTIVO/EMERGENCIA; exige que se compruebe la lógica de estados existente, se reutilicen funciones y se evite duplicación o crecimiento innecesario. No crear una FSM paralela ni estados redundantes por renombrar conceptos. Documentar los estados reales, transiciones, enclavamientos y funciones existentes antes de proponer cambios.

### 20.3 Pérdida de visión y recuperación

El umbral de **0,5 s** se plantea como tolerancia orientativa a pérdidas breves/aisladas de detección, no como garantía de seguridad ni frontera universal. Deben distinguirse la pérdida de ArUco, la pérdida de imagen, los datos inválidos, la pérdida del enlace y la degradación/falta de estimación EKF. No equiparar automáticamente la pérdida de ArUco con la pérdida de estabilización del autopiloto. La política de respuesta debe ser objeto de análisis de riesgos y pruebas, no improvisarse como una orden de movimiento.

La usuaria quiere que la autonomía pueda solicitarse/recuperarse durante el vuelo o que el piloto pueda retomar control manual, sin exigir por defecto que el vehículo se desarme y vuelva a despegar para reposicionarse. Esto es un requisito de análisis, no una afirmación de que el AUD o ArduPilot ya lo permitan de forma segura. No diseñar una transición automática basada únicamente en estimaciones predichas o en un frame aislado.

### 20.4 Rechazo de distancia y dinámica

El intervalo previo de distancia (20–250 cm) y la referencia de 80 cm son valores del diseño anterior, no límites aprobados para operación. La usuaria plantea revisar el límite próximo y posiblemente usar un margen de 30–40 cm en vez de 20 cm. Debe estudiarse la geometría real de la cámara/marker, el margen de imagen, la dinámica/inercia, la latencia, el comportamiento de control al rechazar una medición y la respuesta que mantiene el autopiloto. **Rechazar una medición por distancia no equivale a ordenar alejamiento**; no debe implementarse una maniobra de evasión sin especificación y validación independiente.

### 20.5 Avisos al operador y supervisión

Se considera útil una señal visible en el PC y/o aviso acústico para alertar al observador de una incidencia relacionada con autopiloto/EKF o con el sistema, mientras otra persona pilotaría el mando. La auditoría debe identificar qué señales están disponibles y definir, de forma separada, el significado de cada alarma. No asumir que una alarma del PC constituye una protección suficiente o que el PC puede detectar todos los fallos de estabilización.

### 20.6 Arquitectura de control

Se mantiene el concepto de cascada: Python es el lazo externo que calcula una consigna (actualmente el AUD es un controlador P longitudinal); Pixhawk/ArduPilot gestiona los lazos internos de velocidad/posición, actitud, tasas y actuadores según su configuración. No ampliar Python para controlar todos los ejes ni duplicar controladores internos sin una decisión fundamentada y explícita. La auditoría debe verificar la interfaz y las consignas reales.

### 20.7 Fase actual y secuencia de trabajo

- **Fase 0 — Inventario:** realizada; `AUDITORIA_00_INVENTARIO.md` es su entregable, sujeto a actualización puntual de datos confirmados.
- **Fase 1 — Requisitos, riesgos, estados, autorización y respuesta a incidencias:** fase actual. Este documento es el entregable de análisis; propuestas de modificación se revisan y aprueban antes de editar código.
- **Fase 2 — Percepción, validación, pérdida y recuperación de ArUco:** posterior a cerrar/decidir los requisitos de Fase 1.
- **Fase 3 — Comunicaciones, interfaz de consignas, controlador externo y supervisión:** después de Fase 2, con separación clara de los lazos internos del autopiloto.
- **Fase 4 — Pruebas repetibles y verificación:** pruebas unitarias, integración, offline, simulación representativa y comprobaciones de hardware en tierra; los resultados sintéticos no se presentan como seguridad ni vuelo demostrado.
- **Fase 5 — Configuración, Mission Planner, EKF, expediente y preparación de pruebas:** verificación documental/configuracional y pruebas controladas; no se deduce un procedimiento de vuelo de una auditoría de código.

No se vuelve a denominar «Fase 0» a la actividad actual ni se crean fases nuevas por cambiar nombres de entregables.
