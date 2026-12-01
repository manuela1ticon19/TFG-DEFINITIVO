# AUDITORÍA 00 — Inventario y análisis preliminar

**Fase 0 — Inventario** · **Fecha:** 2026-11-25 · **Base:** commit `cf95f30` más 5 archivos sin versionar · **Alcance:** solo este repositorio.
**Revisión documental 2026-11-26:** numeración de fases corregida a la oficial (§10), estado de las preguntas (§9) y datos de canales y decisiones (§11). Los hallazgos técnicos no cambian.

**Conclusión de la fase:** no se declara apto para vuelo. Hay defectos reproducidos que impiden el funcionamiento previsto (§7). Ningún archivo de código se ha modificado.

**Grado de evidencia**

| Marca | Significado |
|---|---|
| **[S]** | Reproducido ejecutando el código con mocks, sin conexión ni hardware |
| **[F]** | Contrastado con el código fuente oficial de ArduPilot, etiqueta `Copter-4.5.7` |
| **[C]** | Deducido leyendo el código; no ejecutado |
| **[?]** | Hipótesis pendiente de verificar |

`Copter-4.5.7` se toma del documento maestro. El firmware realmente cargado no se ha comprobado. "AUD" abrevia `AUD-05_v5.22_vision_externa_candidata.py`; `:n` indica línea.

---

## 1. Resumen de la arquitectura

El repositorio contiene **dos programas independientes** que no se importan entre sí:

| | Programa A: AUD-05 | Programa B: percepción offline |
|---|---|---|
| Entrada | Cámara índice 0 | Vídeo, imagen o carpeta |
| Salida | MAVLink: visión externa y consigna de velocidad; log TXT | CSV, JSON y vídeo anotado opcional |
| Control de vuelo | Sí, bloqueado por variables de entorno | No existe |
| Estados | `EstadoVuelo` | `EstadoPercepcion` |
| Pruebas | 33 internas (`--test`) | 87 (pytest) |

Consecuencia: **las 87 pruebas no verifican el código que emite órdenes**. El AUD conserva sus propias versiones de detección, validador y Kalman, sin las correcciones de B.

Características del AUD: proceso único, **bucle síncrono de un solo hilo definido por el programa**; DroneKit mantiene en segundo plano sus propios hilos y el estado del vehículo en caché. Emite dos flujos MAVLink distintos:

1. `VISION_POSITION_ESTIMATE` y `VISION_SPEED_ESTIMATE`, para que el EKF los use como navegación externa.
2. `SET_POSITION_TARGET_LOCAL_NED`, con velocidad longitudinal `vx = clip(0,015·(Z_est − 80), ±0,30)` m/s y `vy = 0`.

### Elementos previstos frente a implementados

| Elemento | Situación en el repositorio |
|---|---|
| ArUco, distancia, filtrado, validación | Implementado (duplicado en A y B) |
| Controlador externo | Solo P longitudinal (AUD:930-932). Sin PI/PID ni control lateral, vertical o de guiñada |
| **SWD / confirmación del operador por canal RC** | **No existe.** No se lee ningún canal RC |
| Autorización a automático | Implícita: basta con que el modo leído sea `GUIDED` y se cumplan visión y EKF |
| Armado y cambio de modo | No se implementan; `VehicleMode` se importa pero no se usa |
| "Rearme" | Es un **desenclavamiento de la FSM** (tecla `r`, vehículo desarmado), no un armado |
| Failsafe | Enclavamiento en `EMERGENCIA` e intento de velocidad 0. No cambia de modo ni aterriza |
| Batería, altura, geocerca, obstáculos | No se supervisan |
| Origen EKF (`SET_GPS_GLOBAL_ORIGIN`) | No se envía |
| Simulación, vídeos y logs de ensayo | No hay ninguno en el repositorio |

---

## 2. Flujo de ejecución

### 2.1 AUD-05: arranque (`main`, AUD:1865)

```mermaid
flowchart TD
    I["python AUD-05...py"] --> T{"--test?"}
    T -- sí --> UT["33 pruebas internas"]
    T -- no --> G{"6 variables AUD05_ = 1"}
    G -- no --> X["Mensaje y fin"]
    G -- sí --> E{"7 variables geométricas válidas"}
    E -- no --> X
    E -- sí --> D{"DroneKit disponible"}
    D -- no --> X1["exit 1"]
    D -- sí --> C["connect udpin:0.0.0.0:14550, wait_ready"]
    C --> N{"npz legible y bien formado"}
    N -- no --> F["Excepción y cierre"]
    N -- sí --> V["Detector, VideoCapture 0, Kalman, validador, FSM, publicador"]
    V --> B["Bucle hasta q, fallo de cámara o excepción"]
    B --> F
    F --> Z["Si modo = GUIDED: intento de velocidad 0; cierre de recursos"]
```

Las 6 variables son `AUD05_HABILITAR_VUELO_AUTONOMO`, `AUD05_MAVLINK_CONFIG_VALIDADA`, `AUD05_VISION_EKF_VALIDADA`, `AUD05_MARCO_NED_VALIDADO`, `AUD05_EXTRINSECOS_CAMARA_VALIDADOS` y `AUD05_EKF_FUSION_CONFIRMADA`. Son **autodeclaraciones**: el programa no comprueba la evidencia que las respalda.

### 2.2 AUD-05: un ciclo

```mermaid
flowchart TD
    R["cap.read (bloqueante)"] --> OK{"¿frame?"}
    OK -- no --> EM["EMERGENCIA; 0 si GUIDED; fin del bucle"]
    OK -- sí --> DT{"0 < dt < 0,5 s"}
    DT -- no --> L["EMERGENCIA enclavada"]
    DT -- sí --> CAL{"Frame 640x480 y calibración"}
    CAL -- sí, sin enclavamiento --> AR["ArUco ID 0, solvePnP, validador 3 capas"]
    CAL -- no --> FSM
    AR --> PO["Pose NED (pared, extrínsecos, origen EKF)"]
    PO --> FSM["FSM y Kalman (ejecutar_paso_logico)"]
    L --> FSM
    EKF["Parámetros, heartbeat, ekf_ok, posición local, GUIDED, 10 poses"] --> FSM
    FSM --> PUB{"Medida válida, 10 consecutivos, VALIDACION o CONTROL_ACTIVO"}
    PUB -- sí --> VIS["VISION_POSITION / SPEED_ESTIMATE"]
    VIS -- error --> LT["Fallo de transporte enclavado"]
    PUB -- no --> OR
    VIS -- ok --> OR{"¿Orden?"}
    LT --> OR
    OR -- "GUIDED y CONTROL_ACTIVO" --> VEL["vx"]
    OR -- "GUIDED y EMERGENCIA" --> CERO["0"]
    OR -- resto --> NADA["Sin orden"]
    VEL --> PAS{"Enclavamiento de transporte previo"}
    CERO --> PAS
    PAS -- sí --> BLQ["No se envía nada, ni siquiera 0"]
    PAS -- no --> TX["SET_POSITION_TARGET_LOCAL_NED"]
```

### 2.3 Programa B

`procesar_offline.py` → carga npz (sin respaldo) → abre la fuente → `ProcesadorVision.procesar(frame, t)` → CSV y JSON. Usa los timestamps del contenedor o `--fps`.

### 2.4 Qué ocurre cuando falla un módulo (AUD-05)

| Fallo | Comportamiento codificado |
|---|---|
| Cámara devuelve `False` | Emergencia, intento de 0 en GUIDED y **fin del programa** |
| `cap.read` se bloquea | Bucle detenido; ningún watchdog independiente |
| Un frame sin marcador válido en `CONTROL_ACTIVO` | Emergencia enclavada hasta desarmar |
| Un frame sin marcador en `VALIDACION` | Vuelve a `BUSQUEDA` |
| npz ausente o mal formado | Aborta antes del bucle |
| Error al publicar visión | Fallo de transporte enclavado, irreversible en el proceso |
| Error al enviar velocidad | Igual, más un intento de 0 compensatorio |
| Pérdida silenciosa de enlace | No se detecta en `CONTROL_ACTIVO` (R-04) |
| Cambio de modo desde `CONTROL_ACTIVO` | Emergencia enclavada; sin orden fuera de GUIDED |
| Excepción no prevista | Emergencia, registro, 0 si GUIDED y cierre |

---

## 3. Archivos relevantes

| Archivo | Función | Git |
|---|---|---|
| `AUD-05_v5.22_vision_externa_candidata.py` (2201 líneas) | Todo el programa A, incluidas sus pruebas | Sí |
| `percepcion.py` (434) | Calibración, detección, validación, Kalman y estados offline | **No** |
| `procesar_offline.py` (240) | CLI, fuentes, registro y anotación | **No** |
| `test_percepcion.py` (424) | 87 casos sobre imágenes sintéticas | **No** |
| `requirements.txt`, `.gitignore` | Entorno del programa B | **No** |
| `calibracion_runcam.npz` | `mtx` y `dist`; sin cámara, resolución, fecha ni error | Sí |
| `00_DOCUMENTO_MAESTRO_TFG_DRON_NUEVO.md`, `README.md` | Alcance, criterios y antecedentes | Sí |

Localización por función en el AUD:

| Función | Líneas |
|---|---|
| Detección y selección de ID | 42-60, 122-153 |
| Condiciones de desenclavamiento | 156-202, 254-281, 2096-2126 |
| Estados / FSM | 208-350 |
| Validador / Kalman | 356-486 |
| Envío de velocidad / pasarela | 492-535 |
| Calibración | 541-638 |
| Pose NED / comprobación EKF / publicador | 644-873 |
| Paso lógico / ciclo integrado | 883-1182 |
| Pruebas | 1188-1848 |
| Bucle principal y cierre | 1865-2193 |

Huellas SHA-256: AUD `3db2c88d…298e`; calibración `929a1803…35c5`.

---

## 4. Archivos obsoletos, duplicados o dudosos

- **Duplicación activa:** validador, Kalman, detector y carga de calibración existen en A y B con comportamiento distinto:

| Aspecto | AUD-05 | `percepcion.py` |
|---|---|---|
| Refinado de esquinas | No | Subpíxel |
| Salto en Z | 40 cm fijos por frame | 1200 cm/s por dt real |
| Covarianza inicial | Identidad | R y velocidad desconocida |
| Pérdida de un frame | Emergencia enclavada | `DEGRADADA`, predicción hasta 0,5 s |
| Timestamps | Tras `cap.read`, reloj del PC | Del vídeo, validados |

- **Código muerto en el AUD [C]:** `factor_visibilidad` (la FSM pasa a emergencia antes), `VehicleMode`, matriz de respaldo en `main` (siempre se rechaza), `verificar_condiciones_rearme(modo_simulacion=True)` y `FRECUENCIA_VISION_MIN_HZ` salvo en el constructor.
- **README desactualizado:** la lista de estado no marca como incorporados archivos ya presentes; tampoco menciona el programa B.
- **Scripts citados en el maestro y ausentes aquí:** `Comparativa_LazoCerrado_P_PI_PID.py`, `simulacion_kalman.py`, `simulador_aterrizaje.py`, `verificacion_sistematica.py`, `simulacion_sitl_avanzada.py`, `visión_pnp_confallo.py`, `comprobacion_P_frentePIyPID.py`, y sus logs y `.BIN`.
- **Otras carpetas del escritorio** (`TFG`, `TFG DEFINITIVO`, `TFG-DRON-2026`, `TFG-DRON - copia…`): vistas por nombre, **no inspeccionadas**. El SWD y el código anterior podrían estar ahí.

---

## 5. Dependencias y versiones

| Componente | Anaconda instalada | `requirements.txt` |
|---|---|---|
| Python | 3.11.5 | ≥ 3.10 |
| NumPy | 1.26.4 | 2.2.6 |
| OpenCV | `opencv-python` 5.0.0.93 | `opencv-contrib-python` 5.0.0.93 |
| pytest | 7.4.0 | 7.4.0 |
| DroneKit | 2.9.2 | **no figura** |
| pymavlink / pyserial / future | 2.4.49 / 3.5 / 0.18.3 | **no figuran** |

- `opencv-python` 5.0.0.93 declara NumPy ≥ 2: la Anaconda está en una combinación no soportada, aunque las pruebas pasan.
- El AUD no tiene entorno reproducible. DroneKit se importa solo gracias al parche de `collections` (AUD:20-24).
- Existen Ubuntu 20.04 y 24.04 en WSL, detenidas; su contenido no se ha revisado.

Pruebas ejecutadas en esta fase (Anaconda): AUD `--test` **33/33**; pytest **87/87**. No equivalen a seguridad: las pruebas del AUD usan mocks y varias fijan como correcto un comportamiento aquí cuestionado (R-01, R-05).

---

## 6. Estados detectados

### 6.1 `EstadoVuelo` / `FSM_Seguridad` (AUD:208-350)

```mermaid
stateDiagram-v2
    [*] --> BUSQUEDA
    BUSQUEDA --> VALIDACION: medida válida
    VALIDACION --> BUSQUEDA: medida inválida
    VALIDACION --> VALIDACION: válida (cuenta a 1 si dt > 0,25 s)
    VALIDACION --> CONTROL_ACTIVO: 10 consecutivas y navegacion_ekf_valida
    VALIDACION --> BUSQUEDA: entra o sale de GUIDED (reinicio previo al frame)
    CONTROL_ACTIVO --> EMERGENCIA: medida inválida, pausa de 0,5 s o salida de GUIDED
    BUSQUEDA --> EMERGENCIA: dt inválido o de 0,5 s o más, cámara, excepción
    VALIDACION --> EMERGENCIA: lo anterior o fallo de publicación
    EMERGENCIA --> BUSQUEDA: desenclavamiento supervisado
```

| Variable | Efecto |
|---|---|
| `frames_consecutivos` | Paso a control y permiso de publicación |
| `ultimo_tiempo_visto` | Watchdog de 0,5 s y reinicio de 0,25 s |
| `en_emergencia_latched` | Fuerza `EMERGENCIA`; liberable desarmado |
| `en_fallo_transporte_latched` | Fuerza `EMERGENCIA`; **no liberable en el proceso** |
| `navegacion_ekf_valida` | Solo se evalúa en `VALIDACION` (valor por defecto `True`) |
| `modo_anterior`, `modo_pixhawk` | Reinicio o emergencia en cambios de GUIDED |
| `distancia_anterior`, `kalman.X` | Salto y consigna |
| `poses_publicadas`, `ultimo_envio` (publicador) | Condición EKF y fallo por cadencia |

Un fallo de envío también lleva a `EMERGENCIA` desde `CONTROL_ACTIVO`.

Desenclavamiento: tecla `r`, heartbeat < 2 s, `armed is False`, modo conocido, calibración válida y sin fallo de transporte. `autorizacion_operador=True` se fija en el código al pulsar la tecla.

### 6.2 `EstadoPercepcion` (`percepcion.py:243`)

```mermaid
stateDiagram-v2
    [*] --> BUSQUEDA
    BUSQUEDA --> VALIDACION: válida
    VALIDACION --> ESTABLE: 10 consecutivas
    VALIDACION --> BUSQUEDA: inválida o hueco mayor de 0,25 s
    ESTABLE --> DEGRADADA: inválida
    DEGRADADA --> VALIDACION: válida
    DEGRADADA --> BUSQUEDA: 0,5 s sin válida
    ESTABLE --> BUSQUEDA: 0,5 s sin válida
```

Además, un fallo de estimación descarta la referencia desde cualquier estado.

Ambas máquinas comparten nombres (`BUSQUEDA`, `VALIDACION`) con reglas distintas: no son intercambiables.

---

## 7. Riesgos preliminares

Severidad provisional: **Crítica** = puede causar actuación inesperada o anula la función; **Alta** = degrada una barrera; **Media** = a concretar.

### Críticos

**R-01 · La consigna de velocidad sería rechazada por ArduCopter 4.5.7. [F]**
La máscara 3559 ignora Vz pero no Vx/Vy (AUD:95). En `Copter-4.5.7`, `vel_ignore = type_mask & VEL_IGNORE` es cierto si **cualquiera** de los tres bits está activo. Con posición, velocidad y aceleración ignoradas se llega a la rama "input is not valid so stop" (`mode_guided.init(true)`). Las órdenes, incluido el 0, no actuarían como velocidad. La prueba `UT-MAVLink-mask` da por buena esta máscara y el programa registra "OK_ENVIADO".
*Precaución:* R-01 **enmascara** R-03 y R-04. Corregir la máscara de forma aislada los activaría.
*Estado (26/11/2026):* máscara corregida a 3527 en AUD-05. Sustentado solo por la lectura de la fuente (4.5.7 y, en parte, 4.7.3). Prueba B en SITL 4.7.3 completada (26/11/2026): con 3527 el vehículo siguió +0,30 y −0,30 m/s (+0,28 / −0,31 observados); con 3559 no se movió (−0,01 m/s). Evaluación `evaluacion_b_20261126_224552.csv`: 7/7 fases OK, coherente con la fuente; sin prueba en 4.5.7 ni en la Pixhawk. Ver AUDITORIA_01_REQUISITOS, R-01.

**R-02 · Entrar en GUIDED mientras se publica visión provoca un fallo irreversible. [S]**
El cambio a GUIDED reinicia la cuenta, la publicación se detiene 10 frames (≈0,33 s a 30 FPS) y al reanudarse supera 0,25 s: `FRECUENCIA_VISION_INSUFICIENTE` y fallo de transporte enclavado. Reproducido a 29 FPS: emergencia en el décimo frame, sin desenclavamiento posible. Harían falta más de 40 FPS. Entrar en GUIDED exige normalmente una posición previa, que es la que proporciona esa publicación.

**R-03 · Tras un fallo de publicación no se envía el 0. [S]**
Si la publicación falla en `CONTROL_ACTIVO`, el enclavamiento ocurre antes del despacho y AUD:1112-1115 bloquea toda orden. Reproducido: última orden +0,30 m/s y ningún envío después. Contradice la pasarela, que sí permite el 0 (AUD:524-529). El vehículo dependería de `GUID_TIMEOUT` (3 s por defecto **[F]**).

**R-04 · En `CONTROL_ACTIVO` no se vigilan EKF, parámetros ni heartbeat. [S]**
`navegacion_ekf_valida` solo se consulta al salir de `VALIDACION`. Reproducido: 60 ciclos con navegación inválida y la orden de +0,30 m/s continúa. El modo leído de DroneKit queda en caché si se pierde el enlace, y por UDP un envío sin excepción no prueba recepción. No hay ACK ni realimentación del movimiento.

**R-05 · Perder un solo frame elimina la visión externa hasta desarmar. [S]**
Con emergencia enclavada no se procesa visión ni se publican poses, aunque el marcador reaparezca (60 ciclos, 0 mensajes). Si el EKF usa esa fuente como posición horizontal, la emergencia **retira la navegación** de la que depende mantener velocidad 0, y solo se recupera en tierra. La reacción del EKF y `FS_EKF_ACTION` está sin verificar [?].

### Altos

| ID | Riesgo | Evid. |
|---|---|---|
| R-06 | `cap.read` sin límite de tiempo en un bucle sin watchdog: un bloqueo congela vigilancia y envío | C |
| R-07 | La marca de tiempo es posterior a la lectura; no mide la latencia de vídeo. `CAP_PROP_BUFFERSIZE` no se comprueba: se pueden tratar imágenes antiguas como actuales | C |
| R-08 | `VISION_*` usa el reloj de pared del PC y el instante de envío, no el de captura | C |
| R-09 | La velocidad externa es diferencia de dos poses crudas, sin filtrar: un error de 1,4 cm entre frames a 30 FPS equivale a unos 42 cm/s | C |
| R-10 | `VISO_TYPE` se exige igual a 3, que en 4.5.7 es VOXL; el 1 es MAVLink genérico. La 3 usa el controlador IntelT265, con alineación y tratamiento de reinicios propios | F |
| R-11 | La aptitud depende de variables "=1" sin evidencia; persisten entre sesiones si se definen en el sistema | C |
| R-12 | No hay SWD ni autorización RC: con el programa en marcha, pasar a GUIDED es la única autorización. Permanecer en GUIDED también permite iniciar control al cumplirse las condiciones | C |
| R-13 | No se comprueba `armed` antes de publicar ni de ordenar | C |
| R-14 | "Emergencia" no cambia de modo ni aterriza. Al fallar la cámara o salir con `q`, el programa termina y el vehículo queda en GUIDED | C |
| R-15 | `navegacion_ekf_valida=True` por defecto en FSM, paso y ciclo: una llamada que lo omita queda abierta | C |
| R-16 | `VideoCapture(0)` puede ser otra cámara; el npz no identifica la cámara y 640×480 no la distingue | C |
| R-17 | Rumbo de pared, extrínsecos y origen EKF se introducen a mano; un error válido en formato no se detecta. Se supone cámara sin inclinación y marcador a 1,5 m | C |
| R-18 | El control usa Z de cámara, no distancia en cuerpo: ignora cabeceo e inclinación. Una variación de actitud cambia la medida | C |
| R-19 | Retardo del Kalman heredado: errores del orden de 10 cm ante cambios de velocidad en simulación previa | S |
| R-20 | Pose plana con 4 puntos: posible ambigüedad de orientación. La posición NED depende de ella | ? |
| R-21 | Datos de vehículo leídos desde hilos de DroneKit sin instantánea coherente: modo, parámetros, EKF y heartbeat pueden ser de instantes distintos; el modo puede cambiar entre lectura y envío | C |

### Medios

| ID | Riesgo | Evid. |
|---|---|---|
| R-22 | Un primer ciclo ≥ 0,5 s (arranque lento de cámara) enclava emergencia en `BUSQUEDA` | S |
| R-23 | `print`, `imshow`, `waitKey` y log síncronos dentro del ciclo de control | C |
| R-24 | Escuchar en `udpin:0.0.0.0:14550`: puede competir con Mission Planner y acepta paquetes de cualquier equipo de la red | C |
| R-25 | El log es texto libre y se añade al mismo archivo: no guarda versión, calibración (hash) ni parámetros | C |
| R-26 | Salto de 40 cm por frame independiente de dt; a menos FPS es más permisivo en el tiempo, y a más FPS admite más velocidad | C |
| R-27 | Con 30 FPS y jitter, el limitador de 30 Hz puede descartar parte de las poses | C |
| R-28 | IDs duplicados en un frame: se toma el primero | C |
| R-29 | `poses_publicadas` cuenta envíos, no aceptación por el EKF | C |
| R-30 | Covarianza NaN y `reset_counter=0` fijo, también tras reinicios de pose | C |
| R-31 | Programa B sin versionar en Git: riesgo de pérdida | C |
| R-32 | Dos documentos de criterio discrepan con el código: el maestro prevé watchdog de 0,5 s y el AUD enclava en el primer frame | C |
| R-33 | Las pruebas del AUD no ejercitan `main`, DroneKit real ni ArduPilot; usan `assert`, que desaparece con `python -O` | C |

### Limitaciones de la percepción offline (B)

Sin grabaciones reales; `z_est` puede separarse de `z` en saltos admitidos; pausas menores de 0,5 s en `ESTABLE` no reinician la validación; varianzas sin ajustar.

---

## 8. Configuraciones que necesitan verificarse

Nada de lo siguiente se da por válido. La lista identifica comprobaciones **en tierra**, no una secuencia operativa.

### Referencias a Mission Planner, EKF y GUIDED en el código

| Referencia | Dónde | Comentario |
|---|---|---|
| Puerto `14550` | AUD:1904 | Compatible con reenvío; reparto con Mission Planner sin documentar |
| `VISO_TYPE=3`, `VISO_POS_X/Y/Z=0` | AUD:783-784 | Tipo dudoso (R-10). El offset se compensa en Python; posible doble compensación si cambia |
| `EK3_SRC1_POSXY/VELXY/VELZ=6`, `POSZ∈{1,6}`, `YAW∈{1,6}` | AUD:785-789 | 6 = ExternalNav en 4.5.7 **[F]**; 1 = Baro (POSZ) y brújula (YAW) |
| `ekf_ok`, `location.local_frame` | AUD:800-804 | Indicadores de DroneKit; no prueban fusión de visión |
| GUIDED | AUD:879-955, 1960-2036 | Solo se lee; el programa no cambia el modo |
| GPS, origen EKF | — | Sin lectura ni envío. `AUD05_EKF_ORIGEN_*` es geometría local, no el origen global del EKF |

No se comprueban: versión de firmware, `AHRS_EKF_TYPE`, `EK3_ENABLE`, `GPS_TYPE`, `EK3_SRC_OPTIONS`, otros conjuntos `EK3_SRC2/3`, `VISO_DELAY_MS`, `VISO_*_M_NSE`, `GUID_TIMEOUT`, `FS_EKF_*`, `FS_GCS_*`, `FS_THR_*`, `FLTMODE*`, `RCx_OPTION` ni `ARMING_CHECK`.

### Verificaciones en tierra necesarias

| Tema | Comprobación |
|---|---|
| Firmware | Versión y placa exactas; compilación con visión externa incluida |
| Parámetros | Archivo `.param` completo, fechado, contrastado con la documentación de esa versión |
| Visión externa | Recepción y fusión en log DataFlash (mensajes `VISP`, `VISV`, `XKF*`), signos y ejes moviendo el vehículo a mano, sin hélices |
| Origen EKF sin GPS | Cómo se fija, quién lo fija y si persiste |
| Consigna | Máscara y marco en SITL con la misma versión; confirmar R-01 |
| Failsafe | Reacción en SITL a pérdida de visión, de enlace, de GCS y de proceso |
| Piloto | Canal y posiciones de modo; recuperación del mando desde cada modo |
| Cámara | Índice, modelo, resolución nativa, FPS y latencia medidos |
| Calibración | Procedencia, resolución, fecha y error de reproyección |
| Geometría | Lado y altura del marcador, extrínsecos, rumbo, diccionario e ID impresos |
| Red | Puertos y reparto entre Mission Planner y el programa |

### Documentación oficial a consultar

- ArduPilot: *Copter Commands in Guided Mode* (máscaras admitidas), *Non-GPS Navigation* y *MAVLink/External Position Estimation*, *EKF Source Selection and Switching*, *EKF Failsafe*, *GCS Failsafe*, lista de parámetros de la versión exacta.
- Fuente consultada en esta fase: `ArduPilot/ardupilot`, etiqueta `Copter-4.5.7` (`ArduCopter/GCS_Mavlink.cpp`, `ArduCopter/Parameters.cpp`, `AP_VisualOdom`, `AP_NavEKF_Source.cpp`). Las páginas de documentación no se han revisado aún.
- MAVLink: definiciones de `SET_POSITION_TARGET_LOCAL_NED`, `VISION_POSITION_ESTIMATE`, `VISION_SPEED_ESTIMATE` y `SET_GPS_GLOBAL_ORIGIN`.
- Mission Planner: reenvío MAVLink y gestión del origen EKF.

---

## 9. Preguntas pendientes

1. ¿Es el AUD-05 el programa que se pretende ejecutar, o hay otro posterior en otra carpeta?
2. ¿Dónde está, si existe, la lógica SWD? ¿Qué canal, posiciones y semántica se quieren?
3. ¿Debe el programa B sustituir a la percepción del AUD?
4. ¿Qué debe ocurrir al perder la visión: tolerar 0,5 s (maestro) o emergencia inmediata (AUD)? ¿Qué modo debe asumir el vehículo?
5. ¿La navegación horizontal será realmente por visión externa, o existe otra fuente (flujo óptico, balizas)?
6. ¿Qué hardware y firmware exactos? ¿Hay un `.param` actual?
7. ¿Por qué se eligió `VISO_TYPE=3`?
8. ¿Con qué cámara y resolución se hizo la calibración?
9. ¿Se conservan logs `.BIN`, vídeos y scripts de los ensayos citados?
10. ¿Cómo se comparte el enlace con Mission Planner, y qué ocurre si se cae el PC?

**Estado al 26/11/2026** (detalle en `AUDITORIA_01_ESTADOS_AUTORIZACION_RECUPERACION.md`):

| # | Estado |
|---|---|
| 2 | Respondida: SWD está en CH6 y **queda descartado** en la versión actual. No hay lógica SWD que buscar |
| 4 | Pendiente. La política de pérdida de visión corresponde a la Fase 2; la intervención voluntaria del piloto no debe clasificarse automáticamente como avería |
| 5 | Pendiente (A-12 de la auditoría 01): el `.param` del 25/11 usa GPS como fuente horizontal; el AUD exige visión externa |
| 6 | Parcial: Pixhawk 2.4.8, ArduCopter V4.5.7 según captura; `.param` del 25/11/2026 17:43 disponible (§11) |
| 1, 3, 7-10 | Sin cambios |

---

## 10. Fases posteriores (numeración oficial)

Cada fase requiere revisión y aprobación antes de pasar a la siguiente. *La versión del 25/11 de esta sección usaba una numeración propia (01 a 08); se sustituye por la oficial, redistribuyendo el mismo contenido sin alterar los hallazgos.*

| Fase oficial | Contenido procedente de este inventario | Salida |
|---|---|---|
| 0 — Inventario | Este documento | Inventario y riesgos preliminares |
| 1 — Estados, autorización y recuperación | Decisiones de diseño de §9 (1-5); comportamiento ante pérdidas; inicio del control; FSM y enclavamientos (R-02 a R-05, R-11 a R-15, R-21, en su parte de estados) | Especificación de estados y requisitos (`AUDITORIA_01_*`) |
| 2 — Visión y pérdida de ArUco | Percepción con datos reales y geometría (R-09, R-16 a R-20, R-26, R-28); cámara y temporización de captura (R-06, R-07, R-22) | Errores, tasas, latencia y FPS medidos |
| 3 — Comunicaciones, controlador y arquitectura de órdenes | Interfaz MAVLink y EKF contra la versión exacta (R-01, R-08, R-10, R-30); transporte (R-03, R-04); concurrencia y ciclo (R-23, R-27) | Tabla de mensajes y parámetros |
| 4 — Pruebas reproducibles | Integración en SITL con inyección de fallos; banco sin hélices: ejes, fusión y failsafe | Evidencia reproducible, logs |
| 5 — Configuración y dossier técnico | Parámetros, Mission Planner, EKF y verificaciones en tierra de §8 | Configuración de referencia y dossier |
| 6 — Validación final y evaluación de riesgos | Revisión global de riesgos residuales | Dictamen con limitaciones, sin presuponer aptitud |

Las correcciones de R-01, R-03 y R-04 deberían abordarse **conjuntamente**, por el enmascaramiento descrito en R-01.


---

## 11. Actualización de datos confirmados y aclaraciones (25/11/2026)

Esta revisión puntual no reabre la Fase 0 ni autoriza cambios de código. Complementa las conclusiones del inventario con aclaraciones posteriores de la usuaria.

- **Placa:** Pixhawk 2.4.8.
- **Firmware mostrado:** ArduCopter V4.5.7, según la captura de Mission Planner aportada. La imagen se conserva como evidencia; la comprobación independiente de firmware/binario sigue siendo una limitación.
- **Batería:** 3S1P, 4200 mAh, 11,1 V nominales, 35C. No es 4S. Las celdas se encuentran actualmente en torno a 3,80–3,85 V; se trata de un dato de estado y no una variable de percepción/control. El `.param` de 25/11/2026 17:43 debe analizarse con esta batería real en mente y cualquier inconsistencia de monitorización energética permanece como hallazgo, no se corrige automáticamente.
- **GPS:** sigue instalado. La auditoría no debe asumir plataforma sin GPS; debe identificar fuentes EKF reales y requisitos asociados.
- **SWC:** CH5, configurado y comprobado por la usuaria. Se contempla como señal de solicitud de autonomía, sin confirmación adicional en el PC. Su lectura y semántica real en AUD-05 deben comprobarse. *(26/11)* Posiciones confirmadas: **baja = GUIDED, intermedia = ALT_HOLD, alta = STABILIZE**. El PWM de cada posición está pendiente de comprobar frente a las bandas `FLTMODE1-6` del `.param` (auditoría 01, §9.3). El AUD no lee CH5: solo el modo resultante.
- **SWD:** CH6 está configurado, pero la usuaria decide descartarlo para esta versión. El análisis/implementación no debe depender de SWD.
- **Skydroid:** receptor/sistema de vídeo confirmado y se debe añadir a `COMPONENTES DRON.md`. Aún falta comprobar el modelo exacto y el trayecto de vídeo hasta la entrada de Python (receptor, salida, capturadora, fuente OpenCV). No se presupone una cámara USB directa ni que la señal de Skydroid llegue al PC sin capturadora.
- **Wi-Fi:** durante el trabajo con el dron, el PC se conecta a la red «DRONE» y pierde acceso a Internet por esa conexión. Deben tratarse como rutas separadas la telemetría y el vídeo, hasta verificar el cableado y los dispositivos.
- **Calibración:** RunCam, tablero de ajedrez y compensación de distorsión de lente. Archivo NPZ fechado **05/10/2026**, no 25/11. El MRE informado en la documentación/registro de calibración es 0,3341 px, pero el NPZ no almacena ese metadato. La grabación de pantalla y los vídeos de pruebas quedan fuera del repositorio por ahora; se considerarán al repetir/validar. No recalibrar ni alterar el archivo sin justificación y aprobación.

- **CH7** *(26/11)*: función **pendiente de identificación**. La fotografía del `.param` contiene `RC7_OPTION=4`; no consta qué interruptor físico emite CH7 ni si la placa conserva ese valor. No se le atribuye función definitiva.

La Fase 0 (inventario) ya se realizó. La actividad actual es la **Fase 1 — Estados, autorización y recuperación**, con esta actualización documental de datos de hardware. Los cambios de código se mantienen sujetos a revisión de hallazgos y aprobación, y no se deben duplicar estados/funciones por mera diferencia de nomenclatura.

### 11.1 Decisiones de la Fase 1 que afectan a la lectura de este inventario (26/11/2026)

- Se mantienen los cuatro estados existentes del AUD; no se crean estados nuevos.
- La selección de GUIDED por el piloto puede representar la intención de iniciar el automático; no se introduce por defecto otra autorización. **R-12 se mantiene como hallazgo**; su objeto pasa a ser la semántica de nivel y la falta de relación temporal entre selección e inicio (auditoría 01, §12.1).
- El cambio voluntario de GUIDED a ALT_HOLD o STABILIZE no se clasifica automáticamente como avería. La fila "Cambio de modo desde `CONTROL_ACTIVO`" de §2.4 describe el comportamiento actual, que la auditoría 01 registra como defecto (I-01, RQ-67).
