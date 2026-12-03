# AUDITORÍA 01 — Estados, autorización y recuperación

**Fase 1 — Estados, autorización y recuperación** · **Revisión 2:** 2026-11-26 (revisión 1: 2026-11-25)
**Programa auditado:** `AUD-05_v5.22_vision_externa_candidata.py` ("AUD"; `:n` = línea), 2201 líneas, SHA-256 `3db2c88d…298e`, sin cambios desde la Fase 0 (recomprobado el 26/11).

Este documento no declara el sistema apto para vuelo. No se ha modificado código, parámetros, configuración de Mission Planner ni calibración, ni se ha conectado con ningún vehículo.

| Marca | Significado |
|---|---|
| **[C]** | Hecho leído en el código |
| **[S]** | Reproducido ejecutando el código real con vehículo, cámara y detector simulados (Sxx, Mxx: revisión 1; Vxx: revisión 2) |
| **[L]** | Leído en la biblioteca instalada (DroneKit, Python 3.11) |
| **[F]** | Leído en el código fuente de ArduPilot, etiqueta `Copter-4.5.7` |
| **[P]** | Leído en `Param_Pixhawk_2511.param` |
| **[D]** | Documentación del proyecto o dato comunicado por la autora |
| **[I]** | Inferencia técnica, no ejecutada |
| **[?]** | Hipótesis o cuestión pendiente |

**Cambios de la revisión 2.** §1-§9 conservan sus hallazgos; se corrigen la numeración de fases, las afirmaciones sobre CH7 y la tabla de SWC (§9.3), y se añaden I-15 a I-21 y R-75 a R-79. Las antiguas §10-§11 (reparto en bloques y cuestiones A-1 a A-6) se sustituyen por §10-§18: decisiones aplicadas, situaciones, condiciones de disponibilidad, recuperación, canales, requisitos, cuestiones pendientes, numeración y tarea siguiente.

---

## 1. Alcance de la revisión

Incluido: estados, flags, condiciones, temporizadores y transiciones implementados; su comportamiento ante inicio, intervención del piloto, incidencias, pérdida de visión o de navegación, recuperación y reinicio; condiciones de disponibilidad para iniciar el control; inconsistencias, riesgos y requisitos asociados.

Fuera de alcance: diseñar o implementar lógica de vuelo, secuencias de recuperación, autorizaciones o procedimientos operativos. El análisis detallado de la percepción corresponde a la Fase 2, y el de comunicaciones y órdenes a la Fase 3; de ellos solo figura aquí lo que determina una transición o una condición de disponibilidad.

Límites de la evidencia:

- Los **[S]** prueban la lógica de Python. No representan dinámica, EKF, enlace, cámara ni temporización reales. Los guiones no forman parte del repositorio.
- Los **[S]** usan un detector simulado y reloj ideal; los recuentos de frames no son tiempos reales.
- Los **[F]** valen si el firmware es 4.5.7. La versión consta por captura de Mission Planner [D].
- Los **[P]** son una fotografía del 25/11/2026 17:43; no prueban el contenido actual de la placa.

## 2. Archivos revisados

| Archivo | Uso |
|---|---|
| AUD: código completo; de sus pruebas internas, UT-01 a UT-14 y el índice del resto | Objeto de la auditoría |
| `AUDITORIA_00_INVENTARIO_ACTUALIZADO.md`, `AUDITORIA_01_REQUISITOS_RIESGOS_ACTUALIZADO.md`, `COMPONENTES_DRON_ACTUALIZADO.md` | Antecedentes |
| `Param_Pixhawk_2511.param` (SHA-256 `716922c4…e1c918`) | Solo lectura |
| `dronekit/__init__.py`, `dronekit/mavlink.py` (partes pertinentes) | Origen de modo, armado, heartbeat y EKF |
| ArduPilot 4.5.7: `mode.cpp`, `mode_guided.cpp`, `GCS_Mavlink.cpp`, `RC_Channel.cpp` (partes pertinentes) | Efecto de SWC y de las consignas |

`percepcion.py`, `procesar_offline.py` y `test_percepcion.py` no son importados por el AUD ni intervienen en sus estados. `EstadoPercepcion` pertenece a la Fase 2.

**Pruebas ejecutadas.** Revisión 1: AUD `--test`, 33/33; escenarios S01-S20 sobre `ejecutar_ciclo_control_integrado`; M1-M14 sobre `main()`. Revisión 2 (26/11): AUD `--test`, **33/33** de nuevo; escenarios **V1-V9** sobre `ejecutar_paso_logico` (sin publicador ni transporte), con un guion temporal fuera del repositorio. La caché `__pycache__` que generó la ejecución se eliminó; los hashes del AUD, del `.param` y del npz se recomprobaron después.

## 3. Arquitectura real relacionada con la Fase 1

Un proceso con un bucle síncrono, más los hilos internos de DroneKit. **No hay hilo de supervisión.**

```mermaid
flowchart LR
  SWC["SWC, canal 5"] --> FC["Pixhawk: selección de modo"]
  FC -- "HEARTBEAT: modo y armado" --> DK["Caché de DroneKit"]
  FC -- "EKF_STATUS_REPORT, LOCAL_POSITION_NED" --> DK
  DK -- "nombre del modo" --> BUC["Bucle main"]
  DK -- "solo para VALIDACION a CONTROL_ACTIVO" --> EKF["verificar_configuracion_ekf_externa"]
  EKF --> FSM["FSM_Seguridad"]
  CAM["cap.read, bloqueante"] --> BUC
  BUC --> CIC["ejecutar_ciclo_control_integrado"]
  CIC --> PAS["ejecutar_paso_logico"]
  PAS --> FSM
  CIC --> PUB["PublicadorVisionMavlink"]
  PUB --> FC
  CIC --> DESP["despachar_orden_mavlink"]
  DESP --> FC
  R["Tecla r"] --> FSM
```

| Función existente | Líneas | Papel |
|---|---|---|
| `EstadoVuelo` | 208-212 | Los cuatro estados explícitos |
| `FSM_Seguridad.actualizar` | 291-350 | Transiciones por visión y tiempo |
| `.forzar_emergencia` | 283-289 | Entrada externa en EMERGENCIA |
| `.reiniciar_a_busqueda` | 243-252 | Reinicio por cambio de modo |
| `.rearmar_sistema_supervisado` | 254-281 | Única salida de EMERGENCIA |
| `verificar_condiciones_rearme` | 156-202 | Condiciones externas de esa salida |
| `ejecutar_paso_logico` | 883-957 | Modo + FSM + filtro + orden |
| `ejecutar_ciclo_control_integrado` | 960-1182 | Ciclo completo |
| `despachar_orden_mavlink` | 505-535 | Barrera final de envío |
| `verificar_configuracion_ekf_externa` | 774-807 | Parámetros, heartbeat, EKF, posición local |
| `main` | 1865-2195 | Bucle, teclas y cierre |

Hecho determinante: **Python no lee SWC** [C]. No hay acceso a `channels` ni a `RC_CHANNELS` en el AUD. Solo ve su efecto indirecto: el modo de vuelo.

## 4. Máquina de estados realmente implementada

**Estado de §4-§6:** descripción de referencia **provisional** (decisión de 26/11, §10), no certificación. Verificación del 26/11 sobre el código: hash idéntico y líneas citadas comprobadas en `EstadoVuelo`, `FSM_Seguridad`, `ejecutar_paso_logico`, `ejecutar_ciclo_control_integrado`, `verificar_configuracion_ekf_externa` y `main`. **No se han hallado discrepancias.** Se añaden dos precisiones, marcadas *(26/11)*.

### 4.1 Estados explícitos

BUSQUEDA, VALIDACION, CONTROL_ACTIVO y EMERGENCIA **existen** (:208-212); "ACTIVO" se llama `CONTROL_ACTIVO`. No existen ESPERA, RECUPERACIÓN ni INCIDENCIA: eran una propuesta de `AUDITORIA_01_REQUISITOS…` (§9), **descartada** el 26/11 (§10).

| Estado | Qué significa en el código | Orden en GUIDED | Orden fuera de GUIDED | Publica visión |
|---|---|---|---|---|
| BUSQUEDA | Sin medida válida | Ninguna | Ninguna | No |
| VALIDACION | Contando medidas válidas. Puede quedarse **indefinidamente en 10/10** a falta de EKF o GUIDED | Ninguna | Ninguna | Sí, con 10/10 |
| CONTROL_ACTIVO | Referencia validada y control | `vx` = clip(0,015·(Z−80), ±0,30) m/s | No alcanzable en `main` | Sí, por frame válido (límite 30 Hz) |
| EMERGENCIA | Enclavada; no procesa la imagen (:1016) | 0 en cada ciclo, **salvo** fallo de transporte | Ninguna | No |

- **BUSQUEDA y VALIDACION no implican pilotaje manual.** Ocurren igual en GUIDED, sin enviar nada (:951-952).
- *(26/11)* **BUSQUEDA y VALIDACION tampoco dependen del modo:** la validación se completa también en ALT_HOLD o STABILIZE y, con el publicador presente, publica visión en esos modos (:1095-1097 no consulta el modo) [C; V4].
- **EMERGENCIA no es una acción sobre el vehículo:** no cambia de modo, no aterriza, no desarma y no avisa al autopiloto.
- El comentario de BUSQUEDA, "Ascenso manual" (:209), no corresponde a ninguna acción ni comprobación.

### 4.2 Clasificación de variables y condiciones

| Elemento | Línea | Tipo | Función real |
|---|---|---|---|
| `fsm.estado` | 229 | **Estado explícito** | — |
| `frames_consecutivos` | 230 | Contador | Paso a control y permiso de publicar |
| `en_emergencia_latched` | 236 | **Enclavamiento** | Fuerza EMERGENCIA; liberable solo desarmado |
| `en_fallo_transporte_latched` | 237 | **Enclavamiento** | Igual, **no liberable en el proceso** (:273) |
| `ultimo_tiempo_visto` | 234 | **Temporizador** | 0,25 s en VALIDACION; 0,5 s en CONTROL_ACTIVO |
| `tiempo_ciego` | 235 | Temporizador informativo | Solo registro; su uso en control (:928) es inalcanzable |
| `referencia_visual_validada` | 239-241 | **Condición de autorización** | CONTROL_ACTIVO sin enclavamientos |
| `modo_pixhawk == "GUIDED"` | 940 | **Condición de autorización** | Único vínculo con SWC |
| `navegacion_ekf_valida` | 2004, 339 | Condición de autorización **de entrada** | EKF + GUIDED + 10 poses publicadas; solo se consulta al entrar |
| `calibracion_valida` | 1009 | Condición de bloqueo | Frame y matrices |
| 6 variables `AUD05_*=1` | 1866-1886 | Condición de bloqueo (arranque) | Autodeclaración. `EKF_FUSION_CONFIRMADA` se relee por ciclo, pero del propio entorno |
| 7 variables geométricas | 644-677 | Condición de bloqueo (arranque) | Formato, no corrección |
| `modo_anterior` | 1939, 2022 | Memoria para **evento** | Detecta entrada o salida de GUIDED |
| `poses_publicadas`, `ultimo_envio` | 818-819 | Contador / **temporizador** 0,25 s | Fallo de publicación → enclava transporte |
| `t_ultimo_ciclo` | 1937 | **Temporizador** | `dt` ≥ 0,5 s → emergencia |
| `t_ultima_medida_valida` | 1938 | Informativo | Solo registro |
| `distancia_anterior`, `kalman.X` | 1933, 430 | Memoria | Salto de 40 cm y consigna |
| Teclas `r` / `q` | 2095-2126 | **Evento** / acción de recuperación | Desenclavar / terminar |
| Barrera de la pasarela | 524-529 | Condición de bloqueo | Enclavado: solo deja pasar 0 |
| Barrera del ciclo | 1112-1115 | Condición de bloqueo | Transporte enclavado: no deja pasar **ni 0** |
| `autorizacion_operador` | 2111 | Literal `True` | No es autorización de control |

**No existe ninguna variable que represente la autorización del operador para controlar:** se infiere del modo. Con la decisión del 26/11 (§10, D-03), esa inferencia es el comportamiento de referencia y no un defecto en sí; los defectos están en *cuándo* se produce el inicio (§12.1). `armed` solo se consulta al pulsar `r`, además de usarlo DroneKit internamente al calcular `ekf_ok` [L].

*(26/11)* **No existe ninguna variable que conserve la causa** de una salida de CONTROL_ACTIVO: `motivo_rechazo` se recalcula en cada ciclo (:986) y el modo destino no se guarda [C].

**Código sin efecto en el flujo integrado** (se constata, no se propone retirarlo): `factor_visibilidad < 1` (:927-928); la rama `EMERGENCIA → VALIDACION` (:329), interceptada en :292; y el watchdog de 0,5 s de la FSM (:305), precedido siempre por el de ciclo (:1002).

### 4.3 Los tres tiempos reales

| Tiempo | Línea | Vigila | Efecto |
|---|---|---|---|
| **0 s (un frame)** | 317 | Medida no válida en CONTROL_ACTIVO | Emergencia enclavada |
| **0,25 s** | 333 / 829 | Hueco entre medidas / entre poses publicadas | Reinicia la cuenta / **enclava transporte** |
| **0,5 s** | 1002, 305 | Pausa del **ciclo** | Emergencia enclavada |

El comentario de `TIMEOUT_EMERGENCIA_S`, "segundos máximos sin visión" (:87), no describe el comportamiento: **no hay tolerancia de 0,5 s a la pérdida de visión.**

## 5. Diagrama de estados real

```mermaid
stateDiagram-v2
    [*] --> BUSQUEDA: T01 inicio
    BUSQUEDA --> VALIDACION: T02 medida válida
    VALIDACION --> VALIDACION: T03 cuenta o reinicio a 1
    VALIDACION --> BUSQUEDA: T04 medida no válida
    VALIDACION --> BUSQUEDA: T05 salida de GUIDED
    VALIDACION --> VALIDACION: T06 entrada en GUIDED, cuenta a 1
    VALIDACION --> CONTROL_ACTIVO: T07 10 válidas y navegación válida (incluye GUIDED)
    CONTROL_ACTIVO --> EMERGENCIA: T08 un frame no válido
    CONTROL_ACTIVO --> EMERGENCIA: T09 sale de GUIDED
    CONTROL_ACTIVO --> EMERGENCIA: T10 frame o calibración no válidos
    BUSQUEDA --> EMERGENCIA: T11 dt, T14 cámara, T15 excepción
    VALIDACION --> EMERGENCIA: T11, T12 publicación, T14, T15
    CONTROL_ACTIVO --> EMERGENCIA: T11, T12, T13 envío, T14, T15
    EMERGENCIA --> EMERGENCIA: T13 añade enclavamiento de transporte
    EMERGENCIA --> BUSQUEDA: T16 tecla r, desarmado, sin fallo de transporte
    CONTROL_ACTIVO --> BUSQUEDA: T17 tecla r, desarmado
    VALIDACION --> BUSQUEDA: T17 tecla r, desarmado
    EMERGENCIA --> [*]: cámara, excepción o tecla q
```

`q` termina el programa desde cualquier estado. T14 y T15 terminan el programa. La transición T17 **no figura** en el inventario ni en la auditoría previa.

## 6. Transiciones verificadas

Todas en el archivo AUD.

| ID | Transición | Función, línea | Condición | Evid. |
|---|---|---|---|---|
| T01 | → BUSQUEDA | `FSM_Seguridad.__init__` 229 | Creación, tras conectar, calibrar y abrir cámara | C |
| T02 | BUSQUEDA → VALIDACION | `actualizar` 329-331 | `vision_valida` | S01 |
| T03 | VALIDACION → VALIDACION | `actualizar` 332-338 | Válida: +1; a 1 si `dt` > 0,25 s | S12b |
| T04 | VALIDACION → BUSQUEDA | `actualizar` 344-348 | No válida | S13b |
| T05 | VALIDACION → BUSQUEDA | `ejecutar_paso_logico` 893-898 | Sale de GUIDED | S07, V6 |
| T06 | VALIDACION → VALIDACION (1/10) | 893-898 y 329-331 | Entra en GUIDED con medida válida. Pasa por BUSQUEDA dentro del ciclo y **el registro muestra "-"** (:956) | C, V4 |
| T07 | VALIDACION → CONTROL_ACTIVO | `actualizar` 337-341 | 10 válidas y `navegacion_ekf_valida is True` | S01, V7 |
| T08 | CONTROL_ACTIVO → EMERGENCIA | `actualizar` 317-323 | Un frame no válido por **cualquier** causa: sin marcador, MRE, rango, salto, pose | S02, S08-S10, V5 (MRE y pose: C) |
| T09 | CONTROL_ACTIVO → EMERGENCIA | `ejecutar_paso_logico` 888-892 | Deja de leerse GUIDED (piloto, failsafe o modo desconocido) | S03, S17, M8, V1, V8 |
| T10 | CONTROL_ACTIVO → EMERGENCIA | 900-902 | Frame o calibración no válidos | S13 |
| T11 | Cualquiera → EMERGENCIA | `ejecutar_ciclo…` 998-1007 | `dt` inválido o ≥ 0,5 s | S11 |
| T12 | VALIDACION o CONTROL_ACTIVO → EMERGENCIA + transporte | 1095-1110, 827-830 | Excepción al publicar; típicamente > 0,25 s entre poses | S06, S12, S20 |
| T13 | CONTROL_ACTIVO o EMERGENCIA → EMERGENCIA + transporte | 1124-1130 | Excepción al enviar, con orden solicitada | S16 (desde CONTROL_ACTIVO) |
| T14 | Cualquiera → EMERGENCIA → fin | `main` 1963-1990 | `cap.read` devuelve fallo | M5 |
| T15 | Cualquiera → EMERGENCIA → fin | `main` 2129-2139 | `Exception`. **No** incluye `KeyboardInterrupt` | M7, M6 |
| T16 | EMERGENCIA → BUSQUEDA | `rearmar…` 254-281; `main` 2097-2117 | `r`, heartbeat < 2 s, `armed is False`, modo conocido, calibración, sin fallo de transporte | S15; rechazos: S12, M8 |
| T17 | CONTROL_ACTIVO o VALIDACION → BUSQUEDA | Las mismas | `r` desarmado **sin** emergencia: la función no comprueba el estado previo | S14, M14 (VALIDACION: C) |

Además, un fallo del 0 de cierre puede enclavar transporte (:2166, :2181), sin efecto práctico porque el proceso termina.

**Resultados V1-V9 (26/11)**, `ejecutar_paso_logico` con Z = 200 cm salvo V9:

| Esc. | Secuencia | Resultado |
|---|---|---|
| V1 | CONTROL_ACTIVO → ALT_HOLD → STABILIZE → GUIDED, 30 frames válidos | EMERGENCIA desde ALT_HOLD; sin orden fuera de GUIDED; **0,0 en cada ciclo** al volver a GUIDED; no vuelve a controlar |
| V2 | GUIDED, 25 frames con navegación no válida; después válida | VALIDACION 10/10 sin orden; **CONTROL_ACTIVO y +0,30 m/s en el ciclo siguiente** |
| V3 | CONTROL_ACTIVO, 60 ciclos con navegación no válida | Sigue en CONTROL_ACTIVO, +0,30 m/s |
| V4 | ALT_HOLD, 20 frames válidos; después GUIDED | 10/10 en ALT_HOLD; al entrar en GUIDED, cuenta a 1 con registro "-"; control 10 frames después |
| V5 | CONTROL_ACTIVO, un frame no válido; después 60 válidos | EMERGENCIA; sigue en EMERGENCIA, 0,0 |
| V6 | VALIDACION en GUIDED → ALT_HOLD | BUSQUEDA, sin emergencia; en el frame siguiente vuelve a VALIDACION en ALT_HOLD |
| V7 | Arranque con el modo ya en GUIDED (`modo_anterior` = GUIDED) | Control a los 10 frames, sin evento de selección |
| V8 | CONTROL_ACTIVO → ALT_HOLD, LAND, RTL o DESCONOCIDO | Tratamiento idéntico: EMERGENCIA enclavada |
| V9 | Z fija en 20, 59, 60, 80, 100, 101, 250 cm | −0,30; −0,30; −0,30; 0,0; +0,30; +0,30; +0,30 m/s: saturación para Z ≤ 60 y Z ≥ 100 cm |

V1-V9 no incluyen el publicador ni el transporte: los efectos de R-02 y R-44 proceden de S06 y S20.

## 7. Respuesta a las 18 cuestiones

| # | Cuestión | Comportamiento real | Evid. |
|---|---|---|---|
| 1-2 | Elementos y estado inicial | §4.2; BUSQUEDA | C |
| 3 | Inicialización | 6 autodeclaraciones → geometría → DroneKit → conexión → npz → cámara → FSM → registro. Antes de la FSM no hay estado. Si falla tras conectar y el modo es GUIDED, **se envía un 0 aunque el programa nunca haya controlado** | M1, M2 |
| 4 | Comunicación establecida | `connect(..., wait_ready=True)` (:1904). No genera estado ni transición. Arrancar ya en GUIDED no exige ningún acto posterior | S01, V7 |
| 5 | Detección del marcador | T02; 10 válidas para publicar; 10 poses publicadas más para controlar (29 frames en S01, con el limitador de 30 Hz) | S01 |
| 6 | Percepción degradada | No existe el concepto: cada frame es válido o no | C |
| 7 | Pérdida de percepción | BUSQUEDA: nada. VALIDACION: T04. CONTROL_ACTIVO: T08 al primer frame | S02 |
| 8 | Recuperación | Desde EMERGENCIA, solo T16. 60 frames con marcador no la cambian y no se publica visión | S02b, V5 |
| 9 | Solicitud de control externo | No hay solicitud: basta GUIDED y que se cumpla T07 | S01, S05b |
| 10 | Retirada de autorización | Solo salir de GUIDED: T09 en CONTROL_ACTIVO, T05 en VALIDACION | S03, S07 |
| 11 | Cambio a manual | **En CONTROL_ACTIVO se trata como emergencia.** Cesa el envío, sin cero final. Al volver a GUIDED: ceros en cada ciclo, sin control ni visión; `r` armado, rechazado | S03b-d, M8, V1 |
| 12 | Desconexión | En CONTROL_ACTIVO no se detecta: modo en caché. Antes, un heartbeat ≥ 2 s impide T07 | C, L, M12 |
| 13 | Excepción | T15: emergencia, 0 si GUIDED, fin. Con Ctrl+C: 0 y cierre, sin emergencia ni causa registrada | M6, M7 |
| 14 | Reinicio | El del PC borra todos los enclavamientos. El del autopiloto no se detecta como tal; si cambia el modo en CONTROL_ACTIVO, T09 | C, I |
| 15 | Fallo del autopiloto | Sin supervisión de `system_status`, sensores ni armado. Solo se nota si cambia el modo leído | C |
| 16 | Fallo de comunicación | Envío o publicación con excepción: T12/T13. Los errores UDP no producen excepción (R-38) | S16, L |
| 17 | EKF no fiable | VALIDACION: permanece. **CONTROL_ACTIVO: sin efecto, sigue enviando +0,30 m/s** | S04, S05, V3 |
| 18 | EKF vuelve a ser fiable | En VALIDACION 10/10 y GUIDED: **control en el ciclo siguiente**, sin acto nuevo del operador | S05b, V2 |

En 17 y 18, "EKF no fiable" se simuló con el indicador `navegacion_ekf_valida`; no se ha degradado ningún EKF.

## 8. Inconsistencias

| ID | Inconsistencia | Evidencia |
|---|---|---|
| I-01 | **Pasar voluntariamente a manual y sufrir un fallo son lo mismo** (T09). La acción del piloto inutiliza el control externo hasta desarmar y pulsar `r`, o hasta reiniciar el proceso | S03, M8, V1 |
| I-02 | `reiniciar_a_busqueda` se describe como "rearme operativo por cambio de modo", pero no se aplica al salir de GUIDED desde CONTROL_ACTIVO | :244; :888-893 |
| I-03 | La pasarela permite el 0 enclavada; el ciclo lo bloquea con fallo de transporte; el cierre vuelve a permitirlo | :524 / :1113 / :2161 |
| I-04 | La pantalla indica **"GUIDED (Piloto Manual)"** en BUSQUEDA y VALIDACION estando en GUIDED | :2025-2026; M9, M10 |
| I-05 | En EMERGENCIA, desde el segundo ciclo, pantalla y registro muestran **"Filtro: OK"** (salvo nuevo fallo): la causa del enclavamiento no se conserva | :986, :1016; M9, S02b |
| I-06 | "Parada Segura 0 m/s" describe un envío, no una parada | :2042 |
| I-07 | T06 no aparece en el registro: un reinicio de validación se ve como "-" | :956; V4 |
| I-08 | `r` sin emergencia reinicia el estado pero **no** el historial del publicador; 10 frames después (a 30 FPS) se enclava transporte | S14c |
| I-09 | UT-08 da por correcto CONTROL_ACTIVO en ALT_HOLD, inalcanzable en `main`: omite `navegacion_ekf_valida` (valor por defecto `True`) | :885, :2004 |
| I-10 | Un hueco de 0,25-0,5 s en VALIDACION **pilotando en AltHold** acaba en fallo no recuperable; en cambio, un frame sin marcador en la misma situación se recupera sin problema | S12b-c, S20b |
| I-11 | El 0 de cierre se envía aunque el programa nunca haya tenido control | M1, M2, M4 |
| I-12 | Numeración de fases distinta de la oficial (0 a 6) en §19 y §20.7 de la auditoría de requisitos, en §10 del inventario y en la revisión 1 de este documento. **Corregida el 26/11 en el inventario y aquí (§17); pendiente en la auditoría de requisitos (A-14)** | — |
| I-13 | `COMPONENTES_DRON_ACTUALIZADO.md` no recoge que el ESP8266 está en TELEM 2 [D]. TELEM 2 corresponde habitualmente a `SERIAL2` [I]; `SERIAL2`: MAVLink 2, 57600 [P] | — |
| I-14 | La fecha 05/10/2026 de la calibración es documental: la del archivo en disco es 25/11/2026 y el npz no la almacena [D] | — |
| I-15 | **La recuperación depende del tipo de incidencia sin una regla explícita:** navegación o heartbeat recuperados en VALIDACION → control automático en el ciclo siguiente; visión perdida en CONTROL_ACTIVO → desarmar y `r`; transporte → reiniciar el proceso; cámara → fin del programa; reinicio → borra todo (§13) | V2, V5, S05b, S12, M5 |
| I-16 | **El mismo acto del piloto tiene tres desenlaces según el estado:** en BUSQUEDA, ninguno; en VALIDACION, vuelta a BUSQUEDA (V6) o fallo de transporte no recuperable si se estaba publicando (R-44); en CONTROL_ACTIVO, emergencia enclavada (V1) | V1, V6, S20 |
| I-17 | **El orden natural de inicio es el que falla:** la validación puede completarse antes de seleccionar GUIDED (V4), pero esa selección la reinicia (T06) y, si se estaba publicando, interrumpe la publicación y enclava transporte (R-02) | V4, S06 |
| I-18 | La auditoría de requisitos (§6.3, §20.1; RQ-05, RQ-06, RQ-49, RQ-50; D-03) y A-4 de la revisión 1 de este documento exigían una autorización distinta del modo. **Quedan superadas por la decisión del 26/11** (§10, §15.2); el documento de requisitos no se ha editado | §10 |
| I-19 | Salir de GUIDED hacia ALT_HOLD, STABILIZE, LAND, RTL o un modo desconocido produce el mismo efecto (V8): el código no distingue intervención, failsafe ni cambio desde la estación de tierra (`FLTMODE_GCSBLOCK=0` [P]) | V8; :888-892 |
| I-20 | **Aparente** discrepancia entre las posiciones de SWC comunicadas (baja = GUIDED, alta = STABILIZE) y las bandas del `.param` (GUIDED solo con PWM ≥ 1750). Es coherente si el emisor entrega PWM alto en la posición baja; sin verificar (§14) | D, P |
| I-21 | R-54 y §6 de la auditoría de requisitos suponen que SWD podría estar en CH7. SWD está en CH6 y queda descartado [D]; la función de CH7 sigue sin identificar (§14) | D, P |

## 9. Riesgos

### 9.1 Nuevos

Continúan la numeración; último de la revisión 1: R-74.

| ID | Clase | Riesgo | Evid. |
|---|---|---|---|
| R-66 | **Crítico** | Tomar el mando manual desde CONTROL_ACTIVO enclava emergencia; no hay vuelta al control en vuelo (I-01; concreta C-19) | S03, V1 |
| R-67 | Alto | El control comienza **solo** al completarse la última condición (EKF o frames), sin relación temporal acotada con la selección de GUIDED. Concreta R-12. *(Redacción ajustada el 26/11 a la decisión D-03; el hallazgo no cambia)* | S05b, V2 |
| R-68 | Alto | `r` desarmado en CONTROL_ACTIVO o VALIDACION altera el estado y acaba en fallo no recuperable (I-08) | S14, M14 |
| R-69 | Alto | Cualquier HEARTBEAT que no sea de estación de tierra sobrescribe modo, armado y antigüedad: DroneKit no filtra sistema ni componente. Con R-24, otro emisor podría falsear GUIDED o "desarmado" | L; efecto I |
| R-70 | Alto | Un fallo de escritura del registro en el cierre interrumpe la limpieza: no se liberan cámara ni vehículo y la excepción sale de `main` (agrava R-58) | M11 |
| R-71 | Medio | Pantalla engañosa para quien vigila el PC (I-04 a I-06) | M9, M10 |
| R-72 | Medio | Ctrl+C no queda registrado como causa; cerrar la consola puede omitir el cierre completo [?] | M6 |
| R-73 | Medio | Un cambio breve GUIDED→otro→GUIDED no leído por Python pasaría inadvertido. Atenuante: 4.5.7 emite HEARTBEAT al cambiar de modo; exigiría perder ese paquete o un ciclo lento | F, I |
| R-74 | Alto | Si el autopiloto **rechaza** GUIDED (armado sin posición válida), SWC queda en esa posición sin reintento, y Python no lo refleja. Amplía R-64 | F |
| R-75 | Alto | **Reclasificar la salida de GUIDED como intervención voluntaria sin evidencia de su origen** daría el mismo trato a un failsafe, a un cambio desde la estación de tierra o a un modo desconocido (I-19). Con los valores actuales, los failsafes del `.param` no llevan a ALT_HOLD ni STABILIZE (`FS_EKF_ACTION=1`, `FS_THR_ENABLE=1`, `FS_GCS_ENABLE=1`) [P; significado I, a contrastar con 4.5.7] | V8, P |
| R-76 | Alto | **Arranque o reinicio del programa con el vehículo ya en GUIDED:** no hay evento de selección y el control empieza al cumplirse las condiciones (V7); los enclavamientos de la sesión anterior se han perdido (RQ-12). Concreta R-67 para el reinicio | V7, C |
| R-77 | Medio | **Intervalo 20-250 cm sin justificación en el código.** El límite inferior está por debajo del geométrico (≈28 cm, R-62); a 250 cm el lado aparente es ≈45 px y 1 px de error en el lado equivale a ≈5,5 cm en Z [I]. La consigna está saturada en ±0,30 m/s para Z ≤ 60 y Z ≥ 100 cm (V9). Salir del intervalo en CONTROL_ACTIVO no retira el control de forma ordenada: es una emergencia (T08) | :357, :1929, V9, I |
| R-78 | Medio | **La validación del ArUco discrimina poco:** un único ID (:83), MRE ≤ 8 px sobre las mismas 4 esquinas usadas por `solvePnP` (residuo pequeño casi por construcción [I]) frente a 0,3341 px de la calibración [D], y 10 frames (≈0,33 s a 30 FPS). Sin comprobación de tamaño aparente, ángulo ni coherencia con el EKF | :357, :393, C, I |
| R-79 | Medio | Si la correspondencia física de SWC no fuera la comunicada (I-20), la posición baja daría STABILIZE y la alta GUIDED: el piloto podría creer que abandona GUIDED cuando lo selecciona | D, P |

### 9.2 Riesgos previos relativos a estados

En ninguno hay corrección en el código (hash idéntico). Todas las pruebas son sintéticas: ninguna en SITL ni con hardware.

| ID | ¿Sigue existiendo? | Evidencia actual | Depende de |
|---|---|---|---|
| R-01 | Sí: máscara 3559 (:95) y rama `init(true)` de 4.5.7 releídas; prueba B en SITL 4.7.3 (26/11/2026): 3559 sin respuesta, 3527 con respuesta (ver AUDITORIA_01_REQUISITOS, R-01); no ejecutado en 4.5.7 ni en la Pixhawk | C, F | Fase 3 |
| R-02 | Sí: 25 y 30 FPS enclavan; 60 FPS no | S06 | Fases 2-3 |
| R-03, R-41 | Sí: hueco de 0,30 s, sin 0 posterior | S12 | Fase 3 |
| R-04 | Sí | S04, V3 | Fases 1 y 3 |
| R-05 | Sí | S02, V5 | Fases 1-2 |
| R-12 | Sí, y lo refuerzan R-67 y R-76. Con la decisión D-03, su objeto ya no es que GUIDED sea la autorización, sino la semántica de nivel (§12.1) | S01, S05b, V7 | Fase 1 |
| R-13 | Sí: control alcanzable con `armed=False` | M14 | Fase 1 |
| R-15 | Sí; sin efecto en `main`, pero distorsiona pruebas (I-09) | C | Fase 4 |
| R-22 | Sí: `dt` ≥ 0,5 s en BUSQUEDA enclava | S11 | Fase 2 |
| R-39 | Sí, según lectura; hilo muerto no reproducido | L | Fase 3 |
| R-43 | Sí: tras desenclavar en GUIDED, control en 29 frames (20 en la revisión previa; varía con el limitador de 30 Hz) | S15 | Fase 1 |
| R-44 | Sí: salir de GUIDED en VALIDACION mientras se publica → transporte enclavado 10 frames después | S20 | Fases 1 y 3 |
| R-49 | Parcial: puerto TELEM 2 informado; ancho de banda sin medir | D | Fase 3 |
| R-54 | **Reformulado:** SWD es CH6 (`RC6_OPTION=0`) y queda descartado; el conflicto SWD-RTL no se sostiene. Lo único respaldado es que la fotografía del `.param` contiene `RC7_OPTION=4` [P] (RTL en la tabla de 4.5.7 según la auditoría de requisitos [F]). No consta qué interruptor emite CH7 ni si la placa conserva ese valor: **la función de CH7 está pendiente de identificar** (A-13) | P, D | Fase 5 |
| R-64 | Sí; la asociación SWC-CH5-modo pasa de hipótesis a dato documentado | D, P, F | Fases 1 y 5 |

### 9.3 Qué hace hoy SWC según los parámetros

`FLTMODE_CH=5`, `RC5_REVERSED=0`, `RC5_MIN=999`, `RC5_MAX=2000` [P]: el modo lo selecciona la Pixhawk.

| PWM de CH5 [F] | Parámetro | Modo [P] | Posición comunicada [D] |
|---|---|---|---|
| < 1491 | `FLTMODE1-3` | Stabilize | Alta = STABILIZE |
| 1491-1620 | `FLTMODE4` | AltHold | Intermedia = ALT_HOLD |
| 1621-1749 | `FLTMODE5` | Stabilize | — (banda sin posición asignada) |
| ≥ 1750 | `FLTMODE6` | Guided | Baja = GUIDED |

La configuración comunicada (baja = GUIDED, intermedia = ALT_HOLD, alta = STABILIZE) es compatible con estos parámetros si el emisor entrega PWM ≥ 1750 en la posición baja y < 1491 en la alta [I]; `RC5_REVERSED=0` indica que la inversión, si existe, estaría en el emisor [I]. **Pendiente:** leer en Mission Planner el PWM y el modo en cada posición (A-7).

El autopiloto exige 200 ms de permanencia y reacciona a **cambios** de posición [F]. Pasar de baja a alta atraviesa la intermedia [I].

**Barreras accidentales:** R-01 y la incompatibilidad del `.param` con :781-790 impiden hoy que el control actúe (M13: con `VISO_TYPE=0`, 100 frames en GUIDED sin alcanzar control). No deben retirarse de forma aislada.

---

## 10. Decisiones de referencia aplicadas (26/11/2026)

| Decisión | Contenido | Sustituye o cierra |
|---|---|---|
| §4-§6 de referencia | Descripción **provisional**, sujeta a verificación; no es certificación | A-1 |
| Cuatro estados | Se mantienen BUSQUEDA, VALIDACION, CONTROL_ACTIVO y EMERGENCIA (existencia verificada, §4.1). No se crean RECUPERACIÓN, ARMADO, AUTORIZACIÓN, ESPERA ni INCIDENCIA | A-2; **D-18** de la auditoría de requisitos (propuesta de 4 estados nuevos, descartada) |
| Intervención voluntaria | Pasar de GUIDED a ALT_HOLD o STABILIZE por decisión del piloto **no se clasifica automáticamente como avería** | A-3 |
| Inicio | La selección de GUIDED por el piloto puede representar la intención de iniciar el automático. **No se introduce por defecto** otra autorización, interruptor, comando ni capa de autorización | A-4; **D-03**; §6.3 y §20.1 de la auditoría de requisitos (I-18) |
| Recuperación | Recuperar las condiciones técnicas **no implica** por sí solo reanudar las órdenes. No se diseña aún la regla | — |
| SWD | Descartado en la versión actual | R-54 (parte SWD), RQ-50 |
| SWC CH5 | Baja = GUIDED; intermedia = ALT_HOLD; alta = STABILIZE | A-5 (parte SWC). PWM pendiente (A-7) |
| CH7 | Función pendiente de identificación; no se le atribuye ninguna definitiva | A-5 (parte CH7) → A-13 |
| Numeración | Fases oficiales 0 a 6 (§17) | A-6, I-12 |

## 11. Situaciones que deben distinguirse y comportamiento actual

### 11.1 Cómo las percibe el código

Python dispone, para distinguirlas, del nombre del modo (caché de DroneKit), del resultado de cada frame (`motivo_rechazo`), del resultado de publicación y envío y, solo en la entrada a CONTROL_ACTIVO, de `verificar_configuracion_ekf_externa`. **No lee SWC, no recibe la causa de un cambio de modo y no conserva causas** (§4.2).

| Situación | Cómo se percibe | BUSQUEDA | VALIDACION | CONTROL_ACTIVO | Defecto / riesgo | Evid. |
|---|---|---|---|---|---|---|
| **Inicio intencionado** (piloto selecciona GUIDED) | Cambio del modo leído a GUIDED | Sin efecto | T06: cuenta a 1 | — | I-17, R-02, R-67 | V4, S06 |
| **Intervención voluntaria** (GUIDED → ALT_HOLD / STABILIZE) | Modo leído ≠ GUIDED; indistinguible del resto (I-19) | Sin efecto | T05 → BUSQUEDA; con publicación, fallo de transporte (R-44) | **T09: EMERGENCIA enclavada** | I-01, I-16, R-66 | V1, V6, S20 |
| **Incidencia técnica**: pausa de ciclo ≥ 0,5 s | `dt` | T11 | T11 | T11 | R-22 | S11 |
| Incidencia técnica: cámara sin frame | `cap.read` falso | T14, fin | T14, fin | T14, fin | R-14 | M5 |
| Incidencia técnica: bloqueo de `cap.read` | No se percibe | — | — | — | R-06 | C |
| Incidencia técnica: publicación o envío con excepción | Excepción | — | T12 | T12 / T13 | R-03; no recuperable | S06, S16 |
| Incidencia técnica: enlace perdido sin excepción | No se percibe en CONTROL_ACTIVO | — | Impide T07 (heartbeat ≥ 2 s) | Sin efecto | R-04, R-38 | M12, L |
| Incidencia técnica: excepción no prevista | `Exception` | T15, fin | T15, fin | T15, fin | RQ-25 | M7 |
| **Pérdida de visión** (marcador ausente o rechazado) | Frame no válido | Sin efecto | T04 → BUSQUEDA | **T08 al primer frame** | R-05 | S02, V5 |
| **Degradación de visión** (válida pero menos fiable) | **No existe el concepto** | — | — | — | Fase 2 | C |
| **Pérdida o degradación de navegación** | `navegacion_ekf_valida` falso | Sin efecto | Espera indefinida en 10/10 | **Sin efecto: sigue +0,30 m/s** | R-04 | S04, V3 |
| Failsafe del autopiloto (cambia de modo) | Modo leído ≠ GUIDED | Sin efecto | T05 | T09, igual que el piloto | R-75 | V8 |
| Cambio de modo desde la estación de tierra | Ídem | Ídem | Ídem | Ídem | R-75 | V8, P |
| Reinicio del autopiloto | No se detecta como tal | — | — | Solo si cambia el modo | RQ-28 | C |

### 11.2 Conclusiones

1. **La intervención voluntaria y la avería comparten la misma transición (T09).** El código no puede separarlas sin información adicional, porque su única entrada es el nombre del modo. Fuera de GUIDED, Python no envía órdenes en ningún caso (:944-954): la diferencia práctica entre tratar la salida como emergencia o como intervención está en (a) si se sigue publicando visión fuera de GUIDED (R-05) y (b) qué ocurre al volver a GUIDED (V1: ceros indefinidos).
2. **La pérdida de visión no tiene grados:** un frame basta para enclavar (R-05). Definir una tolerancia o una degradación es materia de la Fase 2.
3. **La navegación solo condiciona la entrada:** su pérdida en CONTROL_ACTIVO no retira el control (V3), y su recuperación en VALIDACION lo inicia sin nueva intervención (V2).
4. **Las incidencias técnicas son heterogéneas:** unas terminan el programa (T14, T15), otras enclavan de forma no recuperable en el proceso (T12, T13) y otras no se perciben (bloqueo de cámara, pérdida silenciosa de enlace).
5. **La arquitectura de cuatro estados puede representar** la distinción entre intervención y avería sin estados nuevos: la transición CONTROL_ACTIVO → BUSQUEDA ya existe en `reiniciar_a_busqueda` (:243-252) y hoy se usa para VALIDACION. Lo que falta no es un estado sino **un dato de causa** que hoy no existe (§4.2) y **una regla** para el regreso a GUIDED (A-10). Es una alternativa a estudiar, no una decisión.

## 12. Inicio del control automático y condiciones de disponibilidad

### 12.1 Cómo empieza hoy el control

El control empieza en T07, cuando en un mismo ciclo coinciden 10 medidas válidas consecutivas y `navegacion_ekf_valida` (:2004), que a su vez exige GUIDED, configuración EKF, heartbeat, `ekf_ok`, posición local y 10 poses publicadas. La orden solo sale si además `control_autonomo_autorizado` (:939-942): GUIDED, `referencia_visual_validada` y calibración válida.

- **Semántica de nivel:** cuenta *estar* en GUIDED, no *haber pasado* a GUIDED. La entrada en GUIDED solo actúa reiniciando la validación (T06).
- **Sin relación temporal acotada** entre la selección y el inicio: si la última condición se cumple minutos después, el control empieza entonces (V2, R-67).
- **Arranque o reinicio con SWC ya en GUIDED:** `modo_anterior` se inicializa con el modo actual (:1939), no hay evento y el control empieza al cumplirse las condiciones (V7, R-76).

Con la decisión D-03, la selección de GUIDED es la intención de iniciar. Queda abierta **una sola** cuestión, sin añadir autorizaciones: si esa intención debe tomarse del nivel o del evento de selección, y con qué vigencia (A-8).

### 12.2 Condiciones de disponibilidad

"Cuándo" indica cuándo se evalúa la condición en el código: **E** = solo en la entrada a CONTROL_ACTIVO; **C** = en cada ciclo; **A** = solo al arrancar; **—** = nunca.

| # | Condición | Qué comprueba hoy el código | Dónde | Cuándo | Carencias | Evid. |
|---|---|---|---|---|---|---|
| 1 | SWC en GUIDED | Nombre del modo `"GUIDED"` en la caché de DroneKit | :1958, :940, :2004 | C | No se lee CH5; modo sin antigüedad (RQ-22); emisor no filtrado (R-69); GUIDED rechazado por el autopiloto no se refleja (R-74) | C, L, F |
| 2 | Comunicaciones funcionando y verificadas | `connect(wait_ready=True)`; heartbeat < 2 s; publicación y envío sin excepción | :1904, :798, :1095-1130 | A; E (heartbeat); C (excepciones) | Heartbeat no vigilado en CONTROL_ACTIVO (R-04); UDP sin acuse (R-38); "funcionando" ≠ "recibido" | C, L, M12 |
| 3 | Cámara y procesamiento | Frame recibido, 640×480, BGR, matrices íntegras; `dt` < 0,5 s | :1952, :1009, :1002 | C | Identidad de la cámara (R-16), edad y congelación del frame (RQ-15, RQ-16), bloqueo de `cap.read` (R-06); trayecto Skydroid-capturadora sin verificar [D] | C |
| 4 | Detección del ArUco válida y fiable | ID 0, `solvePnP` con éxito, MRE ≤ 8 px, rango, salto ≤ 40 cm, pose NED calculable; 10 frames consecutivos con huecos ≤ 0,25 s; 10 poses publicadas | :122-153, :1036-1078, :332-338, :2004 | C (por frame); E (10/10 y 10 poses) | Discriminación débil (R-78); sin datos reales (RQ-17); dos implementaciones (RQ-47) | C, S01 |
| 5 | Distancia admisible y fiable | 20 ≤ Z ≤ 250 cm, Z = componente óptica de `tvec` | :357, :1929, :1057 | C | Ver §12.3 | C, V9 |
| 6 | Navegación del autopiloto fiable | `VISO_TYPE=3`, `EK3_SRC1_*` = ExternalNav, `ekf_ok`, posición local finita, confirmación por variable de entorno | :774-807 | E | No se vigila en CONTROL_ACTIVO (R-04, V3); `ekf_ok` no prueba fusión de visión; la fotografía del `.param` usa GPS (`EK3_SRC1_POSXY=3`, `VISO_TYPE=0`) y el control no puede iniciarse (M13); fuente de navegación sin decidir (A-12) | C, P, L |
| 7 | Ausencia de incidencias que comprometan la confianza | Sin enclavamientos (`referencia_visual_validada`) | :239-241 | C | Las incidencias no se conservan entre sesiones (RQ-12) ni con su causa (I-05); varias no se perciben (§11.1) | C |
| 8 | Autodeclaraciones y geometría | 6 variables `AUD05_*=1`, 7 variables geométricas con formato válido | :1866-1886, :644-677 | A (salvo `EKF_FUSION_CONFIRMADA`, E) | Autodeclaración sin evidencia (R-11, RQ-03) | C |
| 9 | Calibración | npz desde disco, coincide con las matrices embebidas | :1906-1909, :569 | A; C (íntegra) | No identifica cámara ni resolución de calibración (RQ-04) | C |
| 10 | **Estado de armado y en vuelo** *(identificada por la auditoría; no está en el código)* | Nada | — | — | Control alcanzable con `armed=False` (R-13, RQ-09) | M14 |
| 11 | **Firmware y configuración de referencia** *(ídem)* | Solo los 9 parámetros de :781-790 | — | — | RQ-01, RQ-02 | C |
| 12 | **Coherencia visión-EKF** *(ídem)* | Nada | — | — | RQ-32, RQ-38 | C |

### 12.3 Intervalo de distancia de referencia (20-250 cm)

- **Dónde está:** valores por defecto de `ValidadorVisual` (:357), usados sin argumentos en `main` (:1929). No hay comentario ni documento que los justifique [C].
- **Qué mide Z:** la componente sobre el eje óptico de `tvec` (:1057), en cm. No es la distancia euclídea ni la distancia en ejes cuerpo (R-18).
- **Límite inferior:** con la calibración actual y el marcador de 35,8 cm centrado en el eje óptico, el marcador deja de caber en vertical por debajo de ≈28 cm (fy = 321,4 px; margen inferior 203 px desde cy = 276,8) [I, sin distorsión; coincide con R-62]. El valor de 20 cm no es alcanzable con detección completa; la propuesta de 30-40 cm (§20.4 de la auditoría de requisitos) sigue pendiente (A-11).
- **Límite superior:** a 250 cm el lado aparente es ≈45 px y la sensibilidad de Z al error del lado es ≈Z²/(f·L) ≈ 5,5 cm/px, frente a ≈0,6 cm/px a 80 cm [I]. Sin medidas reales (RQ-17, RQ-18).
- **Relación con el controlador:** con Kp = 0,015 y límite 0,30 m/s, la consigna está saturada en todo Z ≥ 100 cm y Z ≤ 60 cm (V9). Dentro de la mayor parte del intervalo la consigna es constante, de modo que el límite superior afecta más a la pose publicada al EKF que a la orden [I].
- **Comportamiento en el borde:** una medida fuera del intervalo es un frame no válido. En CONTROL_ACTIVO produce emergencia enclavada (T08); **rechazar no equivale a alejarse ni a retirar el control de forma ordenada** (§20.4 de la auditoría de requisitos).

El intervalo queda como **referencia provisional**; su justificación corresponde a la Fase 2.

### 12.4 Límites de estas condiciones

Cumplir las condiciones de §12.2 **no demuestra que el sistema sea seguro para volar.** Las condiciones 1, 2 y 6 se basan en datos de caché sin antigüedad; la 4 y la 5 no se han medido con imágenes reales; la 8 es autodeclarada; la 6 no está satisfecha con la fotografía actual del `.param`; y las barreras accidentales (§9.3) impiden hoy observar el comportamiento completo. Además, salvo visión y modo, **las condiciones se comprueban en la entrada y no se mantienen** (V3).

## 13. Recuperación y reinicio

| Situación previa | Qué se recupera | Comportamiento actual tras la recuperación | ¿Reanuda órdenes? | Evid. |
|---|---|---|---|---|
| VALIDACION en GUIDED esperando navegación o heartbeat | Navegación / enlace | CONTROL_ACTIVO en el ciclo siguiente | **Sí, automáticamente** | V2, S05b |
| VALIDACION en GUIDED, frame no válido | Marcador | Nueva validación desde 1 | Sí, 10 frames después | S13b |
| CONTROL_ACTIVO, frame no válido → EMERGENCIA | Marcador | Sigue en EMERGENCIA; 0 en GUIDED; sin visión | No; solo desarmado + `r` | V5, S02b |
| CONTROL_ACTIVO, intervención del piloto → EMERGENCIA | Piloto vuelve a GUIDED | Ceros en cada ciclo | No; solo desarmado + `r` | V1, M8 |
| Pausa de ciclo → EMERGENCIA | Ciclo normal | Sigue en EMERGENCIA | No; desarmado + `r` | S11 |
| Fallo de publicación o envío | Enlace | Enclavamiento de transporte | **Nunca en el proceso** | S12, S16 |
| Cámara sin frame / excepción | — | El programa termina | — | M5, M7 |
| Desenclavamiento `r` en GUIDED | Todas | Nueva validación | Sí, 29 frames después | S15 (R-43) |
| **Reinicio del programa** | Todas (se pierde el contexto) | Empieza en BUSQUEDA; sin memoria de la sesión anterior | Sí, si el modo es GUIDED y se cumplen las condiciones | V7, C |

**Hallazgo (I-15):** la reanudación depende del tipo de incidencia y del estado, sin una regla explícita. Hay a la vez **reanudación automática** (navegación, heartbeat, reinicio del programa) y **bloqueos que no permiten reanudar en vuelo** (visión, intervención del piloto, transporte). Ninguna de las dos situaciones ha sido decidida como requisito. Sin presuponer una solución, esto define la cuestión A-10.

Además, al **perderse el contexto de control** (programa detenido o reiniciado), el vehículo queda en el modo vigente; si es GUIDED, sin consignas nuevas, y su comportamiento depende de `GUID_TIMEOUT=3` [P] y de los failsafes del autopiloto (R-03, R-14). El `finally` envía un 0 si el modo es GUIDED, aunque el programa nunca haya controlado (I-11).

## 14. SWC, SWD y canales

| Canal | Dato | Situación en el código | Pendiente |
|---|---|---|---|
| CH5 (SWC) | Baja = GUIDED, intermedia = ALT_HOLD, alta = STABILIZE [D]; `FLTMODE_CH=5` [P] | No se lee; solo el modo resultante | PWM por posición (A-7; I-20, R-79) |
| CH6 (SWD) | `RC6_OPTION=0` [P]; descartado en esta versión [D] | No se lee | Ninguno en esta versión |
| CH7 | `RC7_OPTION=4` en la fotografía del `.param` [P], confirmado en la placa el 30/11 | No se lee | Ningún interruptor SWA a SWD lo acciona (banco, 30/11): RTL configurado pero sin mando (A-13) |

Ningún requisito de esta revisión depende de SWD ni de CH7.

## 15. Requisitos

Estados: **IV** implementado, no verificado · **P** parcial · **NI** no implementado · **X** contradictorio · **PD** pendiente de decisión. Continúan la numeración de la auditoría de requisitos (último: RQ-66). Ningún requisito alcanza "implementado y verificado".

### 15.1 Requisitos formalizados en esta revisión

| ID | Requisito | Estado | Evidencia | Riesgo | Verificación |
|---|---|---|---|---|---|
| RQ-67 | Abandonar GUIDED hacia ALT_HOLD o STABILIZE por decisión del piloto cesa la emisión de consignas y **no se clasifica como avería** ni produce por sí solo EMERGENCIA | X | T09; V1 | R-66 | Matriz estado × modo destino |
| RQ-68 | Toda salida de CONTROL_ACTIVO, y toda entrada en EMERGENCIA, registra su categoría: intervención del piloto, incidencia técnica, visión, navegación u otra / indeterminada, y la causa se conserva mientras dure el estado resultante | NI | I-05; §4.2 | R-71 | Inyección de cada causa y lectura del registro |
| RQ-69 | El control solo se inicia si, en ese mismo ciclo, se cumplen todas las condiciones de disponibilidad aprobadas (§12.2) | P | :939-942, :2004; faltan 10-12 | R-13, R-67 | Matriz de condiciones, una a una |
| RQ-70 | La recuperación de las condiciones técnicas **no reanuda por sí sola** la emisión de órdenes; la condición de reanudación se define por tipo de situación (A-10) | X | V2, S05b, V7 | R-67, R-76 | Recuperar cada condición por separado |
| RQ-71 | Un mismo evento recibe el mismo tratamiento en BUSQUEDA, VALIDACION y CONTROL_ACTIVO, salvo diferencia justificada y documentada | X | I-16 | R-44, R-66 | Tabla estado × evento |

### 15.2 Requisitos previos afectados por las decisiones

La auditoría de requisitos no se ha editado; prevalece lo indicado aquí.

| ID | Nueva situación | Motivo |
|---|---|---|
| RQ-05 | **Reformulado:** sin GUIDED vigente y condiciones de disponibilidad cumplidas no se emite movimiento. Estado P | D-03: la selección de GUIDED es la intención |
| RQ-06 | **Reformulado, PD:** está definido qué ocurre si el programa arranca o reconecta con el vehículo ya en GUIDED | A-8; R-76 |
| RQ-10 | **Reformulado:** desenclavar no reanuda el control por sí solo. Estado X (R-43) | RQ-70 |
| RQ-49 | **Retirado en esta versión** | Presuponía una autorización por flanco independiente del modo |
| RQ-50 | **Retirado en esta versión.** La antigüedad del modo queda cubierta por RQ-22 | SWD descartado |
| RQ-53 | **Reformulado:** los cuatro estados existentes, con causa (RQ-68) y recuperabilidad definidas; no se crean estados | D-18 cerrada |
| RQ-56 | **Ampliado:** incluye la justificación de los límites inferior y superior del intervalo de distancia por geometría, precisión y respuesta del controlador; 20-250 cm es referencia provisional | §12.3 |

### 15.3 Requisitos previos que siguen pendientes y afectan a esta fase

RQ-07 (revocación por el piloto sin depender del PC; NE), RQ-09 (armado; NI), RQ-12 (incidente que sobrevive al reinicio; NI), RQ-20 y RQ-32 (enlace y EKF vigilados durante el control; NI), RQ-22 (modo, armado y EKF con antigüedad; NI), RQ-28 (reinicio del autopiloto; NI), RQ-29 (cambio de modo sin enclavamiento propio; X), RQ-31 (última orden y cese definidos tras cada fallo; X), RQ-52 (discrepancia SWC-modo visible; NI). No se duplican aquí.

### 15.4 Funciones existentes que no deben duplicarse

| Necesidad | Función existente |
|---|---|
| Cuatro estados | `EstadoVuelo` (:208-212) |
| Detectar entrada o salida de GUIDED | `hay_transicion_guided` (:879), `modo_anterior` (:1939, :2022) |
| Volver a BUSQUEDA sin emergencia | `reiniciar_a_busqueda` (:243-252) |
| Entrar en EMERGENCIA | `forzar_emergencia` (:283-289) |
| Salir de EMERGENCIA con condiciones | `rearmar_sistema_supervisado` (:254-281), `verificar_condiciones_rearme` (:156-202) |
| Condición de emisión | `control_autonomo_autorizado` (:939-942), `referencia_visual_validada` (:239-241) |
| Comprobación de navegación, heartbeat y posición | `verificar_configuracion_ekf_externa` (:774-807) |
| Validación del marcador y de la distancia | `seleccionar_marcador_objetivo` (:122), `ValidadorVisual` (:356-404) |
| Validación de frame y calibración | `validar_frame_y_calibracion` (:577) |
| Barrera de envío | `despachar_orden_mavlink` (:505-535) |
| Reinicio de la publicación | `PublicadorVisionMavlink.invalidar_historial` (:869-873) |
| Texto de causa por ciclo | `motivo_rechazo` (:986 y siguientes) |

### 15.5 Transiciones existentes con defectos y transiciones que faltan

| Tipo | Transición | Defecto o carencia | Referencias |
|---|---|---|---|
| Con defecto | T05 | Correcta en la FSM; con publicación activa conduce a fallo de transporte | R-44, I-16 |
| Con defecto | T06 | Reinicia la validación y, con publicación, enclava transporte | R-02, I-17 |
| Con defecto | T07 | Semántica de nivel; sin vigencia acotada; posible con `armed=False` | R-67, R-76, R-13 |
| Con defecto | T08 | Sin tolerancia ni degradación | R-05 (Fase 2) |
| Con defecto | T09 | Trata la intervención voluntaria como avería | I-01, RQ-67 |
| Con defecto | T12, T13 | Bloquean el 0 posterior; no recuperables | R-03 (Fase 3) |
| Con defecto | T16 | Solo desarmado | C-19, D-13 |
| Con defecto | T17 | No comprueba el estado previo | R-68 |
| Falta | CONTROL_ACTIVO → retirada por navegación degradada | No existe | R-04 |
| Falta | CONTROL_ACTIVO → retirada por enlace perdido sin excepción | No existe | R-04 |
| Falta | Reacción al reinicio del autopiloto | No existe | RQ-28 |
| Falta | Distinción de la causa en la salida de CONTROL_ACTIVO | No existe (dato, no estado) | RQ-68 |

Las transiciones T01-T04, T10, T11, T14 y T15 no presentan defectos propios en lo revisado en esta fase; sus consecuencias (terminar el programa, enclavar) se valoran en R-14, R-22 y RQ-25.

## 16. Cuestiones pendientes

| ID | Cuestión | Datos o alternativas a estudiar (sin selección) |
|---|---|---|
| A-7 | PWM real de CH5 en cada posición y modo mostrado | **Resuelta (banco, 30/11):** SWC arriba ≈1000 Stabilize, medio ≈1500 AltHold, abajo ≈2000 Guided (AUDITORIA_01_REQUISITOS, § 3) |
| A-8 | ¿La intención se toma del **nivel** GUIDED o del **evento** de selección? ¿Con qué vigencia? Incluye arranque y reinicio con SWC en GUIDED | (a) Mantener el nivel actual; (b) exigir que la selección se haya observado en la sesión, con `hay_transicion_guided` y `modo_anterior`; (c) acotar el tiempo entre selección y disponibilidad. Ninguna añade estados ni autorizaciones. **Decidida (30/11), opción (b):** cuenta solo el paso a GUIDED observado en la sesión con el vehículo armado. Se pierde al salir de GUIDED o al desarmar. Un GUIDED activo al arrancar o al reiniciar no cuenta: hay que subir y volver a bajar SWC. Es el comportamiento actual de AUD-05 (`actualizar_seleccion_guided`); no requiere cambios |
| A-9 | ¿Cómo se clasifica una salida de GUIDED cuyo origen no es evidente (LAND, RTL, modo desconocido, estación de tierra)? | (a) Por modo destino, con los failsafes actuales [I] (R-75); (b) leyendo CH5 por telemetría, con su latencia (R-56), sin usar SWD; (c) tratarla como indeterminada. **Decidida (30/11), opción (a):** salida a Stabilize o AltHold → intervención voluntaria; salida a LAND, RTL o cualquier otro modo → incidencia. Se apoya en el banco del 30/11: SWC solo produce Stabilize, AltHold y Guided, y CH7 no tiene mando. Limitación aceptada: un cambio a Stabilize o AltHold desde la estación de tierra se clasificaría como intervención voluntaria |
| A-10 | Comportamiento tras intervención voluntaria con regreso a GUIDED, y tras recuperarse cada tipo de incidencia (D-13, RQ-70) | (a) EMERGENCIA actual; (b) intervención voluntaria → `reiniciar_a_busqueda` y nueva validación completa; (c) regla por categoría. Depende de R-02, R-44 y R-05. **Decidida (30/11), opción (c), regla por categoría, tal como está implementada desde el 26/11 (§19, `ceder_al_piloto`):**
- Intervención voluntaria (Stabilize o AltHold, A-9) → retira el control sin enclavar y conserva la validación visual. El control solo vuelve con una nueva selección de GUIDED (A-8) y todas las condiciones de disponibilidad.
- Incidencia → EMERGENCIA enclavada con causa. Se libera cuando la autora pasa SWC a Stabilize o AltHold (reconocimiento por intervención).
- Fallo de transporte → solo se libera reiniciando el programa.
- No requiere cambios de código.
- Una primera respuesta ("incidencia bloqueada hasta reiniciar") se basó en una descripción desactualizada de §4-§13 y se sustituye por esta |
| A-11 | Intervalo de distancia: ¿20-250 cm o un límite inferior de 30-40 cm? | Medidas de la Fase 2 |
| A-12 | Fuente de navegación horizontal: GPS (fotografía del `.param`) o visión externa (código) | Pregunta 5 del inventario; Fases 3 y 5. **Decidida (03/12/2026, AUDITORIA_03 §3.5–3.6):** horizontal de la visión externa (`VISO_TYPE=1`, `EK3_SRC1_POSXY/VELXY/VELZ=6`); altura del barómetro (`EK3_SRC1_POSZ=1`); guiñada (brújula o visión con cambio de fuente) pendiente de probar en SITL (Fase 4), porque el marcador no se ve desde el punto de despegue. AUD-05 exige esta configuración. Los parámetros de la placa los cambia la autora en la Fase 5 |
| A-13 | Función de CH7: interruptor físico y valor actual de `RC7_OPTION` | Mission Planner. Banco (30/11): ningún interruptor SWA a SWD mueve CH7; SWC = CH5 (Stabilize/AltHold/Guided), SWD = CH6 (1000/2000). En la placa (Full Parameter List, 30/11): `RC7_OPTION=4` (RTL), `RC7_TRIM=1000`, `RC7_MIN=999`, `RC7_MAX=2000`. **Resuelta:** CH7 tiene RTL configurado en la placa, pero ningún interruptor de la emisora lo acciona; con esta configuración el RTL por interruptor no está disponible |
| A-14 | ¿Se corrige la numeración de fases en la auditoría de requisitos y en `COMPONENTES_DRON_ACTUALIZADO.md`? | Fuera del alcance de esta tarea |
| A-15 | ¿El estado de armado y en vuelo forma parte de las condiciones de disponibilidad? | R-13, RQ-09. **Decidida (30/11): solo armado**, como en el AUD actual (la selección de GUIDED exige armado y se pierde al desarmar). No se exige "en el aire". Se descarta la altura barométrica por la deriva de más de 3 m observada en banco. Riesgo aceptado y documentado: si se baja SWC a GUIDED antes de despegar, el PC puede enviar velocidades con el vehículo en el suelo. Mitigación operativa: bajar SWC solo después del despegue manual |

## 17. Numeración oficial de fases

| Fase | Nombre |
|---|---|
| 0 | Inventario |
| 1 | Estados, autorización y recuperación |
| 2 | Visión y pérdida de ArUco |
| 3 | Comunicaciones, controlador y arquitectura de órdenes |
| 4 | Pruebas reproducibles |
| 5 | Configuración y dossier técnico |
| 6 | Validación final y evaluación de riesgos |

Correcciones aplicadas el 26/11: §10 del inventario y la cabecera y §1, §9.3, §10 y §11 de este documento (la revisión 1 usaba "Bloque A" a "Bloque E"). Las referencias "Fase 02" de §18 y §19 de la auditoría de requisitos equivalen a la **Fase 1** (especificación de estados) y su §20.7 omite la Fase 6 y usa otros nombres: pendiente de A-14. Los hallazgos no cambian.

## 18. Respuesta requerida por situación (especificación, 01/12/2026)

**Base:** decisiones A-7 a A-10 y A-15 (§16, 30/11), comprobaciones de banco C2, C3 y SWC (30/11) y el código de AUD-05 en su versión del 26/11 (§19). §4-§13 describen el código anterior. Para cada situación, la tabla fija qué se requiere y si el código actual ya lo cumple (lectura del código, más `--test` según §19; nada probado en SITL ni en vuelo). Sin cambios de código ni de parámetros.

**Reglas generales:**
- Fuera de GUIDED, el PC nunca envía órdenes de movimiento. Sigue procesando y publicando visión validada mientras no haya fallo de transporte.
- En EMERGENCIA dentro de GUIDED envía velocidad 0 en cada ciclo. Es un intento: la parada no está confirmada.
- Toda salida de CONTROL_ACTIVO deja registrada su causa. El control solo vuelve con una nueva selección de GUIDED (A-8), 10 medidas válidas y todas las condiciones de disponibilidad, que se comprueban en cada ciclo.
- Liberación de una EMERGENCIA: pasar SWC a Stabilize o AltHold (A-10). Excepción: el fallo de transporte, que solo se libera reiniciando el programa.

| # | Situación | Cómo se detecta | BUSQUEDA / VALIDACION | CONTROL_ACTIVO | Causa registrada | Reanudación | ¿Código actual conforme? |
|---|---|---|---|---|---|---|---|
| 1 | Selección intencionada: SWC a GUIDED, armado | Paso a GUIDED observado en la sesión | Se anota la selección; la validación sigue | — | — | Entra en control con 10/10 y disponibilidad | Sí (A-8) |
| 2 | Arranque o reinicio del programa con GUIDED ya activo | Sin transición observada | Sin control | — | `SELECCION_GUIDED_NO_OBSERVADA…` (disponibilidad) | Subir y bajar SWC | Sí (A-8) |
| 3 | **Intervención voluntaria** (Stabilize o AltHold) | Modo destino (A-9) | Nada; se conserva la validación | Retira el control **sin** emergencia | `INTERVENCION_PILOTO` (evento) | Nueva selección de GUIDED | Sí (A-9, A-10) |
| 4 | **Salida a LAND, RTL u otro modo**: failsafe de radio (`FS_THR_ENABLE=1`), GCS (`FS_GCS_ENABLE=1`), EKF (`FS_EKF_ACTION=1`) o estación de tierra [P] | Modo destino (A-9) | Nada: no había control | EMERGENCIA | `SALIDA_DE_GUIDED_A_<modo>` | SWC a Stabilize o AltHold, y después nueva selección | Sí (A-9) |
| 5 | **Pérdida de visión** (marcador ausente o rechazado, incluido el ángulo > 25° de D-5) | Frame no válido | VALIDACION → BUSQUEDA (la cuenta se reinicia) | **D-1:** hueco < 0,5 s → sigue en control con orden 0 y sin publicar pose; a los 0,5 s → EMERGENCIA | `PERDIDA_VISION_EN_CONTROL (t s)` | Como en 4 | **Sí (Fase 3):** D-1 en AUDITORIA_03 §3.4; D-5 en §3.3 |
| 6 | **Pérdida del vídeo** (emisor apagado o interferencia) | **D-2:** gris medio < 60 o diferencia con el fotograma anterior > 20 → `PERDIDA_VIDEO`, sin detección | Igual que 5 | Igual que 5: cuenta dentro de D-1 | Motivo de rechazo `PERDIDA_VIDEO`; causa de emergencia `PERDIDA_VISION_EN_CONTROL` | Como en 4 | **Sí (Fase 3, §3.3).** Umbral de diferencia pendiente de validar con movimiento (Fase 4) |
| 7 | Cámara sin fotograma (`cap.read` falso) | `ret` falso | EMERGENCIA; 0 si hubo órdenes; **el programa termina** | Ídem | `FALLO_CAMARA` | Reiniciar el programa; la autora toma el mando con SWC | Sí. **Banco (03/12/2026):** al desenchufar el receptor USB, `ret=False` en 47 ms; al volver a enchufar no se recupera (se reinicia el programa). AUDITORIA_03 §3.8 |
| 8 | Bloqueo de `cap.read` | No se detecta en AUD-05 | — | — | — | — | **No observado (banco, 03/12/2026):** desenchufar el receptor USB da `ret=False` en 47 ms, sin bloqueo (AUDITORIA_03 §3.8). Sin vigilante independiente en AUD-05: riesgo residual (RQ-24) |
| 9 | Pausa del ciclo ≥ 0,5 s | `dt` | EMERGENCIA | EMERGENCIA | `PAUSA_CICLO_EXCESIVA` / `WATCHDOG_FSM` | Como en 4 | Sí |
| 10 | Pérdida de disponibilidad: desarmado, `system_status` distinto de ACTIVE, EKF, heartbeat ≥ 2 s, poses | `evaluar_disponibilidad_control` en cada ciclo | Impide entrar en control | EMERGENCIA; recuperar la disponibilidad no reanuda | `DISPONIBILIDAD_PERDIDA_EN_CONTROL` + motivo | Como en 4 | Sí. **Verificado en SITL 4.5.7 (03/12/2026):** CRITICAL con failsafe de radio, GCS o batería; STANDBY posado; ACTIVE en vuelo (AUDITORIA_03 §3.9) |
| 11 | Excepción al publicar o enviar | Excepción | Transporte enclavado | Transporte enclavado | Causa del envío | **Solo reiniciando el programa** | Sí |
| 12 | Hueco de publicación de visión | Cadencia; `TIMEOUT_POSE_EXTERNA_S` = 0,5 s desde D-1 | Se reinicia el historial | En el hueco tolerado (< 0,5 s) el historial se conserva y no se publica nada; a los 0,5 s, EMERGENCIA por D-1 | `PERDIDA_VISION_EN_CONTROL` | Como en 4 | **Sí (Fase 3, §3.4)** |
| 13 | Enlace degradado sin excepción | Solo a través del heartbeat (10) | — | — | — | — | **Medido (banco, 03/12/2026):** PC → dron ≈ 0,1–0,3 %, dron → PC ≈ 0,8–1,3 %, duplicados solo en la bajada. Se mantiene UDP sin acuse, con riesgo residual (AUDITORIA_03 §3.7) |
| 14 | Excepción no prevista | `Exception` | EMERGENCIA; 0 si hubo órdenes; fin | Ídem | Tipo de excepción | Reiniciar el programa | Sí |
| 15 | Reinicio del autopiloto | Indirecta: heartbeat, desarmado o modo (10, 4) | — | Por 10 o 4 | La de 10 o 4 | Como en 4 | Aceptable (RQ-28) |
| 16 | Degradación de la visión (válida pero menos fiable) | No existe el concepto | — | — | — | — | **Parcial (Fase 3):** D-5 rechaza la Z con el marcador a > 25° en horizontal y D-2 la pérdida de vídeo. Sin decisión general sobre degradación; la guiñada visual no tiene filtro de saltos (propuesta en AUDITORIA_03 §3.6) |
| 17 | **Batería baja** | No la detecta el PC; el autopiloto tampoco hoy: tensión mostrada de 655,34 V, `BATT_FS_*_ACT=0` | — | — | — | — | **No. Bloqueante para volar**: calibración y umbrales 3S (R-37, R-53), **Fase 5**. **SITL 4.5.7 (03/12/2026):** con umbrales de 4S y una 3S, el failsafe de batería con acción 0 deja `system_status` en CRITICAL de forma permanente → AUD-05 nunca tendría control (AUDITORIA_03 §3.9) |
| 18 | SWC bajado a GUIDED antes de despegar | No se distingue (A-15: solo armado) | — | Podría ordenar velocidad en el suelo | — | — | Riesgo aceptado. **Mitigado [SITL 4.5.7, 03/12/2026]:** armado en el suelo, `system_status` = STANDBY → AUD-05 sin disponibilidad ni órdenes hasta el despegue (AUDITORIA_03 §3.9). La norma operativa (bajar SWC tras el despegue manual) se mantiene |

**Pendientes que salen de la tabla, por fase:**
- **Fase 2:** tolerancia a pérdidas breves de visión (5); distinguir "sin señal" de "sin marcador" (6); degradación de la visión (16); detección del marcador real (C3).
- **Fase 3:** bloqueo de `cap.read` (8); enlace sin acuse y pérdida PC → dron (13); `system_status` con failsafes en SITL (10); R-01 en 4.5.7.
- **Fase 5, antes de cualquier vuelo:** medida de tensión y umbrales de batería (17); RTL sin mando en CH7 (A-13), por decidir.
- **Actualización tras la Fase 3 (03/12/2026, AUDITORIA_03):** resueltas las de la Fase 2 (5, 6) y la Fase 3 (8, 10, 13; R-01 en SITL 4.5.7); la 16, en parte. Pasan a la Fase 4: guiñada de la visión frente a la brújula (A-12), umbral de D-2 con movimiento y comportamiento del EKF durante el hueco de D-1. Fase 5: además, `VISO_TYPE=1` y `EK3_SRC1_*`, umbrales de batería (también necesarios para que AUD-05 tenga control) y deriva del barómetro.

No se avanza a la Fase 2 sin revisión de este documento.

## 19. Correcciones aplicadas en el código (26/11/2026)

AUD-05 modificado; la descripción de §4-§9 corresponde al código **anterior** en los puntos siguientes. Detalle en la cabecera del propio AUD-05.

| Hallazgo | Corrección | Prueba (`--test`) |
|---|---|---|
| I-01, R-66 (T09) | GUIDED→ALT_HOLD/STABILIZE retira el control sin enclavar; en modo piloto se libera una emergencia que no sea de transporte | UT-15, F1-MODO |
| R-02, R-44, I-16, I-17 (T05, T06) | Los cambios de modo no reinician la validación visual | F1-R02, F1-R44 |
| R-04, R-13, R-67, R-76 | `evaluar_disponibilidad_control` por ciclo (armado, `system_status`, selección observada, EKF, heartbeat, poses); su pérdida en control enclava y su recuperación no reanuda | F1-DISP, F1-DISPONIBILIDAD |
| R-05, I-05 | Visión procesada y publicada en EMERGENCIA sin fallo de transporte; causa conservada | F1-R05 |
| I-10 | Un hueco de publicación reinicia el historial, no enclava transporte | F1-I10, UT-VISION-TX-MOCK |
| R-03, I-03 | La orden cero pasa tras un fallo de publicación | F1-R03 |
| R-68 (T17), R-15, R-22, I-04, I-11 | `r` solo actúa con enclavamiento; disponibilidad por defecto cerrada; primer ciclo sin pausa; pantalla; cero de cierre solo si hubo órdenes | F1-REARME, F1-DISP; `main()` simulado |

Pruebas: 43/43 (33 previas, 4 adaptadas) y 8 mutaciones que revierten cada corrección, todas detectadas; `main()` con vehículo y cámara simulados, 5 escenarios superados; pytest 87/87. **Ninguna prueba es SITL ni hardware.** Siguen sin corregir R-01 (máscara de la consigna), R-10 (`VISO_TYPE`), la tolerancia a pérdidas breves de visión (Fase 2), R-06, R-27, R-38, R-39 y R-69.

**Nota (03/12/2026, Fase 3):** la frase anterior describe el estado previo a la revisión (b) del 26/11. R-01 se corrigió ese día (máscara 3527) y se verificó en SITL 4.7.3 (26/11) y en SITL 4.5.7 (03/12, AUDITORIA_03 §3.9); falta la placa real. R-10 (`VISO_TYPE=1` exigido), la tolerancia D-1, R-06 y R-38 se tratan en AUDITORIA_03.
