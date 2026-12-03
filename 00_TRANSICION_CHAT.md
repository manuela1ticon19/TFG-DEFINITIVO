# Documento de transición entre chats — TFG dron ArUco

**Fecha:** 02/12/2026  
**Estado al redactarlo:** Fases 0, 1 y 2 cerradas e integradas en `main` (PR #1). La siguiente es la Fase 3.  
**Uso:** este documento es el contexto inicial para un chat nuevo. **No sustituye la verificación:** antes de actuar, contrasta cada dato con los archivos del repositorio. Si algo no coincide, mandan los archivos.

**Cómo leer los datos.** Cada dato lleva una etiqueta de procedencia:

| Etiqueta | Significado |
|---|---|
| [OBS] | Observado o medido en hardware real: cámara, banco, telemetría del dron |
| [SITL] | Obtenido en simulación |
| [CALC] | Calculado a partir de datos observados |
| [COD] | Leído del código o de un archivo de parámetros |
| [DEC] | Decisión aprobada por la autora |
| [PROP] | Propuesta todavía no aprobada |
| [NV] | No verificado: hay que contrastarlo |

---

## 1. Contexto general del TFG

### Objetivo
- **Título del TFG (cabecera de AUD-05):** "Vuelo autónomo y estable de dron en interiores mediante Pixhawk y visión artificial con marcadores ARUCO". Grado en Ingeniería en Electrónica Industrial y Automática (UVa).
- **Objetivo operativo:** un dron en interior se aproxima a una pared con un marcador ArUco y se detiene a una distancia objetivo de 80 cm ([COD] `DISTANCIA_OBJETIVO_CM = 80.0`). Para ello:
  - un PC estima la distancia por visión;
  - el PC envía consignas de velocidad al autopiloto en modo GUIDED;
  - el PC publica la pose visual al EKF.
- **Separación de papeles:**
  - el piloto (la autora) despega, aterriza y puede retomar el control en cualquier momento con el interruptor SWC;
  - el PC solo actúa en GUIDED.
- **Antecedente:** una etapa anterior ("MEJORANDO TFG", documento de unas 408 páginas) no logró demostrar un vuelo autónomo integrado. La etapa actual exige separar diseño, código, prueba offline, SITL, banco y vuelo, y no presentar como demostrado nada que no lo esté (`00_DOCUMENTO_MAESTRO_TFG_DRON_NUEVO.md` §2).

### Arquitectura

```
RunCam Nano 2 ──► TBS Unify 5,8 GHz ──► receptor Skydroid (USB/UVC) ──► PC (OpenCV, índice 0, MSMF, 640×480, ~30 FPS)
                                                                          │
                     percepción: ArUco DICT_4X4_50, ID 0, lado 35,8 cm,   │
                     solvePnP IPPE_SQUARE, filtros MRE/rango/salto, Kalman │
                                                                          ▼
                     AUD-05: FSM (BUSQUEDA → VALIDACION → CONTROL_ACTIVO / EMERGENCIA), controlador P
                                                                          │  MAVLink (DroneKit/pymavlink)
                                                                          ▼  WiFi ESP8266, UDP 14550
                     Pixhawk 2.4.8 · ArduCopter V4.5.7 (2a3dc4b7) · F450 ◄── FlySky FS-i6X (piloto)
```

### Hardware y software

| Componente | Función | Dato |
|---|---|---|
| F450 | Estructura del cuadricóptero | — |
| Pixhawk 2.4.8 | Autopiloto | ArduCopter V4.5.7 (2a3dc4b7), reportado como "Pixhawk1" [OBS 30/11] |
| RunCam Nano 2 + TBS Unify | Cámara FPV y emisor analógico de 5,8 GHz | — |
| Receptor Skydroid | Recibe el vídeo y lo entrega al PC como cámara USB (UVC) | 640×480; también acepta 352×288; 29–30 FPS reales [OBS 2.1] |
| ESP8266 | Telemetría WiFi entre el dron y el PC (UDP 14550) | Sustituye a la telemetría de 433 MHz (`COMPONENTES_DRON_ACTUALIZADO.md` §4) |
| FlySky FS-i6X | Mando del piloto | SWC → CH5: 1000 Stabilize / 1500 AltHold / 2000 Guided. SWD → CH6: 1000/2000. SWA y SWB no mueven ningún canal. Nada mueve CH7 [OBS 30/11] |
| Marcador ArUco | Referencia visual | `DICT_4X4_50`, ID 0, lado 35,8 cm, impreso en DIN A2, con arrugas; plastificado o brillante [OBS] |
| PC con Windows 11 | Ejecuta la visión y el control | Python de Anaconda (`C:\ProgramData\Anaconda3\python.exe`); OpenCV contrib 5.0.0.93, numpy 2.2.6 (`requirements.txt`) |
| WSL2 | Entorno de simulación | Ubuntu-20.04 y Ubuntu-24.04. En la 24.04 hay `~/src/ardupilot` en la etiqueta `Copter-4.5.7` con `build/sitl/bin/arducopter`, además de MAVProxy [OBS 02/12: listado de carpetas; **no se ha ejecutado en este chat**] |
| Mission Planner | Estación de tierra, `.tlog` y SITL propio | Su SITL es 4.7.3, distinto del firmware del dron |

---

## 2. Evolución del proyecto

### Fase 0 — Inventario
- **Documento:** `AUDITORIA_00_INVENTARIO_ACTUALIZADO.md`.
- **Contenido:** arquitectura, flujo, riesgos preliminares (R-xx) y la numeración oficial de fases (§10):

| Fase | Contenido |
|---|---|
| 0 | Inventario |
| 1 | Estados, autorización y recuperación |
| 2 | Visión y pérdida de ArUco |
| 3 | Comunicaciones, controlador y arquitectura de órdenes |
| 4 | Pruebas reproducibles (SITL y banco) |
| 5 | Configuración y dossier |
| 6 | Validación final |

### Fase 1 — Estados, autorización y recuperación (cerrada)
**Documentos:**
- `AUDITORIA_01_ESTADOS_AUTORIZACION_RECUPERACION.md`: §16 decisiones, §18 tabla de las 18 situaciones, §19 correcciones de código.
- `AUDITORIA_01_REQUISITOS_RIESGOS_ACTUALIZADO.md`: requisitos RQ-xx, riesgos R-xx y bloques C1–C3.

**Correcciones en AUD-05 (26/11)** [COD]:
- GUIDED → AltHold/Stabilize retira el control sin enclavar.
- Los cambios de modo no reinician la validación.
- `evaluar_disponibilidad_control` se comprueba en cada ciclo.
- La visión se sigue publicando en EMERGENCIA.
- Máscara de consigna 3527 (R-01).
- Etc. (ver §19).
- **Pruebas:** `--test` 43/43 y pytest 87/87 según el documento [NV en este chat: no se han vuelto a ejecutar].

**Decisiones [DEC]:**

| Id | Decisión |
|---|---|
| A-7 | Resuelta (ver documento) |
| A-8 | GUIDED cuenta solo si el cambio se observa con el dron armado |
| A-9 | La causa de salida se clasifica por el modo de destino |
| A-10 | Intervención del piloto (Stabilize o AltHold) → retira el control sin emergencia. Incidencia → EMERGENCIA enclavada, que se libera llevando SWC a Stabilize o AltHold. Fallo de transporte → solo se libera reiniciando el programa. Ya implementado; sin cambios de código |
| A-13 | `RC7_OPTION=4` (RTL) en la placa, pero ningún interruptor mueve CH7 |
| A-15 | Basta con "solo armado". Riesgo aceptado, con la norma operativa de **bajar SWC a GUIDED solo después del despegue manual** |

**Comprobaciones de banco (30/11)** [OBS]:
- **C2, telemetría:** sesión de 317 s por el ESP8266.
  - Pérdida dron → PC: 1,42 % (215/15136); un hueco de 101 paquetes.
  - 1613 B/s (~28 % del enlace); HEARTBEAT con intervalo máximo de 1,9 s.
  - Con visión a 30 Hz, ocupación estimada ~95 % [CALC].
  - Pérdida PC → dron: no medible.
  - ArduPilot deja `drop_rate_comm` a 0 y `RADIO_STATUS` llega todo a ceros.
- **C3, pérdida de vídeo en OpenCV:**
  - 5039 lecturas, todas con `ret=True`. La pérdida de vídeo llega como ruido (gris ~28 frente a ~124), sin congelación.
  - 13 detecciones ArUco espurias.
  - El marcador real no se detectaba demasiado cerca por las arrugas y la curvatura.
- **Batería:** 3S a 11,2 V (celdas 3,75/3,76/3,77 V), pero Mission Planner muestra 655,34 V.
  - `BATT_VOLT_MULT=4.161155E+34` [COD .param]; umbrales de 4S (`BATT_LOW_VOLT=14.4`, `BATT_CRT_VOLT=14`).
  - **Bloquea cualquier vuelo** (Fase 5).
- **Otros:** GPS u-blox detectado, sin fix. Altitud de 3,0–3,4 m con el dron sobre una mesa de 0,77 m, es decir, deriva barométrica. FAILSAFE / NO RC con el mando apagado, como se esperaba.

### Fase 2 — Visión y pérdida de ArUco (cerrada; todo en `AUDITORIA_02_VISION.md`)

| Bloque | Resultado |
|---|---|
| 2.0 Antecedentes | Extracto del documento MEJORANDO TFG. `Reg3`: Z con mediana de 133,8 cm a 120 cm reales (+11,5 %), solo como indicio. El controlador P quedó elegido en la etapa anterior y **no se reabre** |
| 2.1 Cadena de imagen [OBS] | Resolución por defecto = 640×480 = la forzada; 29,13 FPS reales. Se descarta que el error viniera de la resolución |
| 2.2/2.3 de frente [OBS] | 6 distancias entre 71 y 140 cm, detección de ~100 %, ruido de 0,03–0,12 cm. Con la calibración antigua, sesgo de **+4,7 %** (Z = 1,047·real) |
| Causa del sesgo [OBS]+[CALC] | La calibración antigua (05/10/2026) no cubría la mitad inferior de la imagen. Al recalibrar con `herramientas/f2_calibrar.py`, dos sesiones independientes dan RMS 0,39/0,40 px y fx 305,8/304,7. Al reprocesar los mismos 6 vídeos, el sesgo baja a **+0,6 % a +1,3 %** (≤ 1,5 cm). Se descarta la hipótesis del "1 píxel" de la RunCam, propuesta por otra IA |
| Incidencia de la herramienta | `cornerSubPix` con ventana fija 11×11 desplazaba las esquinas en tableros pequeños (RMS 3,4 px). Corregido: la ventana es el 40 % del lado del cuadro |
| Giro [OBS] | Detección ≥ 94 % hasta ~45°. Repetición v2 con la distancia medida: Z estable en ±1 cm entre 0° y ~33°. Los ángulos de la brújula del iPhone no concuerdan con la estimación de imagen a partir de 30° (probable interferencia metálica): **la precisión angular no está validada** |
| Bordes [OBS] | Desplazamiento lateral bien estimado (141,5 frente a 141 cm; 109 frente a 107 cm). La Z empeora fuera del eje: +0,7 % a ~26°, +4 % a ~45°, +8,6 % a ~49°. Parte podría deberse a la alineación del montaje |
| Brillo [OBS] | Con la luz del techo reflejándose de frente en el marcador plastificado, la detección cae al 4 % |
| 2.4 Pérdida [OBS]+[CALC] | La mayoría de las pérdidas son huecos de 1–3 fotogramas. Con la regla actual de AUD-05 (emergencia al primer fotograma perdido), habría 2–13 cortes cada 10 s en estático; con tolerancia de 0,5 s, ninguno. Imagen frente a ruido de vídeo: separables por gris medio y diferencia entre fotogramas. Falsos positivos: ninguno con ID 0 en el ruido; ninguno con 10 fotogramas seguidos. Oclusión con la mano: recuperación inmediata y sin Z válidas erróneas |
| 2.5 Decisiones [DEC] | Ver §5 de este documento (D-0 a D-5) |

**Calibración oficial** [DEC]:
- `calibracion_runcam.npz` = sesión `calib_20261202_165822` (SHA `fa1d5267…`).
- La antigua (SHA `929a1803…`) se conserva como `calibracion_runcam_mejorandotfg.npz`, en el repositorio y en `10. Anexos`.

### Alternativas descartadas
- **Calibraciones:** la de 14 fotos no se adoptó; se eligió la de 35. Las primeras capturas con la herramienta defectuosa quedan invalidadas.
- **FlightGear como simulador:** desaconsejado (§7).
- **Gazebo:** aplazado (§7). No está descartado del todo.
- **Toma `grab_perd_..._200430`:** eliminada, porque se grabó sin el receptor ni el dron conectados.

---

## 3. Estado actual

### Terminado y comprobado
- Fases 0, 1 y 2 documentadas y fusionadas en `main`.
- Cadena de imagen, calibración nueva, precisión de Z en el centro, comportamiento ante pérdidas y oclusión [OBS].
- Enlace de telemetría dron → PC medido (C2) [OBS].
- R-01, prueba B, en **SITL 4.7.3 de Mission Planner** (26/11) [SITL]:
  - con la máscara 3527, el vehículo siguió +0,30 y −0,30 m/s (+0,279 / −0,310 observados);
  - con 3559 no se movió;
  - evaluación 7/7 fases OK.
  - **No probado en 4.5.7 ni en la Pixhawk.**

### Implementado pero pendiente de validar
- Correcciones de la Fase 1 en AUD-05: solo pruebas sintéticas (`--test`, pytest); **nada en SITL ni en el dron**.
- Máscara 3527 en la versión 4.5.7.
- Publicación de visión externa al EKF: los parámetros del `.param` no están configurados para usarla (ver §9).

### Pendiente de desarrollar (decidido, sin implementar)
- D-1 (tolerancia de 0,5 s, coordinada con `TIMEOUT_POSE_EXTERNA_S`), D-2 (`PERDIDA_VIDEO`), D-4 (AUD-05 usa `percepcion.py`) y D-5 (Z solo con el marcador a ≤ 25° del eje). Todo para la Fase 3.
- Pendientes de la Fase 3 según la tabla §18 de la Fase 1:
  - bloqueo de `cap.read` (R-06);
  - enlace sin acuse y pérdida PC → dron (R-38);
  - `system_status` con failsafes en SITL;
  - R-01 en 4.5.7.
- Fase 5, antes de cualquier vuelo:
  - calibración de la medida de batería y umbrales de 3S (R-37, R-53);
  - RTL sin mando en CH7 (A-13);
  - configuración del EKF para visión externa (R-10).
- Reimprimir el marcador (D-3).

### Limitaciones conocidas
- La Z sobreestima en los bordes de la imagen.
- La detección se pierde con brillos y con interferencias del vídeo analógico.
- No hay referencia angular fiable.
- El enlace es UDP sin acuse.
- La medida de batería es inválida.
- Hay deriva barométrica en interior.
- GPS sin fix en interior.

### Separación de resultados

| Ámbito | Qué hay |
|---|---|
| **Físico, cámara y banco** | Fase 2 completa; C1–C3; lectura de interruptores; batería; parámetros leídos de la placa |
| **Físico, vuelo** | **Ninguno en esta etapa.** No hay vuelo autónomo demostrado |
| **SITL** | R-01, prueba B, y telemetría a 4 Hz, solo en SITL 4.7.3 (26/11). Hay registros de chats anteriores en WSL (`SITL15_*`, `SITL16_*`, `TFG_RESPALDO_SITL`) **[NV: no revisados]** |
| **Sintético** | `--test` 43/43, pytest 87/87 (según el documento de la Fase 1) |

---

## 4. Archivos y estructura del repositorio

| Archivo | Para qué sirve |
|---|---|
| `00_DOCUMENTO_MAESTRO_TFG_DRON_NUEVO.md` | Objetivo, rigor, arquitectura conceptual, principios de desarrollo. **Leer primero** |
| `README.md` | Entrada al repositorio. **Desactualizado:** las casillas de estado no reflejan las Fases 1 y 2 |
| `AUDITORIA_00_INVENTARIO_ACTUALIZADO.md` | Inventario, riesgos preliminares y numeración oficial de fases |
| `AUDITORIA_01_REQUISITOS_RIESGOS_ACTUALIZADO.md` | Requisitos RQ-xx (§16), riesgos R-xx (§17), R-01 a R-05, `.param`, comunicaciones, C1–C3 |
| `AUDITORIA_01_ESTADOS_AUTORIZACION_RECUPERACION.md` | FSM, decisiones A-x, tabla de 18 situaciones (§18), correcciones de código (§19). Ojo: §4–§13 describen el código **anterior** |
| `AUDITORIA_02_VISION.md` | Fase 2 completa, decisiones D-0 a D-5 y notas para la Fase 3 |
| `COMPONENTES_DRON_ACTUALIZADO.md` | Inventario de hardware |
| `AUD-05_v5.22_vision_externa_candidata.py` | Programa principal, unas 2800 líneas: visión, FSM, control P, MAVLink, publicación de pose. No certificado para vuelo |
| `percepcion.py` | Percepción extraída de AUD-05 (calibración, detección, validación, Kalman). Referencia de visión (D-4) |
| `test_percepcion.py` | Pruebas de `percepcion.py` (pytest) |
| `procesar_offline.py` | Procesa vídeo grabado con `percepcion.py` y genera `registro.csv`. Opciones `--calibracion`, `--lado-cm`, `--id`, `--fps`, `--salida` |
| `calibracion_runcam.npz` / `calibracion_runcam_mejorandotfg.npz` | Calibración oficial nueva / antigua |
| `Param_Pixhawk_2511.param` | Parámetros de la placa (25/11) |
| `requirements.txt` | numpy, opencv-contrib-python y pytest. DroneKit/pymavlink no aparecen [NV] |
| `herramientas/sitl_consigna_aud05.py` | Prueba B de R-01 en SITL (`--ensayo`, `--capturar`, `--evaluar`). Nunca arma ni cambia de modo |
| `herramientas/c3_opencv_perdida_video.py` | Registro de `cap.read` por fotograma (C3) |
| `herramientas/f2_1_cadena_imagen.py` | Resolución y FPS reales (2.1) |
| `herramientas/f2_grabar.py` | Grabación FFV1 sin pérdidas: `ETIQUETA [duracion] [indice]` |
| `herramientas/f2_calibrar.py` | Calibración con cobertura 3×3, fotos guardadas y `--desde CARPETA`. No sobrescribe la calibración oficial |
| `antecedentes/` | Extracto del documento MEJORANDO TFG, `calibracion.py` antiguo, `Reg3_SINCELO_Controlador_P.txt` |
| `resultados/` | **Ignorado por Git (`.gitignore`), solo local, ~1,3 GB**: `.tlog`, CSV de C3 y SITL, vídeos y procesados de la Fase 2, carpetas de calibración. Contiene datos privados (fotos con personas, `.tlog`). **No subir** |

**Leer antes de trabajar:**
1. el documento maestro;
2. este documento;
3. `AUDITORIA_02_VISION.md` §2.5;
4. `AUDITORIA_01_ESTADOS_AUTORIZACION_RECUPERACION.md` §16, §18 y §19;
5. `AUDITORIA_01_REQUISITOS_RIESGOS_ACTUALIZADO.md` R-01 y §13;
6. el código de AUD-05 que se vaya a tocar.

---

## 5. Decisiones técnicas que deben respetarse

### Restricciones de trabajo de la autora [DEC]
- Cambios mínimos.
- Nada de auditorías generales ni de repetir pruebas.
- No inventar resultados ni convertir datos sintéticos en evidencia.
- Distinguir dato observado, generado, transmitido y calculado.
- No declarar "COHERENTE" sin evidencia.
- Respuestas breves y prácticas.
- **No modificar `AUD-05_v5.22_vision_externa_candidata.py`, `percepcion.py` ni `procesar_offline.py` sin aprobación expresa.**
- **No transmitir consignas de movimiento, no armar, no cambiar de modo, no despegar ni aterrizar.** Eso lo hace la autora, incluso en SITL salvo que lo autorice.
- Datos privados (`.tlog`, capturas con GPS, fotos con personas): nunca al repositorio público.
- Antes de cambiar código: proponer, esperar la aprobación y después aplicar.

### Decisiones de la Fase 2 (implementar en la Fase 3) [DEC]

| Id | Decisión |
|---|---|
| D-0 | Calibración nueva oficial (SHA `fa1d5267…`) |
| D-1 | Tolerancia a la pérdida de visión en CONTROL_ACTIVO = **0,5 s (15 fotogramas)**. Durante el hueco se ordena **velocidad 0**, nunca una pose antigua. Si se supera → EMERGENCIA, como ahora. **Acoplada** a `TIMEOUT_POSE_EXTERNA_S = 0.25` (AUD-05 líneas 981–988), que hoy cortaría el control a los 0,25 s: hay que ajustar los dos juntos |
| D-2 | Pérdida de vídeo: gris medio < 60 **o** diferencia con el fotograma anterior > 20 → motivo `PERDIDA_VIDEO`; se descartan las detecciones de ese fotograma; cuenta como pérdida dentro de D-1 |
| D-3 | Marcador sin plastificar ni satinar, plano y sobre soporte rígido; reimprimir. Mientras tanto se usa el actual. Evitar luz cenital de frente |
| D-4 | `percepcion.py` es la única implementación de referencia; AUD-05 debe usarla (cierra RQ-47). Retirar o actualizar `MTX_RUNCAM_CALIBRADA`/`DIST_RUNCAM_CALIBRADA` (líneas 102–110), que tienen escrita la calibración antigua; hoy solo sirven de respaldo y para las pruebas internas |
| D-5 | Z válida solo si el centro del marcador está a ≤ 25° del eje óptico en horizontal (atan(x/z)). Si no, cuenta como pérdida (D-1) |

### No modificar sin motivo
- FSM y reglas de la tabla §18 de la Fase 1 (A-8, A-9, A-10, A-15).
- Validación con 10 fotogramas.
- Filtros MRE ≤ 8 px, 20–250 cm y salto ≤ 40 cm.
- Controlador P (`Kp_z = 0.015`, máximo 0,30 m/s, objetivo 80 cm).
- Máscara 3527.
- Liberación del fallo de transporte solo reiniciando el programa.

### No dar por resuelto
- R-01 en 4.5.7.
- R-10 (`VISO_TYPE=0`, `EK3_SRC1_POSXY=3`).
- Batería (R-37, R-53).
- R-06 (bloqueo de `cap.read`).
- R-38 (UDP sin acuse).
- R-42 (el EKF puede dar posición válida durante unos 7–10 s sin visión).
- `system_status` con failsafes.
- Precisión angular.
- Z en los bordes.

### Evitar complejidad
- Principios del documento maestro (§8): nada de capas o supervisores sin función demostrable, ni variantes de archivos, ni reabrir decisiones.

---

## 6. Estado de GitHub (verificado el 02/12/2026)

| Elemento | Estado |
|---|---|
| Rama activa local | `main` (7f3b355), sincronizada con `origin/main` |
| Ramas | `main`, `Fase-2` (cbe9894, también en remoto) |
| Último merge | **PR #1** "Merge pull request #1 from manuela1ticon19/Fase-2" → la Fase 2 está integrada en `main` |
| Commits | `7f3d6aa` Initial → `93354c6` README → `cf95f30` upload → `ceb5ff6` "Actualizacion TFG hasta 1 fase" → `cbe9894` "Fase 2 completada" → `7f3b355` merge |
| Árbol de trabajo | Limpio al revisar; este documento es nuevo y no está confirmado en Git |
| CLI `gh` | No instalada en Git Bash: no se pudo listar los PR desde la terminal |

**Procedimiento observado** (es la práctica seguida, no una norma escrita):
- La Fase 1 se confirmó directamente en `main`.
- La Fase 2 se trabajó en una rama `Fase-2`, que la autora confirmó y fusionó mediante PR en GitHub.
- **Siguiente trabajo:** crear `Fase-3` desde `main` actualizado.
- Commits y push solo cuando la autora lo pida.

---

## 7. Próxima fase: Fase 3 — Comunicaciones, controlador y arquitectura de órdenes

**Objetivo:** que AUD-05 aplique las decisiones de la Fase 2 y que la interfaz MAVLink y EKF quede definida contra la versión 4.5.7, para poder probarla en la Fase 4.

**Tareas** (de la tabla §18 y de AUDITORIA_02 §2.5):
1. Implementar D-1 junto con `TIMEOUT_POSE_EXTERNA_S`, D-2, D-4 y D-5, con pruebas sintéticas que las cubran.
2. Comprobar R-01 (máscara 3527) en **SITL 4.5.7**.
3. Definir los mensajes y parámetros EKF para visión externa (R-10: `VISO_TYPE`, `EK3_SRC1_*`). Se documentan; la placa no se cambia sin autorización.
4. Bloqueo de `cap.read` (R-06).
5. Pérdida PC → dron y enlace sin acuse (R-38, C2).
6. `system_status` con failsafes en SITL.

**Dependencias:**
- D-4 conviene hacerlo antes de D-1, D-2 y D-5, para no implementarlas dos veces.
- R-01, R-03 y R-04 se abordan juntos (§10 del inventario).
- Los parámetros de batería y del EKF de la placa son de la Fase 5, pero bloquean el vuelo.

**Revisar antes de tocar código:**
- la FSM de AUD-05 (líneas ~250–450);
- `PublicadorVisionExterna.publicar` (~970–1020);
- `cargar_calibracion_optica` (~708);
- las diferencias entre los validadores de AUD-05 (`salto_max`) y de `percepcion.py` (`vel_max_cm_s · dt`);
- las pruebas `--test` y `test_percepcion.py`.

**Plataforma de simulación, propuesta pendiente de confirmar [PROP]:**
- Fase 4 con SITL 4.5.7 en WSL Ubuntu-24.04, Mission Planner como estación de tierra y para los `.tlog`, y MAVProxy para simular los interruptores (`rc 5 …`).
- AUD-05 recibiría como visión las grabaciones reales de la Fase 2.
- Gazebo 3D se decidiría en la Fase 5, según la viabilidad del vuelo real; FlightGear no se usaría.
- La autora valora tener algo visual para el tribunal. La propuesta para eso:
  - vídeo del vuelo real sincronizado con la pantalla de AUD-05 y la gráfica de Z;
  - SITL en Mission Planner para los fallos.
- **La autora no ha confirmado esta propuesta.**

---

## 8. Instrucciones de trabajo para el nuevo asistente
1. Lee el documento maestro, este documento y las secciones indicadas en §4. Comprueba `git status`, la rama y el último commit.
2. Verifica contra los archivos cada dato que vayas a usar. Si no coincide, avisa y manda el archivo.
3. **No modifiques nada** hasta presentar un diagnóstico y un plan, y recibir la aprobación. Los archivos protegidos (AUD-05, `percepcion.py`, `procesar_offline.py`) necesitan aprobación expresa.
4. Propón los cambios mínimos, con las líneas afectadas, la prueba que lo demuestra y el riesgo.
5. Documenta en un archivo de la fase (p. ej. `AUDITORIA_03_*.md`), siguiendo el estilo de `AUDITORIA_02_VISION.md`: tabla de resultados, etiqueta de procedencia y conclusión. Las decisiones se anotan solo cuando la autora las aprueba.
6. No repitas pruebas ni análisis ya hechos (Fase 2, R-01 en 4.7.3, C1–C3). Los resultados están en `resultados/` (local).
7. Python: `& "C:\ProgramData\Anaconda3\python.exe"`, con `$env:PYTHONIOENCODING="utf-8"`. No uses `python -I` (no encuentra cv2).
8. Escribe en español, de forma breve y práctica. Explica los pasos físicos con detalle cuando la autora deba hacer una prueba.

---

## 9. Dudas, contradicciones y datos no confirmados

| # | Asunto | Detalle |
|---|---|---|
| 1 | §19 de la Fase 1 dice "siguen sin corregir R-01 (máscara)" | Pero R-01 consta corregido a 3527 en el inventario, en los requisitos y en el código ([COD] `0b0000110111000111` = 3527). Probablemente §19 se refiere a la falta de validación en 4.5.7. Hay que aclararlo en el documento |
| 2 | Tabla §18 de la Fase 1, filas 5, 6 y 16 | Remiten a la "Fase 2". Las filas 5 y 6 ya tienen decisión (D-1, D-2), pero la tabla no se ha actualizado. La fila 16 (degradación de la visión) solo está cubierta en parte por D-5: **no hay decisión explícita** |
| 3 | `.param` del 25/11 | `VISO_TYPE=0` y `EK3_SRC1_POSXY/VELXY=3` (GPS), mientras AUD-05 publica visión externa (`EKF_EXTERNAL_NAV_VALUE=6`). No se ha verificado si la placa coincide hoy con el archivo |
| 4 | `ALTURA_CENTRO_ARUCO_M = 1.5` en AUD-05 | Las pruebas usaron el centro del marcador a 0,93 m. La altura de la instalación de vuelo no está decidida |
| 5 | SITL en WSL | Hay un binario 4.5.7 y registros SITL15/16 de chats anteriores, no revisados ni ejecutados aquí. La prueba B se hizo en SITL 4.7.3 de Mission Planner, no en el de WSL |
| 6 | Resultados de pruebas sintéticas (43/43, 87/87) | Constan en el documento de la Fase 1; no se han vuelto a ejecutar en este chat |
| 7 | `requirements.txt` | No incluye DroneKit/pymavlink, que AUD-05 y `sitl_consigna_aud05.py` usan |
| 8 | Ángulos de la repetición v2 | La brújula y la imagen no concuerdan a partir de 30°. Precisión angular no validada |
| 9 | Z en los bordes | No se puede separar el error óptico de una posible desalineación de la línea de 93 cm |
| 10 | Antecedentes MEJORANDO TFG | Se conocen por un extracto generado con ChatGPT, no cotejado con el original |
| 11 | README | Desactualizado |
| 12 | `ESTADO_PROYECTO.md` | Propuesto en el documento maestro §9; no existe |
| 13 | Parte de este documento se basa en el resumen de la primera mitad del chat | Los datos de C2, C3 y banco están además escritos en `AUDITORIA_01_REQUISITOS_RIESGOS_ACTUALIZADO.md`: si hay discrepancia, manda ese archivo |

---

## Anexo — Prompt maestro para el nuevo chat
(Se reproduce también en la conversación de traspaso.)

```
Hola. Continúo el desarrollo de mi TFG (dron F450 + Pixhawk ArduCopter 4.5.7 que se aproxima a una pared con un marcador ArUco, visión en PC con OpenCV, control externo en GUIDED). El repositorio es la carpeta abierta en VS Code.

Antes de hacer nada:
1. Lee, en este orden: 00_DOCUMENTO_MAESTRO_TFG_DRON_NUEVO.md, 00_TRANSICION_CHAT.md, AUDITORIA_02_VISION.md (sobre todo §2.5), AUDITORIA_01_ESTADOS_AUTORIZACION_RECUPERACION.md (§16, §18, §19) y AUDITORIA_01_REQUISITOS_RIESGOS_ACTUALIZADO.md (R-01 y §13).
2. Usa 00_TRANSICION_CHAT.md como contexto inicial, NO como sustituto de la verificación: contrasta con los archivos reales cada dato que vayas a usar y señala cualquier discrepancia (mandan los archivos).
3. Comprueba el estado real de Git: rama activa, último commit, ramas locales y remotas, cambios sin confirmar.
4. Identifica la siguiente fase (según la documentación debería ser la Fase 3 — Comunicaciones, controlador y arquitectura de órdenes) y sus objetivos, tareas y dependencias, y revisa las partes del código de AUD-05 afectadas.
5. Preséntame un DIAGNÓSTICO breve (estado verificado, discrepancias encontradas, dudas) y un PLAN DE TRABAJO para la fase, por pasos, indicando qué archivos tocarías y cómo se probaría cada cambio.

Reglas:
- No modifiques, crees ni borres ningún archivo, ni hagas commits, hasta que apruebe el plan.
- AUD-05_v5.22_vision_externa_candidata.py, percepcion.py y procesar_offline.py solo se tocan con mi aprobación expresa.
- No transmitas consignas de movimiento, no armes, no cambies de modo ni ejecutes despegues o aterrizajes (ni siquiera en SITL salvo que yo lo autorice); eso lo hago yo.
- No inventes resultados; distingue observado (hardware), SITL, sintético, calculado y propuesto. No atribuyas al dron real resultados de SITL.
- No repitas pruebas o auditorías ya hechas ni reabras decisiones aprobadas (D-0 a D-5, A-7 a A-15) sin un motivo concreto.
- Cambios mínimos, sin arquitecturas ni capas nuevas innecesarias.
- No subas datos privados (resultados/, .tlog, fotos) al repositorio.
- Respuestas en español, breves y prácticas.
```
