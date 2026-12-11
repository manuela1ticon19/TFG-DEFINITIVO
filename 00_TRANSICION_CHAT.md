# Documento de transición entre chats — TFG dron ArUco

**Fecha:** 06/12/2026 (cierre del Chat 2).
**Estado al redactarlo:** Fases 0 a 4 cerradas e integradas en `main` (PR #1 Fase 2, PR #2 Fase 3, PR #3 Fase 4). La siguiente es la **Fase 5**. No hay rama `Fase-5` todavía.
**Historia:**
- el Chat 1 cubrió las Fases 0–2;
- el Chat 2 cubrió las Fases 3 y 4;
- este documento sustituye a la versión del 02/12.

**Actualización del 10/12/2026:**
- La **Fase 5** está en curso en la rama `Fase-5` (commit `9b82865`, subido a GitHub): placa configurada, pruebas en casa sin hélices hechas y procedimientos del laboratorio escritos. Detalle en `AUDITORIA_05_CONFIGURACION_VUELO.md` y `PREPARACION_PRUEBA_FINAL.md`.
- Pendiente: los vuelos en el laboratorio (5.5–5.8).
- Empieza en paralelo la **redacción de la memoria** (§10). Las secciones 2–9 siguen describiendo el estado a 06/12; ante cualquier duda, mandan las auditorías.

**Actualización del 10/12/2026 (tarde), rama `seleccion_controlador` (commits `ad4b6f0` y `70ef613`, en GitHub, sin fusionar en `main`):**
- **Comparación de leyes P/PI/PD/PID en el SITL hecha** (AUDITORIA_05 §5.10): 14 vuelos válidos (8 de comparación, 4 con viento y 2 realistas en ALT_HOLD). Se mantiene la **P de AUD-05** (Kp 0,008); AUD-05 no se ha tocado.
- Hallazgo: la velocidad que AUD-05 deriva de la pose es muy ruidosa. En el SITL hizo falta `VISO_VEL_M_NSE 5.0` (en la placa sigue 0,2): se decide tras medir en el laboratorio.
- La medida del retardo y del ruido de la visión en la placa (§5.11) se hará dentro de 5.5 (PREPARACION §4).

**Uso:** contexto inicial para el Chat 3. **No sustituye la verificación.** Antes de actuar, contrasta cada dato con los archivos del repositorio; si algo no coincide, mandan los archivos y hay que avisar.

**Etiquetas de procedencia:**

| Etiqueta | Significado |
|---|---|
| [OBS] | Observado o medido en hardware real: cámara, banco, placa, telemetría |
| [SITL] | Simulación (SITL 4.5.7 en WSL, salvo que se diga otra cosa) |
| [SINT] | Prueba sintética o unitaria |
| [CALC] | Calculado a partir de datos |
| [COD] | Leído del código, de la fuente de ArduPilot o de un archivo de parámetros |
| [DEC] | Decisión aprobada por la autora (o delegada expresamente por ella) |
| [PROP] | Propuesta no aprobada |
| [HIP] | Hipótesis no demostrada |
| [NV] | No verificado |

---

## 1. Contexto general del TFG
- **Título (cabecera de AUD-05):** «Vuelo autónomo y estable de dron en interiores mediante Pixhawk y visión artificial con marcadores ARUCO». Grado en Ingeniería en Electrónica Industrial y Automática (UVa).
- **Objetivo operativo:** el dron, en interior, se aproxima a una pared con un marcador ArUco y se detiene a **80 cm** (`DISTANCIA_OBJETIVO_CM = 80.0` [COD]).
  - Un PC estima la distancia por visión.
  - El PC envía consignas de **velocidad** en GUIDED.
  - El PC publica la pose visual al EKF de la Pixhawk.
- **Papeles:**
  - la piloto (la autora) despega, aterriza y retoma el control con el interruptor SWC;
  - el PC solo actúa en GUIDED.
- **Antecedente:** la etapa «MEJORANDO TFG» no demostró un vuelo autónomo integrado. Esta etapa separa diseño, código, offline, SITL, banco y vuelo, y no presenta como demostrado nada que no lo esté (`00_DOCUMENTO_MAESTRO_TFG_DRON_NUEVO.md` §2).
- **No hay ningún vuelo real en esta etapa.** Todo lo de vuelo es SITL.

---

## 2. Estado técnico actual

### 2.1 Arquitectura
```
RunCam Nano 2 ─► TBS Unify 5,8 GHz ─► receptor Skydroid (USB-C, UVC) ─► PC Windows 11
                                                                   │ OpenCV, índice 0, 640×480, ~29–31,5 FPS
            percepcion.py: ArUco DICT_4X4_50, ID 0, lado 35,8 cm,  │ solvePnP IPPE_SQUARE, filtros MRE/rango/salto,
            Kalman, D-2 (vídeo perdido), D-5 (≤25°), imagen congelada (iguales_max)
                                                                   ▼
            AUD-05: FSM BUSQUEDA → VALIDACION (10 fotogramas) → CONTROL_ACTIVO / EMERGENCIA
            Control P de la distancia (Kp_z 0,008 (m/s)/cm, máx. 0,30 m/s, objetivo 80 cm), Vy = Vz = 0
                                                                   │ MAVLink (DroneKit + pymavlink)
                                                                   ▼ WiFi ESP8266, UDP 14550 (red «DRONE»)
   SET_POSITION_TARGET_LOCAL_NED (máscara 3527) + VISION_POSITION_ESTIMATE + VISION_SPEED_ESTIMATE
                                                                   ▼
            Pixhawk 2.4.8 («Pixhawk1») · ArduCopter V4.5.7 (2a3dc4b7) · F450 QUAD/X ◄── FlySky FS-i6X → FS-iA6B
```
- AUD-05 **no ordena guiñada ni altura**. La altura la mantiene la placa (barómetro); el lateral, la placa con su EKF.
- La velocidad que publica AUD-05 se **deriva de dos poses consecutivas** [COD].

### 2.2 Hardware

| Componente | Dato | Procedencia |
|---|---|---|
| F450, QUAD/X | `FRAME_CLASS 1`, `FRAME_TYPE 1` | [COD .param 04/12] + [OBS] mensajes de arranque |
| Pixhawk 2.4.8 | ArduCopter V4.5.7 (2a3dc4b7), se identifica como «Pixhawk1» | [OBS] |
| Batería | 3S1P 4200 mAh 35C. **La placa mide 655 V** (`BATT_VOLT_MULT 4.16E+34`), con umbrales de 4S (`BATT_LOW_VOLT 14.4`, `BATT_CRT_VOLT 14`, `BATT_ARM_VOLT 14.7`) | [OBS 30/11 y 06/12] + [COD] |
| RunCam Nano 2 + TBS Unify | Vídeo analógico de 5,8 GHz. **Se degrada tras ~15 min con batería en tierra** (detección del 40–75 %) [OBS]; causa probable el calor [HIP] | B4 |
| Receptor Skydroid | USB-C (UVC), índice 0. Antenas **en «V» hacia arriba**; hasta B1 estuvieron tumbadas | [OBS] |
| ESP8266 | Telemetría WiFi UDP 14550. Pérdida PC → dron 0,1–0,3 %, dron → PC 0,8–1,3 %, RTT ~50 ms | [OBS] Fase 3 |
| FS-i6X + FS-iA6B | SWC → CH5: arriba ≈1000 **STABILIZE**, centro ≈1500 **ALT_HOLD**, abajo ≈2000 **GUIDED**. SWD → CH6 (descartado en esta versión). Nada mueve CH7 | [OBS 30/11] + [COD] `FLTMODE1 0`, `FLTMODE4 2`, `FLTMODE6 4` (.param 25/11 y copia del 04/12) |
| GPS u-blox | Instalado; en interior, 4–7 satélites sin fiabilidad. El EKF no lo usa | [OBS] |
| Brújula | En la sala de la autora: ±20–40° según la posición, inestable. El rumbo ya no depende de ella | [OBS] A3 |
| Marcador | ID 0, 35,8 cm, A2. Pendiente de reimprimir sin plastificar (D-3) | [OBS] |
| PC | Windows 11; Python de Anaconda `C:\ProgramData\Anaconda3\python.exe` (3.11) | [OBS] |
| WSL2 Ubuntu-24.04 | SITL ArduCopter 4.5.7 (`~/sitl_f3/logs`), arrancado con `herramientas/f3_sitl_wsl.sh` | [OBS] |

### 2.3 Parámetros de la placa (estado tras la Fase 4)
- Copia anterior a los cambios: `resultados/fase4/Param_Pixhawk_20261204_antes_4-3.param` (local).
- `Param_Pixhawk_2511.param` (repositorio) es la foto del 25/11 y **ya no refleja la placa**.

| Parámetro | Valor actual | Cambiado en | Motivo |
|---|---|---|---|
| `VISO_TYPE` | 1 | B1, 06/12 | R-10, visión por MAVLink |
| `VISO_DELAY_MS` | 120 | B1 (confirmado en B3) | Retardo medido |
| `VISO_VEL_M_NSE` | 0,2 | Antes de B4, 06/12 | Ruido lateral medido (B3) |
| `EK3_SRC1_POSXY` / `VELXY` / `VELZ` | 6 / 6 / 6 | B1 | Visión externa |
| `EK3_SRC1_POSZ` | 1 | Sin cambio | Barómetro [DEC A-12] |
| `EK3_SRC1_YAW` | 6 | B1 | Visión [DEC A-12, 05/12] |
| `EK3_SRC_OPTIONS` | 0 | B1 | No fusionar la velocidad del GPS |
| `LOG_DISARMED` | 0 | Puesto a 1 en B3 y B4, devuelto a 0 | — |
| `ARMING_CHECK` | **0** (todas desactivadas) | — | R-34; [PROP] 786430 |
| `FS_EKF_ACTION` | 1 (LAND) | — | [PROP] valorar 2 (ALT_HOLD) |
| `FS_GCS_ENABLE` / `FS_THR_ENABLE` | 1 / 1 | — | — |
| `RC7_OPTION` | 4 (RTL), sin interruptor | — | A-13 |
| `RC6_OPTION` | 0 | — | SWD descartado |
| `GUID_OPTIONS` | 0 | — | [PROP] valorar |
| `COMPASS_*` | Sin tocar | — | Con `YAW=6` la brújula no da el rumbo |

**[NV]** No hay un `.param` completo de la placa **posterior** a los cambios. Es la primera tarea de la Fase 5.

### 2.4 Software y archivos

| Archivo | Función |
|---|---|
| `AUD-05_v5.22_vision_externa_candidata.py` | Programa principal (~2800 líneas): FSM, control P, MAVLink, publicación de la pose. **Protegido.** No certificado para vuelo |
| `percepcion.py` | Única implementación de la percepción (D-4). **Protegido** |
| `procesar_offline.py` | Reproceso de vídeos. **Protegido** |
| `test_percepcion.py` | pytest: **117/117** (06/12) [SINT] |
| `AUD-05 … --test` | **49/49** (06/12) [SINT] |
| `calibracion_runcam.npz` | Calibración oficial D-0 (SHA `fa1d5267…`); la antigua es `calibracion_runcam_mejorandotfg.npz` |
| `herramientas/f2_*`, `c3_*` | Fase 2: cadena de imagen, grabación, calibración, pérdida de vídeo |
| `herramientas/f3_*`, `sitl_consigna_aud05.py` | Fase 3: enlace (R-38), estado, reproducción, SITL WSL, failsafes |
| `herramientas/f4_camara_virtual.py`, `f4_aud05_sitl.py`, `f4_mando_usb.py` | Fase 4: AUD-05 sin modificar contra SITL con cámara virtual, fallos en la imagen y FS-i6X por USB |
| `herramientas/f4_sitl_vision.parm`, `f4_sitl_a12_yaw6.parm` | Parámetros **solo de SITL** (en SITL: SWC arriba = LOITER y SWD = fuente GPS; **en la placa no**) |
| `herramientas/f4_retardo_video.py` | Retardo de la cadena de vídeo |
| `herramientas/f4_banco_vision.py` | Banco: visión de AUD-05 → placa real **sin órdenes**; se cierra si la placa se arma |
| `PREPARACION_PRUEBA_FINAL.md` | Lista para la sala final (creada al cerrar la Fase 4) |
| `resultados/` | **Ignorado por Git**, local: CSV, `.tlog`, `.BIN`, vídeos, calibraciones. Datos privados: **no subir** |
| Vídeos de las pruebas de la Fase 4 | Fuera del repositorio, en `C:\Users\Manuela\Desktop\PRUEBAS CON CLAUDE!` (también los `.bin` 92 y 93 de la placa) |

**Variables de entorno de AUD-05** [COD]:
- `AUD05_CONEXION` (por defecto `udpin:0.0.0.0:14550`);
- `AUD05_RUMBO_NORMAL_PARED_DEG`;
- `AUD05_CAMARA_OFFSET_X/Y/Z_M`;
- `AUD05_EKF_ORIGEN_X/Y/Z_WALL_M`;
- las confirmaciones `AUD05_HABILITAR_VUELO_AUTONOMO`, `_MAVLINK_CONFIG_VALIDADA`, `_VISION_EKF_VALIDADA`, `_MARCO_NED_VALIDADO`, `_EXTRINSECOS_CAMARA_VALIDADOS` y `_EKF_FUSION_CONFIRMADA`.

---

## 3. Fases realizadas

### Fase 0 — Inventario (cerrada)
- **Documento:** `AUDITORIA_00_INVENTARIO_ACTUALIZADO.md`.
- **Contenido:** arquitectura, riesgos R-xx y numeración oficial de fases (§10).

### Fase 1 — Estados, autorización y recuperación (cerrada, Chat 1)
- **Objetivo:** definir la FSM, la autorización (SWC/GUIDED) y la recuperación.
- **Documentos:**
  - `AUDITORIA_01_ESTADOS_AUTORIZACION_RECUPERACION.md`: §16 decisiones A-x, §18 tabla de 18 situaciones, §19 correcciones;
  - `AUDITORIA_01_REQUISITOS_RIESGOS_ACTUALIZADO.md`.
- **Código:** correcciones en AUD-05 (26/11): salida de GUIDED sin enclavar ante la intervención de la piloto, disponibilidad en cada ciclo, máscara 3527…
- **Pruebas:**
  - [OBS] banco del 30/11: interruptores, telemetría C2, vídeo C3, batería;
  - [SINT].
- **Limitaciones:** batería mal medida; deriva del barómetro (> 3 m en banco).

### Fase 2 — Visión y pérdida de ArUco (cerrada, Chat 1; `AUDITORIA_02_VISION.md`)
- **Objetivo:** medir la percepción real.
- **Resultados [OBS]:**
  - 640×480 a ~29 FPS;
  - nueva calibración D-0, con un sesgo de Z de +0,6–1,3 % (antes +4,7 %);
  - Z estable en ±1 cm hasta ~33° de giro;
  - Z peor fuera del eje (+4 % a 45°);
  - los brillos hunden la detección;
  - las pérdidas son huecos de 1–3 fotogramas.
- **Decisiones D-0 a D-5 [DEC].** **Precisión angular no validada.**

### Fase 3 — Comunicaciones, controlador y arquitectura de órdenes (cerrada 03/12, Chat 2; `AUDITORIA_03_COMUNICACIONES_CONTROL.md`)
- **Objetivo:** aplicar D-1, D-2, D-4 y D-5 y definir la interfaz MAVLink y EKF contra 4.5.7.
- **Trabajo:**
  - D-4: AUD-05 usa `percepcion.py`;
  - D-2 y D-5 en `percepcion.py`;
  - D-1: 0,5 s con orden 0 y `TIMEOUT_POSE_EXTERNA_S` 0,5;
  - R-10: `VISO_TYPE` 1 exigido;
  - A-12: altura del barómetro.
- **Pruebas y resultados:**
  - R-38 enlace [OBS]: pérdida baja, rachas de hasta 0,8 s;
  - R-06 [OBS]: desenchufar el receptor no bloquea `cap.read()` (False en 47 ms);
  - R-01, máscara 3527, en **SITL 4.5.7** (7/7) [SITL];
  - `system_status` con failsafes [SITL]: CRITICAL → AUD-05 sin disponibilidad; STANDBY en el suelo, lo que mitiga A-15.
- **Archivos:** AUD-05, `percepcion.py`, `test_percepcion.py`, `requirements.txt`, herramientas `f3_*`.
- **Limitación:** nada en vuelo ni con la placa dando órdenes. **Los umbrales de batería de 4S dejarían a AUD-05 sin control** (CRITICAL a ~10 s de armar) [SITL].

### Fase 4 — Pruebas reproducibles (cerrada 06/12, Chat 2; `AUDITORIA_04_PRUEBAS_REPRODUCIBLES.md`)
**Objetivo:** integración en SITL con fallos y banco sin hélices (fusión y deriva).

**4.1 Lazo cerrado [SITL]:**
- cámara virtual (trazado de rayos con la calibración D-0) más AUD-05 **sin modificar**;
- lleva el dron de ~120 a 80 cm y lo mantiene en ±3 cm (25–29 s en GUIDED);
- aprobados `var_vel` = 20 (`percepcion.py`) y `Kp_z` = 0,008 (AUD-05; antes 0,015);
- en SITL hizo falta el GPS simulado (SWD) para llegar al punto de enganche, porque sin ayuda horizontal el EKF deriva ~0,3–0,7 m/s;
- Gazebo descartado [DEC].

**4.2 Fallos en la imagen [SITL]:**
- D-1 y D-2 funcionan;
- **imagen congelada:** riesgo real (la lente a 34 cm de la pared). Corregido: `percepcion.py` (`iguales_max`) y AUD-05 `iguales_max=3`, aprobados. 5 fotogramas iguales = `PERDIDA_VIDEO`;
- **tras una EMERGENCIA sin visión, «velocidad 0» no detiene el dron** (deriva ~0,3 m/s, pared en ~3,7 s) → **[DEC] toma de mando inmediata**;
- divergencia esporádica de los núcleos del EKF (C2), **sin causa identificada**; no se repitió en C3.

**A-12 (guiñada), [DEC 05/12, delegada en el asistente]: `EK3_SRC1_YAW = 6`.**
- En SITL arma sin marcador y se alinea de golpe al verlo; ArduCopter compensa el salto [COD].
- La brújula de interior no es fiable [OBS].
- Ver la contradicción nº 1 de §6.

**4.3 Banco con el dron real, sin hélices y desarmado [OBS]:**

| Prueba | Resultado |
|---|---|
| A2, RC4 tras armar | Siempre 1499–1500: el problema de guiñada de 4.1c era de la cadena USB del SITL |
| A3, brújula (sala de la autora) | ±20–40° según la posición |
| A4, retardo de vídeo | Mediana 78 ms (cota superior; p10 61, p90 97) |
| B1 | Parámetros cambiados (§2.3) |
| B2 | «yaw aligned» + «is using external nav data» a ~1 s. EKF = visión en N/E y guiñada. Z 100,99 ± 0,05 cm con ~100 cm de metro. 0 falsos «congelada» |
| B3 (mesa movida) | **`VISO_DELAY_MS` 120 correcto** (innovación N sin correlación con la velocidad). Ninguna medida ignorada. **Ruido de la velocidad lateral de la visión σ 0,19 m/s** (temblor de la guiñada de solvePnP × brazo) → `VISO_VEL_M_NSE` 0,2. Pérdidas reales de vídeo breves al sacudir |
| Barómetro (registro B3) | Deriva térmica de ~2,6 m mientras la placa pasa de 21 a 32 °C; estable tras ~10 min |
| B4, 1.er intento | **No válido:** detección del 40–75 % con ~15 min de batería (emisor caliente [HIP]). Sin visión sostenida, el EKF se fue metros |
| B4, 2.º intento | Placa calentada por USB sin batería. Detección ~100 %. Deriva con el marcador tapado: **2–10 cm a 2 s, 6–26 cm a 5 s, 22–71 cm a 10 s** (dron quieto, cota inferior). Posición horizontal perdida (flags 37) a ~7 s. Reconvergencia en ~2 s. Separación inicial del EKF de 0,2–0,4 m los primeros ~10 s |

**Archivos:**
- `percepcion.py`, AUD-05 (una línea), `test_percepcion.py` (+8);
- `.gitignore`, `f3_sitl_wsl.sh`;
- herramientas `f4_*`, `AUDITORIA_04`, `PREPARACION_PRUEBA_FINAL.md`.

**Estado:** cerrada. **No hay ningún vuelo real.**

---

## 4. Separación de evidencias

| Ámbito | Qué hay |
|---|---|
| **Físico, vuelo** | **Nada** |
| **Físico, banco** | Fase 2 (cámara); C1–C3 y el enlace R-38 (Fase 3); RC4, brújula de la sala de la autora, retardo de vídeo, fusión de la visión en la placa, `VISO_DELAY_MS`, ruido de la velocidad, deriva sin marcador, deriva del barómetro, calor del emisor (Fase 4) |
| **SITL 4.5.7** | R-01 (3527), `system_status`, lazo cerrado de AUD-05, fallos en la imagen, EMERGENCIA sin visión, A-12 con `YAW=6` |
| **SITL 4.7.3 (Mission Planner)** | R-01, prueba B (Fase 1) |
| **Sintético** | `--test` 49/49, pytest 117/117 (06/12) |

---

## 5. Decisiones

### 5.1 Aprobadas [DEC]

| Id | Decisión | Dónde |
|---|---|---|
| A-7 | SWC: arriba Stabilize, centro AltHold, abajo Guided | AUDITORIA_01_ESTADOS §16 |
| A-8 | GUIDED cuenta solo si el paso se observa con el dron armado | §16 |
| A-9 | La salida de GUIDED se clasifica por el modo de destino | §16 |
| A-10 | Intervención → retira el control sin emergencia; incidencia → EMERGENCIA enclavada; fallo de transporte → reiniciar | §16 |
| A-13 | `RC7_OPTION 4` sin interruptor: no hay RTL por mando | §16 |
| A-15 | Disponibilidad «solo armado». Norma: bajar SWC a GUIDED **después** del despegue (mitigado por STANDBY en el suelo [SITL]) | §16, AUDITORIA_03 §3.9 |
| D-0 | Calibración oficial (SHA `fa1d5267…`) | AUDITORIA_02 |
| D-1 | 0,5 s de tolerancia (por tiempo) con orden 0; después, EMERGENCIA | AUDITORIA_02 / 03 |
| D-2 | Vídeo perdido: gris < 60 o diferencia > 20 | AUDITORIA_02 / 03 |
| D-3 | Reimprimir el marcador sin plastificar (**pendiente de hacer**) | AUDITORIA_02 |
| D-4 | `percepcion.py` es la única percepción | AUDITORIA_03 |
| D-5 | Z válida solo a ≤ 25° del eje en horizontal | AUDITORIA_03 |
| Fase 3 | `VISO_TYPE` 1; altura del barómetro (`POSZ` 1); pose sin inventar durante el hueco de D-1 | AUDITORIA_03 |
| Fase 4 | `var_vel` 20; `Kp_z` 0,008; `iguales_max=3`; Gazebo no; toma de mando inmediata ante EMERGENCIA o pérdida; **A-12 = `YAW` 6**; `VISO_DELAY_MS` 120; `VISO_VEL_M_NSE` 0,2 | AUDITORIA_04 |
| Fases | **El vuelo real se hace en la Fase 5** (autora, 06/12). La Fase 6 es la validación final y el dictamen | Este documento |

### 5.2 No modificar sin motivo
- FSM y tabla §18.
- 10 fotogramas de validación (`FRAMES_VALIDACION_REQ`).
- Filtros MRE ≤ 8 px, 20–250 cm y salto ≤ 40 cm.
- `Kp_z` 0,008 y máximo de 0,30 m/s.
- Máscara 3527.
- D-1 a D-5.
- `iguales_max=3`.
- Liberación del fallo de transporte solo reiniciando.

### 5.3 Abiertas: revisar con la autora antes de implementar
1. **Batería (R-37, R-53):** `BATT_VOLT_MULT` y umbrales de 3S. **Bloquea el vuelo** y la disponibilidad de AUD-05.
2. **`ARMING_CHECK`:** 0 → [PROP] 786430 (todo salvo VisOdom, que impediría armar sin marcador).
3. **`FS_EKF_ACTION`:** 1 (LAND) o [PROP] 2 (ALT_HOLD) cuando el EKF pierde la posición.
4. **`GUID_OPTIONS`** [PROP] valorar.
5. **RTL en CH7 (A-13):** dejar sin mando o retirar `RC7_OPTION`.
6. **`COMPASS_USE`** y calibración: la brújula no da el rumbo (`YAW=6`). Decidir si se deja como está.
7. **Despegue sin ayuda horizontal:** desde el suelo el marcador no se ve (aparece con la cámara a ≳ 0,6 m a 1,2 m de la pared [CALC]). En el dron real no hay GPS útil ni SWD: la piloto sube en ALT_HOLD corrigiendo a mano. Margen frente a la pared por decidir.
8. **Procedimiento ante la pérdida del marcador:** tiempo de reacción de la piloto (medirlo); EMERGENCIA → ALT_HOLD en 1–2 s.
9. **`Kp_z` con el retardo real** entre orden y movimiento (solo medible en vuelo).
10. **D-5 vertical** [PROP de la Fase 3] y norma de entrar en GUIDED con la cámara a ≈ 1,2–1,8 m.
11. **Filtro de salto de guiñada** [PROP de la Fase 3], solo si hiciera falta.
12. **Origen del EKF** (AUDITORIA_01_REQUISITOS §14): en el banco, la posición local apareció sin «Set EKF Origin» [OBS]. No comprobado en vuelo ni en GUIDED real.
13. **Referencia de altura:** ¿se reinicia al armar? [NV]; no se pudo comprobar en la fuente.
14. **Procedimiento térmico [PROP]:** placa por USB ≥ 15 min; batería poco antes de volar; ≥ 20 s de visión antes de armar.

### 5.4 Riesgos y limitaciones conocidos
- Sin visión, el dron deriva: cota inferior de 6–26 cm a 5 s en el banco, ~0,3 m/s en SITL. Sin estacionario posible sin otro sensor.
- Barómetro: deriva térmica de metros hasta estabilizarse.
- Emisor de vídeo: degradación con el calor en tierra [HIP].
- Brillos y analógico: pérdidas de detección.
- Z en los bordes; precisión angular no validada.
- Ruido de la velocidad lateral de la visión (σ 0,19 m/s).
- UDP sin acuse (rachas de 0,8 s).
- Divergencia de los núcleos del EKF (SITL, sin causa).
- `ARMING_CHECK 0`.
- AUD-05 no certificado.

---

## 6. Contradicciones y datos no verificados

| # | Asunto | Estado / propuesta |
|---|---|---|
| 1 | AUDITORIA_03 §3.6 **descarta** la guiñada de la visión desde el despegue («el EKF no tendría guiñada»); AUDITORIA_04 la **adopta** (`YAW=6`) | La Fase 4 aportó el motivo: arma y se alinea [SITL+COD], y la brújula falla [OBS]. **Propuesta:** añadir en AUDITORIA_03 §3.6 y en la fila A-12 de AUDITORIA_01_ESTADOS §16 una nota «superado por la decisión del 05/12 (AUDITORIA_04)» |
| 2 | La fila A-12 de AUDITORIA_01_ESTADOS §16 dice «guiñada pendiente» | Igual que la nº 1 |
| 3 | Inventario §10: la Fase 5 es «configuración y dossier… verificaciones en tierra», sin vuelo; la autora indica que **el vuelo es de la Fase 5** | Se aplica la indicación de la autora. **Propuesta:** nota en el §10 del inventario, con aprobación |
| 4 | `00_TRANSICION_CHAT` anterior: `Kp_z` 0,015 y «no modificar» | Superado: 0,008 aprobado en 4.1 |
| 5 | `Param_Pixhawk_2511.param` en el repositorio frente a la placa actual | Desactualizado. Guardar un `.param` nuevo en la Fase 5 |
| 6 | `README.md` | Desactualizado: las casillas no reflejan las Fases 1–4. Propuesta: actualizarlo al cerrar la Fase 5 |
| 7 | AUDITORIA_03 §3.6: «rumbo de pared con guiñada de la visión = convención, p. ej. 0» | Se usa **180** en SITL y en el banco; es coherente con el marco de la cámara virtual |
| 8 | En el banco, el SWD no se usó, pero en el SITL sí (`f4_sitl_vision.parm`) | Solo SITL; en la placa `RC6_OPTION 0` y SWD descartado |
| 9 | Reinicio de la referencia de altura al armar | [NV] |
| 10 | Causa de la degradación del vídeo | [HIP] calor del emisor; no aislada |
| 11 | La altura real del marcador en la sala final | Debe ser **1,50 m** (`ALTURA_CENTRO_ARUCO_M`). Las pruebas de banco lo pusieron a 0,93 m, compensando en `--origen` |

---

## 7. Git (verificado el 06/12/2026)
- **Rama local:** `main` (`a4756da`, merge de la PR #3 de Fase-4), sincronizada con `origin/main`.
- **Ramas:** `main`, `Fase-2`, `Fase-3`, `Fase-4`, locales y remotas. **`Fase-5` no existe.**
- **Procedimiento:** cada fase en su rama desde `main`; commit, push y PR solo cuando la autora lo pide; la autora fusiona en GitHub.
- **No** hacer merges, borrar ramas ni operaciones que puedan perder cambios.

---

## 8. Plan de inicio de la Fase 5 (propuesta, no ejecutada)
**Objetivo:** dejar la placa, el procedimiento y la instalación **listos para volar con seguridad** y hacer los **primeros vuelos reales**: manual primero, después con AUD-05. Generar la configuración de referencia y el dossier técnico.

| # | Tarea | Depende de | Prueba / evidencia | Criterio de terminado |
|---|---|---|---|---|
| 5.1 | Guardar el `.param` actual de la placa | — | Archivo `.param` | Coincide con §2.3 |
| 5.2 | Batería: `BATT_VOLT_MULT`/`AMP_PERVLT` y umbrales de 3S | 5.1 | Banco: tensión de Mission Planner frente al polímetro | Error < 0,1 V; sin failsafe a los 2 min armado en tierra **sin hélices** |
| 5.3 | Decidir `ARMING_CHECK`, `FS_EKF_ACTION`, `GUID_OPTIONS`, RTL en CH7 y `COMPASS_USE` | 5.1 | Decisión documentada | Parámetros escritos y releídos |
| 5.4 | Instalación final: marcador a 1,50 m, punto de despegue y medidas para AUD-05 | Sala disponible | Fotos (privadas) y medidas | Variables de entorno anotadas |
| 5.5 | Comprobaciones en la sala sin hélices: brújula (verificación) y `f4_banco_vision.py` | 5.4 | CSV y capturas | Detección ~100 %, Z = metro ±3 cm, EKF sano |
| 5.6 | Procedimiento de vuelo escrito: calentamiento, arranque, despegue en ALT_HOLD, entrada en GUIDED, salida y emergencias | 5.3–5.5 | Documento revisado por la autora | Aprobado |
| 5.7 | Vuelo manual en la sala (ALT_HOLD), **sin AUD-05 dando órdenes** (AUD-05 solo publicando la visión) | 5.2, 5.6 | `.BIN`, vídeo | Estacionario controlable; tiempo de reacción medido; deriva sin marcador medida |
| 5.8 | Primer vuelo con AUD-05 en GUIDED | 5.7 | `.BIN`, vídeo, registro de AUD-05 | Aproximación a 80 cm, o abortado con la toma de mando; resultados etiquetados [OBS] |
| 5.9 | Dossier y configuración de referencia | Todo | Documento | Para la Fase 6 |

**No repetir:** retardo, `VISO_DELAY_MS`, ruido de la velocidad, deriva del barómetro en el banco, D-1/D-2/congelada en SITL y R-01 en SITL.

---

## 9. Instrucciones de trabajo para el asistente
1. Lee, en este orden:
   1. este documento;
   2. el documento maestro;
   3. `AUDITORIA_04` (sobre todo 4.4);
   4. `PREPARACION_PRUEBA_FINAL.md`;
   5. `AUDITORIA_03` (resumen y §3.6, §3.9);
   6. `AUDITORIA_01_ESTADOS` §16 y §18.
   Comprueba `git status`, la rama y el último commit.
2. Contrasta cada dato con los archivos; si no coincide, avisa.
3. **No modifiques nada** sin presentar antes el diagnóstico y el plan y recibir la aprobación. AUD-05, `percepcion.py` y `procesar_offline.py` requieren aprobación **expresa**.
4. **No armes, no envíes órdenes de movimiento, no cambies de modo, no despegues ni aterrices**: lo hace la autora. Los parámetros de la placa los escribe la autora con los pasos que le des.
5. Distingue siempre [OBS], [SITL], [SINT], [CALC], [COD], [DEC], [PROP] y [HIP]. No atribuyas resultados de SITL al dron real.
6. No repitas pruebas acreditadas ni reabras decisiones sin un motivo concreto.
7. Cambios mínimos; no dupliques documentación: la Fase 5 se documenta en un `AUDITORIA_05_*.md`.
8. Datos privados (`resultados/`, `.tlog`, `.BIN`, fotos, vídeos) **nunca** al repositorio.
9. Python: `& "C:\ProgramData\Anaconda3\python.exe"`; `$env:PYTHONIOENCODING="utf-8"`.
10. Español, breve y práctico. Para las pruebas físicas: pasos completos, autocontenidos y con cronograma (la autora graba la pantalla).

---

## 10. Memoria del TFG (desde el 10/12/2026)
**Objetivo:** reescribir la memoria a partir de la primera versión, incorporando todo lo hecho que sirva al objetivo final.
- **Rigor máximo** (Grado en Ingeniería en Electrónica Industrial y Automática, UVa): nada que no esté 100 % comprobado, sin dar nada por hecho y sin exageraciones (es la crítica central de los tutores).
- Lo que esté pendiente del laboratorio se marca para que la autora lo **resalte en el Word**. Después solo habrá que añadir o cambiar según los resultados.

### 10.1 Forma de trabajar [DEC 10/12]
- **Un chat nuevo por bloque de trabajo.** Primero el índice; después, sección a sección.
- El asistente propone el texto en el chat, con la **fuente y la etiqueta** de cada dato ([OBS], [SITL], [SINT], [CALC], [COD]…). La autora lo pasa al Word ella misma, con sus imágenes y su formato. **El asistente nunca genera ni modifica el .docx.**
- **Qué se conserva:** contar lo que no funcionó o no se hizo sin darle demasiado peso (la memoria no debe quedar enrevesada), pero sin suprimir información útil.
- **No se menciona** el crecimiento del código hasta unas 6000 líneas durante la etapa con ChatGPT: decisión de la autora.
- **Entrega:** junto a la memoria, una **subcarpeta de archivos** con solo los que respaldan algo citado en la memoria (selección al final, sin enviar archivos «por enviar»).
- **Estructura:** la de la primera versión, que sigue la de TFG públicos de la UVa. Los preliminares (resumen, abstract, palabras clave) van al principio. El resumen se reescribe ya en una versión provisional y se cierra tras el laboratorio.

### 10.2 Historia del proyecto (cronología corregida por la autora)
1. **TFG predecesor de un compañero (TFG-I-3341):** intento sin gran éxito. De él viene la «plataforma heredada».
2. **Etapa con la Raspberry Pi 2:** los tutores solo le enseñaron el dron y le dieron la Raspberry Pi para ver qué conseguía. La autora desarrolló un programa con ella.
3. **Paso al procesamiento fuera del dron:** después le dieron todos los componentes y vio que otras opciones eran mejores (calidad de imagen, tiempos de respuesta). Hay que decidir el nivel de detalle con datos de la 1.ª versión.
4. **Primera versión propia de la memoria** (`memoria/TFG 1 VERSION.docx`, fechada en septiembre de 2026):
   - control fuera del dron con P + Kalman;
   - la P se eligió con una **simulación** del lazo (`verificacion_mejor_p.py`, Ilustración 5.2). **Corrección 11/12:** los ensayos de banco P/PI/PID con `.bin` (Reg3/4/5) **no son de la 1.ª versión**: no se citan en ella ni están en `TFG\10. Anexos - 1a ENTREGA`; los `.bin` tienen fecha del 16/10/2026 → son de después de la revisión (MEJORANDO TFG). **Confirmado por la autora (11/12)**: Reg3/4/5 creados el 20/10/2026;
   - el vuelo final choca en ALT_HOLD antes de llegar a GUIDED.
5. **Revisión de los tutores** (`memoria/TRAS REVISION CON LOS TUTORES.md`).
6. **MEJORANDO TFG, con Gemini Pro:** documento de ~408 págs. con pruebas y análisis, del que salió un código.
   - `antecedentes/Extracto_fiel_MEJORANDO_TFG_actualizado.docx` es un extracto de ese documento, generado después con ChatGPT.
   - La comparación de los ensayos de controladores se hizo con Gemini: `memoria/Comparación Global de Ensayos TFG Controladores Gemini.md`.
7. **ChatGPT Go** (7 chats, 06–21/11/2026; `Escritorio\CHATS CHATGPT\*.md`, ~21 MB): siguió trabajando el código salido de MEJORANDO TFG. **No están analizados**; se consultan con búsquedas concretas cuando una sección lo pida.
8. **Etapa actual con Claude** (Fases 0–5, `AUDITORIA_00`–`05`): AUD-05 de 1463 líneas, `percepcion.py`, SITL en lazo cerrado, banco y preparación del vuelo.

**Para la memoria [DEC]:** esquema breve de la evolución: TFG predecesor → Raspberry Pi → 1.ª versión → versión definitiva.

### 10.3 Fuentes
| Fuente | Dónde | Uso |
|---|---|---|
| Primera versión | `memoria/TFG 1 VERSION.docx`; PDF en `Escritorio\TRABAJO DE FIN DE GRADO 71170301K\` | Estructura y texto que se conserva |
| Revisión de los tutores | `memoria/TRAS REVISION CON LOS TUTORES.md` (correo de Jaime Duque, entregas 1–6 y comentarios del Word) | **Cada crítica debe quedar respondida** |
| Comparación P/PI/PID (Gemini) | `memoria/Comparación Global de Ensayos TFG Controladores Gemini.md`. Conclusiones: entregable 5, línea ~2006 | Ensayos de banco **posteriores a la revisión** (Reg3/4/5, octubre de 2026), no de la 1.ª versión |
| Material de después de la revisión (MEJORANDO TFG, octubre de 2026), **no de la 1.ª entrega** | `Escritorio\TRABAJO DE FIN DE GRADO 71170301K\10. Anexos\` (84 archivos) | `Reg3/4/5_*` (`.bin`, `.txt`, `.png`), `Comparativa_LazoCerrado_P_PI_PID.py`/`.png`, `verificacion_sistematica.py`, `simulacion_sitl_avanzada*.py`, `tfg_dron_final*.py`, vídeos de FASE 2 y 3 |
| Anexos de la 1.ª entrega (lo que se entregó) | `Desktop\TFG\10. Anexos - 1a ENTREGA\` (19 archivos: `tfg_dron_final.py`, `vision_pnp.py`, `primero.py`, `segundo.py`, registros dry-run y vuelo, `Grabacion_DryRun.mp4`, `Grabacion_Pruebafinal.mp4`, Excel del análisis dry-run y del cronograma) | Qué se entregó realmente. Sin evidencia de los 2–5 FPS de la Raspberry Pi |
| Vídeos de después de la revisión | Misma carpeta: `Controlador P .mp4`, `Grabación CON FALLO 2026-10-04…`, `Grabación SIN FALLO 2026-10-05…` | Verlos con la autora antes de citarlos |
| MEJORANDO TFG (~408 págs.) | Fuera del repositorio; resumen en `antecedentes/` y en el documento maestro §7 ter | Pedir a la autora la parte concreta que haga falta |
| Etapa actual | `AUDITORIA_00`–`05`, código, pruebas, `resultados/` (privado), vídeos en `PRUEBAS CON CLAUDE!` | Fuente principal de resultados |
| TFG predecesor (TFG-I-3341, Álex Diez Pajón, marzo 2025; tutor J. Duque Domingo) | `Desktop\TFG\TFG-I-3341.pdf` (texto extraíble con `pdftotext` de Git Bash; no hay Python en Windows) | Sección 1.2. Citar sus límites con las palabras de su autor (§4.4, §4.5, §5.2, cap. 7) |
| Comparación de leyes en el SITL (10/12) | `AUDITORIA_05` §5.10 (tablas vídeo → CSV → `.BIN`, resultados, conclusiones y límites); `herramientas/f5_leyes_control.py` (leyes, modelo, ajuste y análisis); CSV `resultados/fase5/leyes_*.csv`; vídeos «Fase 5 - 5.10 - …» | Sección 7.3. Todo [SITL] o [CALC]: no atribuir al dron real |

**Cautela clave de los ensayos P/PI/PID de banco (posteriores a la 1.ª versión, octubre de 2026)** (comparación de Gemini, entregable 5). **Verificado el 11/12 [OBS]** en los 5 `.bin` de `10. Anexos` (Reg3 P/PI/PID, Reg4 A0, Reg5 A90 CORREGIDO), con `pymavlink` de WSL Ubuntu-24.04 (`~/venvs/sitl03`): `FLTMODE6` = 5, «Mode change to LOITER failed: requires position» en todos y único modo registrado 0 (STABILIZE). El resto de la lista sigue sin verificar:
- En los 5 ensayos la Pixhawk estuvo **siempre en STABILIZE**. El cambio de modo apuntaba a LOITER (`FLTMODE6` = 5) y se rechazó por falta de GPS. Por tanto, **la placa ignoró las órdenes de Python**: los ensayos **no comparan el comportamiento de P, PI y PID en lazo cerrado**.
- Sí muestran:
  - los subsistemas en banco;
  - las vibraciones (< 0,11 m/s²);
  - el orden de los motores debido a la inclinación propia del dron y a los integradores internos de la placa;
  - los fallos de implementación: al PI le falta Δt y se satura (*windup*); el «PID» es en realidad un PD unas 30 veces más débil;
  - la vulnerabilidad `else: pass`: retiene distancias falsas de hasta 1177 cm.
- Los comentarios 1 y 2 del Word de la autora tratan esto:
  - `FLTMODE6` ya está corregido: 4 = GUIDED, [OBS] en la Fase 5;
  - repetir el PID ya no tiene sentido sin cerrar el lazo.
- **Respuesta a esta crítica (10/12):** la comparación en lazo cerrado se ha hecho en el SITL con la arquitectura definitiva (AUDITORIA_05 §5.10). Las cuatro leyes se ajustaron con un criterio común sobre un modelo identificado del SITL y se volaron dos veces cada una, más el bloque con viento y el realista.
  - Transitorio igual en todas (saturación a 0,30 m/s).
  - Error estacionario nulo con la P, también con viento: la planta es integradora y los lazos internos compensan las perturbaciones; la I no aporta nada.
  - La D aumenta 1,6–2,5 veces la variación de la orden sin mejorar la posición.
  - Límites: es simulación (cámara renderizada, modelo genérico, LOITER para colocarse en el bloque 1, resolución de 1,1 cm, viento de solo 1 m/s).

### 10.4 Índice (v2, 10/12, actualizado tras 5.10) — base de trabajo [DEC 10/12]
No se vuelve a presentar entero. Se ajusta solo cuando, al trabajar una sección, haga falta: se propone el cambio y la autora lo aprueba.
**Leyenda:**
- ✅ demostrado (entre corchetes, de dónde sale el dato);
- 🟨 PENDIENTE (resaltar en el Word);
- ➕ nuevo;
- ✏ de la 1.ª versión, corregir;
- ✂ de la 1.ª versión, resumir.

**Preliminares:**
- Agradecimientos.
- Resumen / Palabras clave / Abstract / Keywords ✏. Versión provisional ya: validación parcial, sin afirmar vuelo autónomo. 🟨 Cerrar tras el laboratorio.
- Índices.

**1. Introducción**
- 1.1 Contexto y motivación ✏
- 1.2 Antecedentes: TFG predecesor (TFG-I-3341) y plataforma heredada ✏
- 1.3 Evolución del proyecto ➕: esquema breve (predecesor → Raspberry Pi → 1.ª versión → definitiva) y por qué cambió cada cosa.
- 1.4 Objetivos ✏, con un criterio comprobable cada uno.
- 1.5 Metodología (validación por niveles: offline → simulación → banco → vuelo; etiquetas de evidencia) y estructura de la memoria ➕

**2. Fundamentos teóricos**
- 2.1 Multirrotor ✂
- 2.2 Localización en interiores sin GPS y elección del ArUco ✂
- 2.3 Visión: cámara, calibración, PnP, reproyección ✏
- 2.4 Kalman ✏, sin «zero lag», «latencia nula» ni «neutraliza».
- 2.5 ArduPilot: EKF3 y fuentes externas ➕
- 2.6 MAVLink y DroneKit ✂

**3. Planteamiento del sistema: qué tenemos y qué vamos a hacer** ➕
- 3.1 Escenario y tarea; papel de la piloto y del PC.
- 3.2 Flujo de la información, con esquema y retardos medidos ✅ (Fase 4). 🟨 Retardo total de la visión en la placa: se mide en 5.5 (§5.11).
- 3.3 Control en cascada de la Pixhawk: lazo interno (velocidad angular → ángulo) y externos (velocidad → posición, altura), con los parámetros reales ✅ [`.param`].
- 3.4 Dónde entra el PC: lazo externo P de distancia y pose visual al EKF.
- 3.5 Qué controla cada eje.
- 3.6 Modos y reparto de autoridad (SWC/SWD).

**4. Arquitectura hardware y comunicaciones**
- 4.1 Plataforma heredada y componentes ✏
- 4.2 De la Raspberry Pi al procesamiento fuera del dron ✂. Breve, con los datos de la 1.ª versión.
- 4.3 Telemetría: 433 MHz → WiFi (ESP8266) ✏, más las medidas de la Fase 3 ✅.
- 4.4 Vídeo FPV ✏, más el retardo medido ✅.
- 4.5 Montaje y medidas ✅

**5. Percepción visual (`percepcion.py`)**
- 5.1 Calibración ✅
- 5.2 Detección y pose ✏
- 5.3 Validación de medidas ➕: reproyección, rango, salto, ángulo, vídeo perdido, imagen congelada.
- 5.4 Kalman ✏
- 5.5 Evaluación offline ✅ [Fase 2]
- 5.6 Limitaciones

**6. Control y seguridad (AUD-05)**
- 6.1 Estructura del programa (sin historia de líneas)
- 6.2 Máquina de estados ➕
- 6.3 Pose al EKF
- 6.4 Ley de control P y saturación
- 6.5 Condiciones de actuación y cierre seguro ✅
- 6.6 Configuración de la placa y failsafes ✅
- 6.7 Pruebas automatizadas ✅ [SINT]

**7. Validación experimental y resultados**
- 7.1 Plan de pruebas y criterios [renombrado 11/12: los niveles de evidencia se definen en 1.5, Tabla 1.2]: material, montaje y criterio de éxito de cada ensayo.
- 7.2 1.ª versión, revisión y diagnóstico ✏ [índice actualizado 11/12]: **muy resumido** (lo que no sirvió ya se cuenta en 1.3; no hacer pesado el documento). La 1.ª versión (simulación P/PI/PID, ensayo en banco sin hélices o *dry-run*, vuelo con choque en ALT_HOLD) y los ensayos de banco de octubre de 2026 (LOITER/STABILIZE). Tabla breve «problema → causa → cambio → dónde se verifica». El detalle se revisa al llegar a esta sección.
- 7.3 Comparación de leyes de control P/PI/PD/PID ✏:
  - ensayos de banco **tras la revisión** (octubre de 2026): por qué no comparan las leyes (lazo no cerrado, §10.3), en una o dos frases;
  - por qué la P sobre una planta integradora: argumento teórico;
  - modelo identificado del SITL (retardo + 1.er orden, d + τ ≈ 0,65 s) y ajuste con criterio común ✅ [CALC];
  - comparación en el SITL en lazo cerrado: 8 vuelos, 4 con viento y 2 realistas ✅ [SITL] (AUDITORIA_05 §5.10);
  - elección de la P y límites del ensayo;
  - 🟨 contraste con el retardo real medido en el laboratorio (§5.11).
- 7.4 Offline ✅
- 7.5 Comunicaciones ✅
- 7.6 SITL en lazo cerrado ✅
- 7.7 Inyección de fallos ✅
- 7.8 Banco con el dron real ✅
- 7.9 Puesta a punto (Fase 5) ✅, incluido lo aprendido en el SITL de 5.10 que afecta al vuelo:
  - ruido de la velocidad visual y `VISO_VEL_M_NSE` 🟨 (decisión tras 5.5/5.7);
  - campo de visión vertical y reglas de entrada en GUIDED [SITL].
- 7.10 🟨 Laboratorio (5.5, 5.7a, 5.7, 5.8)
- 7.11 Qué está demostrado y qué no ➕

**8. Presupuesto y planificación** ✏ (Gantt con todas las etapas)

**9. Conclusiones y trabajo futuro** 🟨 (tabla de cumplimiento por objetivo)

**Referencias. Anexos:**
- catálogo de los archivos entregados;
- parámetros de la placa;
- procedimientos de prueba;
- reproducción del SITL;
- código.

### 10.5 Pendiente
- Siguiente bloque: **sección 1 (Introducción)**, en la rama `Seccion1-Mem` (desde `seleccion_controlador`). La autora pasa en cada momento la parte que quiere trabajar.
- `memoria/TFG 1 VERSION.docx` es la versión entregada: la autora no la modifica; el texto nuevo se redacta aparte.
- Decidir con la autora cuánto detalle de 5.10 va en el cuerpo (7.3) y cuánto en anexos: tablas completas, intentos descartados, modelo.
- Laboratorio (🟨): 5.5 (incluye §5.11), 5.7a, 5.7 y 5.8; después, cerrar el resumen, 7.10, 7.11 y 9.
- ~~Añadir `memoria/` a `.gitignore`~~: hecho el 10/12 (contiene fotos y la revisión de los tutores; repositorio privado, pero se mantiene la regla de no subir fotos).
- Normativa o plantilla de la EII, si existe.

### 10.6 Registro de la redacción (decisiones y correcciones por sección)
Lo acordado con la autora en cada sección. El texto definitivo está en su Word; aquí queda el porqué, para los chats siguientes.

**Convenciones de la memoria [DEC 11/12]:**
- Nombre del grado: «Grado en Ingeniería **en** Electrónica Industrial y Automática».
- El título registrado no se cambia (los tutores dijeron que se deje tal cual en la 2.ª convocatoria). La distancia con «y estable» se resuelve en el resumen y en 1.4.
- Figuras: «Ilustración X.Y»; pies cortos, de **una línea** (van al índice de ilustraciones). La fuente va en una línea aparte con estilo normal, fuera del pie. Toda imagen ajena lleva fuente; las propias, «Elaboración propia» si se quiere uniformidad. Evitar imágenes de blogs o ResearchGate (derechos); Wikimedia Commons con licencia y autor sí.
- **Sin notas al pie**: las aclaraciones van en el texto o en la sección donde hacen falta.
- Ecuaciones numeradas (1.1, 1.2…); los cálculos de ejemplo van en línea centrada sin número.
- «Giroscopio» (no «giróscopo»), igual en toda la memoria.
- Bibliografía al final de la memoria (no por capítulos).

**Resumen / Abstract (provisional, 11/12):** 2 párrafos, cabe en ~1 página. Parte de la frase de la 1.ª versión, corregida: «lazo exterior fuera del dron», «realice de forma autónoma una maniobra», «validación por niveles». Sin cifras. Se quitan «latencia nula», «demuestran la viabilidad», «severas limitaciones», «rediseño profundo» y el Kalman contra vibraciones. Última frase: lo validado son subsistemas e integración, «pero todavía no el vuelo autónomo» 🟨 → tras el laboratorio se **sustituye** esa frase (no se añade un párrafo).

**Introducción del capítulo 1 (11/12):** se mantiene la motivación personal. Disciplinas: robótica, visión artificial, simulación de sistemas y control automático (todas con asignatura cursada; la robótica aérea no se cursó). La última frase anuncia 1.1–1.5 y que cada objetivo tendrá un criterio comprobable.

**1.1 Contexto y motivación (11/12).** Correcciones a la 1.ª versión:
- GPS: **trilateración**, no triangulación; se explican en el texto los 4 satélites y el multitrayecto (la señal rebotada recorre más camino, la distancia se sobrestima). Ilustración 1.1 (trilateración, puntos A/B).
- Sin GPS se pierde **mantener la posición**, no la estabilización de actitud (TFG-I-3341 §4.4).
- Deriva: lo que crece con t² es el error del **sesgo**, ec. 1.2 *e* = ½·*b*·*t*² (sale de la 1.1 con *a* = *b* constante desde el reposo). Ejemplo [CALC]: 0,1° de error de inclinación → *b* = 9,81·sin 0,1° ≈ 0,017 m/s² → *e*(10 s) ≈ 0,85 m. No se atribuye como causa de lo medido en banco.
- Dato propio [OBS]: deriva del EKF en banco, dron quieto y marcador tapado, 22–71 cm a 10 s (AUDITORIA_04, B4 2.º intento). **La sección 7.8 debe recogerlo** (cota inferior del vuelo).
- Perturbaciones aerodinámicas en tono sobrio, remitiendo al ensayo de la 1.ª versión (**la sección 7.2 debe recogerlo**).
- Cierre: la visión con ArUco, con sus límites; el trabajo «estudia si…» (pregunta, no logro). **La sección 2.2 debe comparar flujo óptico y SLAM visual** (se remite a ella).
- Eje Z: en 1.1 es la vertical; en la cámara (cap. 5) es la profundidad → **avisarlo en el capítulo 5**.
- Pendiente: referencias de GPS e inercial (propuestas: Kaplan y Hegarty; Groves; comprobar acceso) y de efecto suelo/pared.

**1.2 Punto de partida: el TFG predecesor (11/12).** Comprobado contra el PDF del TFG-I-3341:
- Kit HAWK'S WORK F450: chasis, motores, ESC, Pixhawk 2.4.8 con GPS M8N, emisora RC, batería LiPo, módulo de potencia y zumbador. Comprados aparte: FPV (RunCam Nano 2 + TBS Unify Pro 5,8 GHz), telemetría Holybro SiK y adaptador XT60-JST (§3.1). El PDF no dice «DJI»: escribir «chasis F450».
- Software: Python + MAVLink/DroneKit con interfaz, probado en SITL; con el dron real solo conexión, armado, desarmado y cambio de modo, **sin despegar** (§5.2). Programa OpenCV + YOLOv8 (personas → BRAKE) (§5.3).
- Límites, según su autor: sin licencia, pruebas en interior; sin GPS no se activan Guided/Loiter/PosHold/Auto (§5.2); en STABILIZE no mantiene la posición, «no implica un mal funcionamiento» (§4.4); la cámara **no se montó** por falta de soporte (§4.5); faltaron vuelos reales; propone una Raspberry Pi a bordo (cap. 7).
- ❌ Corregido de la 1.ª versión: «el chasis carecía de aislamiento/amortiguación» → la Pixhawk iba sobre su soporte amortiguador (§4.2); lo que faltaba era el soporte de la cámara, que hizo la autora (va en 4.5). Se quitan «severas», «rediseño profundo» y el párrafo de vibraciones.
- «Acercar el dron a ventanas para tener GPS»: **no está en el PDF**; se lo indicó el tutor a la autora → citar como comunicación personal.
- Jaime Duque fue tutor también del TFG-I-3341: tono factual con el trabajo anterior; sin valoraciones de la autora sobre él.
- Según la autora, el planteamiento de los tutores para ambos TFG era el **vuelo estable en interior**; el TFG-I-3341 acabó con otro título y sus objetivos escritos (§1.3) no lo recogen (componentes, montaje, vídeo, control desde el ordenador, procesado de vídeo, respuestas automáticas; §5.2 atribuye el interior a la falta de licencia). En la memoria: no atribuir ese objetivo al TFG-I-3341; si se menciona, como «línea propuesta por los tutores» (comunicación personal). En 1.2 no se menciona la licencia: solo «sus pruebas con el dron real se hicieron en interior».
- Ilustración 1.2: foto propia del dron recibido, vista superior, recortada («Plataforma heredada del TFG-I-3341»). Se ve la telemetría «433 MHz 100 mW» y **sin cámara montada** (coincide con §4.5 del TFG-I-3341).
- **Contraste para 1.3 o 7.11:** el TFG-I-3341 da por hecho que GUIDED es imposible sin GPS; en este trabajo la placa **acepta GUIDED armada sin GPS**, con la visión como fuente de posición del EKF (`EK3_SRC1_POSXY` = 6) [OBS, AUDITORIA_05 §5.4c, banco, sin hélices].

**1.3 Evolución del proyecto (11/12, 2.ª propuesta):** se mantiene (responde a la crítica de la línea 15: cerrar el método científico), en prosa y sin enumeraciones con punto y coma. Tres bloques con cabecera en negrita: Raspberry Pi (mar–abr 2026) → 1.ª versión (may–ago 2026, entrega 4/9) → «Revisión y versión definitiva» (sep–dic 2026, a confirmar). MEJORANDO TFG, los chats de ChatGPT y la etapa con Claude van dentro de «versión definitiva», sin apartados propios. Se nombra a los tutores («La revisión de esta primera versión por los tutores puso de manifiesto…»), sin pasiva. El hallazgo de LOITER salió en MEJORANDO TFG (Gemini), no en las auditorías; el texto dice «a raíz de la revisión se volvieron a analizar los ensayos», sin atribuirlo a una etapa. «Se *ensayaron* P/PI/PID… no llegaron a cerrar el lazo» (verificado en los `.bin`). Sin la cifra de 2–5 FPS («no procesaba suficientes fotogramas por segundo»): no hay evidencia en los anexos. **Corrección (11/12):** en la 1.ª versión, la P se justificó con una simulación (no con ensayos de banco); los ensayos de banco P/PI/PID (Reg3) y los de P (Reg4/5) son de **después** de la revisión y fueron los que revelaron LOITER/STABILIZE. No hay `.bin` del vuelo de la 1.ª versión: no se afirma qué `FLTMODE6` tenía entonces. Ubuntu/WSL no va en 1.3: va en 7.6 y en el anexo «Reproducción del SITL». Ilustración 1.3 = esquema de 4 bloques, hecho por la autora. Pendiente de la autora: confirmar sep–dic; si declara el uso de IA (Gemini, ChatGPT, Claude) y dónde (1.3 o 1.5).

**1.4 Objetivos (11/12):** responde a las líneas 7 y 11 del correo. Objetivo general: aproximarse de forma autónoma al ArUco y mantenerse a 80 cm, en interior sin GPS; «vuelo estable» del título se entiende así; la actitud y la altura las mantienen los lazos internos de la Pixhawk, y el sistema aporta la referencia de posición y gobierna la distancia. Objetivos redactados como objetivos (la historia va en 1.3). Tabla 1.1 «Objetivos específicos y criterios de cumplimiento» (O1 plataforma; O2 procesamiento fuera del dron y comunicaciones; O3 percepción; O4 integración con el EKF; O5 control y seguridad; O6 validación en vuelo 🟨), con criterio y sección. **O1–O5 sin cifras** (fijarlas ahora, con los resultados conocidos, sería ajustar el listón; los valores van en los resultados). **O6 = 80 ± 10 cm en un tramo GUIDED de hasta 20 s** (AUDITORIA_05 §5.0 l. 71; PREPARACION l. 291, 305); el «aborto limpio» cuenta como prueba terminada, **no** como objetivo cumplido. Fuera: «sin retardo», «garantizando», «exhaustivo», Kalman «unidimensional» (es cinemático, `FiltroKalmanCinematico`). El capítulo 9 evalúa cada O de la Tabla 1.1.

**1.5 Metodología y estructura (11/12):** responde a la línea 15 (método científico) y a la regla de no mezclar simulación y realidad. Tabla 1.2 «Niveles de validación» (offline → pruebas con datos sintéticos → SITL → banco con el dron real sin hélices → laboratorio 🟨), con «qué permite comprobar» y «qué no puede demostrar». **Las etiquetas internas ([OBS], [SITL]…) no van en la memoria**: en las tablas de resultados del cap. 7, columna «Nivel»; en el texto, «en simulación», «en banco». En la fila del SITL no se dice cómo se simula la visión (comprobarlo en 7.6). Estructura: capítulos 2–9 según el índice, Capítulo 10 Referencias (estilo IEEE, como en la 1.ª versión) y anexos. **El repositorio se entrega en formato digital** (confirmado por la autora). **Uso de IA: se decide al final**, al revisar formato. Índice: 7.1 renombrado a «Plan de pruebas y criterios», porque los niveles ya se definen en 1.5.

**Abiertas:**
- Confirmar la ley P: AUDITORIA_05 §5.10 la deja como «DEC propuesta, a confirmar por la autora» (afecta a 7.3; el resumen ya no depende de ello).
- Fotos del dron: una del estado inicial en 1.2 y la del montaje final en 4.5.
- **Declarar o no el uso de IA** (Gemini, ChatGPT, Claude) y dónde (1.3 o 1.5): lo decide la autora **al final, al revisar formato y tabulaciones**. Comprobar si la EII tiene norma.
- Confirmar las fechas de «Revisión y versión definitiva» en 1.3 (propuesto: septiembre–diciembre de 2026).
- Índice §10.4, 7.2 y 7.3: **actualizado [DEC 11/12]**. Criterio de la autora: lo que no sirvió, muy resumido; el documento no debe hacerse pesado. Detalle a revisar al llegar a esas secciones.

---

## Anexo — Prompt para el Chat 3
```
Hola. Continúo el desarrollo de mi TFG: un dron F450 con Pixhawk 2.4.8 (ArduCopter 4.5.7) que, en interior, se aproxima a una pared con un marcador ArUco y se detiene a 80 cm. La visión se procesa en un PC (OpenCV, percepcion.py + AUD-05_v5.22_vision_externa_candidata.py), que publica la pose al EKF de la Pixhawk (VISO_TYPE=1, EK3_SRC1 POSXY/VELXY/VELZ=6, POSZ=1 barómetro, YAW=6 visión) y envía consignas de velocidad en GUIDED por MAVLink sobre WiFi (ESP8266, UDP 14550). La piloto (yo) despega, aterriza y retoma el control con el interruptor SWC (arriba STABILIZE, centro ALT_HOLD, abajo GUIDED). El repositorio es la carpeta abierta en VS Code.

Estado: Fases 0 a 4 cerradas y fusionadas en main (Fase 4: SITL en lazo cerrado, inyección de fallos y banco con el dron real sin hélices). NO hay ningún vuelo real todavía. Empieza la FASE 5: configuración de la placa, preparación de la instalación final, procedimiento y primeros vuelos reales (manual y después con AUD-05), con su dossier técnico. La Fase 6 será la validación final y el dictamen de riesgos.

Antes de hacer nada:
1. Lee, en este orden: 00_TRANSICION_CHAT.md (contexto completo, decisiones, abiertas, contradicciones y plan propuesto de la Fase 5), 00_DOCUMENTO_MAESTRO_TFG_DRON_NUEVO.md, AUDITORIA_04_PRUEBAS_REPRODUCIBLES.md (sobre todo 4.4 y la sesión B de 4.3), PREPARACION_PRUEBA_FINAL.md, AUDITORIA_03_COMUNICACIONES_CONTROL.md (resumen, §3.6 y §3.9) y AUDITORIA_01_ESTADOS_AUTORIZACION_RECUPERACION.md (§16 y §18). Revisa las partes de AUD-05 que afecten a lo que propongas.
2. Usa 00_TRANSICION_CHAT.md como contexto inicial, NO como sustituto de la verificación: contrasta cada dato con los archivos y señala las discrepancias (mandan los archivos).
3. Comprueba Git: rama activa, último commit, ramas locales y remotas y cambios sin confirmar. La Fase 5 se desarrolla en una rama Fase-5 creada desde main (pregúntame antes de crearla).
4. Preséntame un DIAGNÓSTICO breve (estado verificado, discrepancias, dudas) y un PLAN DE TRABAJO de la Fase 5 por pasos: qué decisiones necesitas de mí (batería, ARMING_CHECK, FS_EKF_ACTION, GUID_OPTIONS, RTL en CH7, COMPASS_USE, despegue sin ayuda horizontal, margen frente a la pared, procedimiento ante la pérdida del marcador), qué archivos o parámetros tocarías, qué pruebas haría yo y con qué criterio se da cada tarea por terminada.

Reglas:
- No modifiques, crees ni borres ningún archivo, ni hagas commits, hasta que apruebe el plan.
- AUD-05_v5.22_vision_externa_candidata.py, percepcion.py y procesar_offline.py solo se tocan con mi aprobación expresa.
- No transmitas consignas de movimiento, no armes, no cambies de modo ni ejecutes despegues o aterrizajes (ni siquiera en SITL salvo que yo lo autorice); eso lo hago yo. Los parámetros de la placa los escribo yo siguiendo tus pasos.
- No inventes resultados; distingue observado (hardware), SITL, sintético, calculado, propuesto e hipótesis. No atribuyas al dron real resultados de SITL.
- No repitas pruebas o auditorías ya hechas ni reabras decisiones aprobadas (D-0 a D-5, A-7 a A-15, A-12 = guiñada de la visión, Kp_z 0,008, iguales_max=3, VISO_DELAY_MS 120, VISO_VEL_M_NSE 0,2) sin un motivo concreto.
- Cambios mínimos, sin arquitecturas ni capas nuevas innecesarias; no dupliques documentación (la Fase 5 va en AUDITORIA_05_*.md).
- No subas datos privados (resultados/, .tlog, .BIN, fotos, vídeos) al repositorio.
- Commits y push solo cuando yo lo pida; nada de merges ni de borrar ramas.
- Para cada prueba física dame instrucciones completas, autocontenidas y con cronograma exacto (grabo la pantalla).
- Respuestas en español, breves y prácticas. Explícame las decisiones técnicas con claridad.

Evidencias que debe dejar cada tarea: archivo .param tras cada cambio, CSV/.BIN/vídeo identificados por fecha y nombre (guardados fuera del repositorio), y una entrada en AUDITORIA_05 con la etiqueta de procedencia, el resultado y la conclusión.
```

## Anexo — Prompt para el chat de la memoria (10/12/2026)
```
Hola. Continúo mi TFG (Grado en Ingeniería en Electrónica Industrial y Automática, UVa): dron F450 + Pixhawk 2.4.8 (ArduCopter 4.5.7) que, en interior, se aproxima a un marcador ArUco y se detiene a 80 cm, con la visión procesada en un PC (percepcion.py + AUD-05) que publica la pose al EKF y manda consignas de velocidad en GUIDED. El repositorio es la carpeta abierta en VS Code.

En este chat trabajamos la MEMORIA del TFG, no el código ni los vuelos.

Antes de nada:
1. Lee 00_TRANSICION_CHAT.md: las dos actualizaciones del 10/12 al principio y la §10 completa (forma de trabajar, cronología, fuentes, cautelas de los ensayos P/PI/PID de la 1.ª versión e índice v2). Contrasta con los archivos; si algo no coincide, mandan los archivos y me avisas.
2. Para la comparación de leyes de control, la fuente es AUDITORIA_05_CONFIGURACION_VUELO.md §5.10 (resultados del bloque 1, del bloque B con viento, del bloque 2 realista y el cierre). Léela cuando llegues a esa sección, no antes.
3. Ten a mano memoria/TFG 1 VERSION.docx (la versión entregada; puedes extraer el texto con Python, no lo modifiques) y memoria/TRAS REVISION CON LOS TUTORES.md. Lee de ellos solo lo que pida la parte que estemos trabajando.
4. El índice de la §10.4 es la base de trabajo: no lo vuelvas a presentar. Si al trabajar una parte crees que hay que cambiarlo, propónmelo.
5. Empezamos por la sección 1 (Introducción). Yo te iré pasando cada parte que quiero trabajar; para cada una, dime qué críticas de los tutores le afectan y propón el texto.
6. Git: los cambios pendientes de 00_TRANSICION_CHAT.md se suben en una rama nueva, Seccion1-Mem, creada desde seleccion_controlador. Créala cuando te lo pida.

Reglas:
- Rigor máximo: nada que no esté 100 % comprobado; cada dato con su fuente y su etiqueta ([OBS], [SITL], [SINT], [CALC], [COD], [DEC], [PROP], [HIP]). No atribuyas al dron real resultados de SITL ni de banco. Sin exageraciones («zero lag», «latencia nula», «demuestra la viabilidad»…). Señala también los límites de cada resultado: es un trabajo crítico.
- Lo pendiente del laboratorio márcalo 🟨 para que yo lo resalte en el Word.
- Me propones el texto en el chat; yo lo paso al Word. NUNCA generes ni modifiques el .docx.
- Trabajamos sección a sección. Si necesitas algo de MEJORANDO TFG, de los chats de ChatGPT (Escritorio\CHATS CHATGPT) o de 10. Anexos, búscalo de forma concreta o pídemelo; no leas documentos enteros sin necesidad.
- Cuenta lo que no funcionó sin darle demasiado peso, pero sin suprimir información útil. No menciones la etapa del código de ~6000 líneas.
- No modifiques archivos del repositorio salvo 00_TRANSICION_CHAT.md §10 (estado de la memoria), y solo con mi aprobación. Commits y push solo cuando yo lo pida.
- Español, claro y breve. Explícame las decisiones.
```
