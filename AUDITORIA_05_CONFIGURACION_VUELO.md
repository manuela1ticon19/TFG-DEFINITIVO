# Fase 5 — Configuración de la placa, instalación final y primeros vuelos

**Rama:** `Fase-5` (desde `main`, `a4756da`). **Inicio:** 06/12/2026.
**Objetivo:** dejar la placa, la instalación y el procedimiento listos para volar con seguridad; hacer los primeros vuelos reales (manual y después con AUD-05 en GUIDED); dejar la configuración de referencia y el dossier para la Fase 6.

**Etiquetas:** [OBS] hardware real · [SITL] simulación · [SINT] sintética · [CALC] calculado · [COD] código, fuente o `.param` · [DEC] decisión de la autora · [PROP] propuesta · [HIP] hipótesis · [NV] no verificado.

**Evidencias:** cada tarea deja su `.param` (si cambia la placa), sus CSV, `.BIN` y vídeos con fecha y nombre, guardados **fuera del repositorio** (`resultados/fase5/` o `PRUEBAS CON CLAUDE!`), y una entrada en este documento con procedencia, resultado y conclusión.

---

## 5.0 Diagnóstico de partida y decisiones (06/12/2026)

### Discrepancias encontradas al verificar los archivos
| # | Asunto | Detalle | Tratamiento |
|---|---|---|---|
| 1 | Visibilidad del marcador desde el suelo | AUDITORIA_03 §3.6 [CALC]: a 1,20 m de la pared el marcador no se ve desde el suelo (hace falta la cámara a ≥ 0,61 m). AUDITORIA_04 §4.4 (aclaración 2) y PREPARACION §5.4 piden arrancar AUD-05 «posado viendo el marcador» ≥ 20 s antes de armar. Incompatibles con el despegue a 1,20 m | Se resuelve con D7 (despegue más lejos) y se comprueba en 5.5 |
| 2 | `EK3_IMU_MASK = 1` en la placa [COD, `.param` 25/11 y 04/12] | La placa usa un solo núcleo del EKF. La divergencia de núcleos de C2 (SITL, dos núcleos) no puede darse en la placa con esta configuración | Riesgo abierto → no aplicable a la placa |
| 3 | `RTL_ALT = 1500` (15 m) con `FS_THR_ENABLE 1`, `FS_GCS_ENABLE 1` y `RC7_OPTION 4` (todos RTL) [COD] | Sin «home», el RTL fallaría y pasaría a LAND [HIP, como en el SITL]; si la placa tuviera posición y «home», subiría a 15 m en interior | Se elimina el RTL (D5) |
| 4 | PREPARACION §4.1 pide anotar el rumbo para verificar la brújula | Con `EK3_SRC1_YAW = 6` el rumbo del HUD ya no viene de la brújula (B1: 0°) | Verificación opcional solo con el campo magnético (5.5) |
| 5 | Comentario de AUD-05 (líneas 708–711) sobre la guiñada «pendiente» | Desfasado; archivo protegido | No se toca |
| 6 | Contradicciones 1–3, 5 y 6 de `00_TRANSICION_CHAT.md` §6 | Confirmadas | Notas de una línea en 5.9 |

### Decisiones [DEC 06/12/2026, la autora aprueba las recomendaciones del asistente]
| Id | Decisión | Motivo |
|---|---|---|
| D1 | Batería: calibrar `BATT_VOLT_MULT` con polímetro; `BATT_ARM_VOLT` 11,4, `BATT_LOW_VOLT` 10,8, `BATT_CRT_VOLT` 10,5; `BATT_FS_LOW_ACT` 0 (aviso), `BATT_FS_CRT_ACT` 1 (LAND) | R-37/R-53. Con batería baja la placa pasa a CRITICAL y AUD-05 retira el control (AUDITORIA_03 §3.9); la piloto aterriza. En crítica aterriza sola |
| D2 | `ARMING_CHECK` 0 → **1** (todas) si el marcador se ve antes de armar (D7); si no, 786430. Cada aviso de prearmado se corrige en su causa | R-34. Con todas, tampoco arma sin visión |
| D3 | `FS_EKF_ACTION` = **1** (LAND), sin cambio | Con 2 (ALT_HOLD), AUD-05 clasificaría el cambio como intervención de la piloto (A-9) con causa falsa. Solo actúa en GUIDED; la piloto lo anula con el SWC |
| D4 | `GUID_OPTIONS` = 0 (sin cambio); `GUID_TIMEOUT` 3 → **1 s** | Bit 0 apagado: no se arma en GUIDED (refuerza A-15). Con el enlace cortado y 0,30 m/s, el avance con la orden vieja baja de 0,9 m a 0,3 m. Rachas del enlace medidas ≤ 0,8 s (AUDITORIA_03 §3.7) |
| D5 | Sin RTL: `RC7_OPTION` 0, `FS_THR_ENABLE` 3 (LAND), `FS_GCS_ENABLE` 5 (LAND) | Discrepancia 3. No cambia A-13 |
| D6 | `COMPASS_USE` 0 (`COMPASS_ENABLE` 1, para registrar el campo); sin calibración ni *compassmot* | A-12 (guiñada de la visión), A3 (±20–40° en interior) y D2 (evita avisos de brújula) |
| D7 | Despegue con la lente a ≈ 1,70–1,80 m de la pared; subir en ALT_HOLD con la cámara a ≈ 1,4–1,5 m y pasar entonces a GUIDED | [CALC] (1,68 m − altura de la cámara posada) / tan 41,7° ≈ 1,6–1,75 m: marcador visible desde el suelo → el EKF converge y alinea la guiñada antes de armar, y hay más margen con la pared al despegar. Se confirma en 5.5 |
| D8 | Objetivo 80 cm sin cambio; línea de aborto en el suelo a 70 cm de la lente; protectores de hélice si los hay; tramos en GUIDED ≤ 20 s | [CALC, hélice de 10″ sin verificar] las puntas quedan ~18 cm por delante de la lente (~62 cm de la pared a 80 cm). Con 0,3 m/s de deriva [SITL] y 1–2 s de reacción, 0,45–0,75 m |
| D9 | Pérdida del marcador: en GUIDED, ante EMERGENCIA, aviso o cruce de la línea de aborto, SWC al centro en el acto y alejarse de la pared; en ALT_HOLD sin marcador, vuelo manual y aterrizar. Tiempo de reacción medido en tierra (5.5) | Aplica la [DEC] de 4.2 (toma de mando inmediata) |
| D10 | `FLTMODE6` = 2 (ALT_HOLD) solo durante el vuelo manual (5.7); se devuelve a 4 antes de 5.8 | Impide entrar en GUIDED por error con el SWC |
| D11 [DEC 08/12] | Parada de emergencia de los motores en el SWD: `RC6_OPTION` = 31 (CH6 libre: `RC6_OPTION` 0, `TUNE` 0 [COD]). SWD abajo = motores parados y armado impedido. Último recurso ante un choque inminente | Corta los motores con un dedo; a ≤ 1 m la caída es corta |
| D12 [DEC 08/12] | `ANGLE_MAX` 3000 → 2000 (30° → 20°) | Con el stick a tope el dron acelera ~3,6 m/s² en vez de ~5,7 [CALC, g·tan θ]: más tiempo para corregir. Sin efecto a 0,3 m/s en GUIDED |
| D13 [DEC 08/12] | `PILOT_SPEED_UP` 250 → 50 cm/s; con `PILOT_SPEED_DN` 0 la bajada también es de 0,5 m/s. La autora admite incluso menos | Subidas y aterrizajes suaves; menos tirón contra la cuerda. GUIDED usa `WPNAV_SPEED_UP` |
| D14 [DEC 09/12] | `GPS_TYPE` 1 → 0. El módulo sigue conectado porque lleva la brújula externa | Sin señal en interior, el GPS impedía armar; no es fuente del EKF (5.4 C, 5.4b) |
| D15 [DEC 09/12] | Con AUD-05 en marcha (5.5, 5.7 y 5.8), **Mission Planner cerrado**. Se usa antes, en las comprobaciones, y después, para descargar el `.BIN` por USB. El aviso de batería baja no se ve, así que se limita el tiempo armado por batería y se mide con el multímetro entre vuelos | Los dos no comparten la WiFi (UDP 14550); AUD-05 solo conectó con Mission Planner cerrado (5.4c B). Los failsafes de la placa siguen actuando |

### Cambios previstos en la placa
| Parámetro | Actual | Nuevo | Paso |
|---|---|---|---|
| `BATT_VOLT_MULT` | 4,16E+34 | Calibrado | 5.3 |
| `BATT_ARM_VOLT` / `BATT_LOW_VOLT` / `BATT_CRT_VOLT` | 14,7 / 14,4 / 14 | 11,4 / 10,8 / 10,5 | 5.3 |
| `BATT_FS_LOW_ACT` / `BATT_FS_CRT_ACT` | 0 / 0 | 0 / 1 | 5.3 |
| `ARMING_CHECK` | 0 | 1 (o 786430) | 5.4 |
| `COMPASS_USE` | 1 | 0 | 5.4 |
| `FS_THR_ENABLE` / `FS_GCS_ENABLE` | 1 / 1 | 3 / 5 | 5.4 |
| `RC7_OPTION` | 4 | 0 | 5.4 |
| `GUID_TIMEOUT` | 3 | 1 | 5.4 |
| `RC6_OPTION` | 0 | 31 (D11) | 5.4; prueba en 5.4b |
| `ANGLE_MAX` | 3000 | 2000 (D12) | 5.4 |
| `PILOT_SPEED_UP` | 250 | 50 (D13) | 5.4 |
| `FLTMODE6` | 4 | 2 solo en 5.7 | 5.7 |
| `FS_EKF_ACTION`, `GUID_OPTIONS` | 1, 0 | Sin cambio | — |

### Plan
| Paso | Qué | Criterio de terminado |
|---|---|---|
| 5.1 | `.param` actual de la placa | Coincide con `00_TRANSICION_CHAT.md` §2.3 o diferencias anotadas |
| 5.2 | Failsafe de radio del FS-iA6B (emisora apagada con enlace establecido) | «Radio Failsafe» en ≤ 2 s y «Cleared» al volver |
| 5.3 | Batería (D1) | Error < 0,1 V frente al polímetro con 2 baterías; `.param` guardado |
| 5.4 | Parámetros D2–D6 y avisos de prearmado | Parámetros releídos; solo avisos explicados; `.param` guardado |
| 5.4b | Motores **sin hélices** (añadido 07/12): orden y sentido con Motor Test; armado en STABILIZE con giro uniforme; armado rechazado en GUIDED; failsafe de radio armado; medidas de la cámara (offsets, altura posada) | Los 4 motores en el orden y sentido de QUAD/X; giro uniforme; rechazo en GUIDED; desarme por failsafe |
| 5.5 | Sala final sin hélices: montaje, medidas, marcador desde el suelo, GUIDED desarmado, enlace, simulacro de reacción | Detección ~100 % desde el suelo, Z ±3 cm, GUIDED aceptado, reacción medida |
| 5.6 | Procedimiento de vuelo (en `PREPARACION_PRUEBA_FINAL.md`) | Aprobado por la autora. **Redactado el 09/12** (§4–§9, con cronogramas); pendiente de su revisión |
| 5.7 | Vuelo manual en ALT_HOLD con AUD-05 publicando la visión | Estacionario controlable ≥ 30 s, visión continua con hélices, EKF sano |
| 5.8 | Primer vuelo con AUD-05 en GUIDED | 80 ± 10 cm mantenidos o aborto limpio con causa registrada |
| 5.9 | Dossier y configuración de referencia | Listo para la Fase 6 |

### Dudas abiertas (para la autora)
1. Tamaño de las hélices y protectores.
2. Segunda persona que vigile la pantalla de AUD-05.
3. Medidas de la sala (fondo libre frente a la pared, techo) y disponibilidad.
4. Reimpresión del marcador (D-3) y modelo del Power Module.

---

## 5.1 Copia de los parámetros de partida (07/12/2026) [OBS] + [COD]
Archivo: `resultados/fase5/Param_Pixhawk_20261207_inicio_F5.param` (local, no se sube).

Comparación con la copia del 04/12 (`resultados/fase4/Param_Pixhawk_20261204_antes_4-3.param`):
- **Solo cambian los parámetros de la sesión B de la Fase 4:** `VISO_TYPE` 0 → 1, `EK3_SRC1_POSXY/VELXY/VELZ` 3 → 6, `EK3_SRC1_YAW` 1 → 6 y `EK3_SRC_OPTIONS` 1 → 0. Además aparecen los `VISO_*`, que estaban ocultos con `VISO_TYPE` 0: `VISO_DELAY_MS` 120, `VISO_VEL_M_NSE` 0,2, `VISO_POS_M_NSE` 0,2, `VISO_YAW_M_NSE` 0,2 y `VISO_POS_X/Y/Z` 0. `VISO_POS_X/Y/Z` deben ser 0, porque AUD-05 ya aplica el offset de la cámara.
- El resto de diferencias las escribe la propia placa: presión del barómetro en tierra, offsets del giróscopo y su temperatura de calibración, y los contadores `STAT_*`.
- `LOG_DISARMED` 0, `EK3_IMU_MASK` 1 y los valores de batería, failsafes, `GUID_*`, `RC7_OPTION`, `COMPASS_USE`, `FLTMODE6` y `RTL_ALT` coinciden con la tabla de 5.0.

**Conclusión:** la placa está como dice `00_TRANSICION_CHAT.md` §2.3. Es el punto de partida de la Fase 5.

## 5.2 Failsafe de radio (07/12/2026) [OBS]
**Montaje:** placa solo por USB, sin batería ni hélices, desarmada. Mission Planner por COM3. Hay grabación de pantalla.

**Emisora (Setup → Radio Calibration):**
- Modo 2: stick izquierdo vertical = CH3 (gas), izquierdo horizontal = CH4, derecho vertical = CH2, derecho horizontal = CH1.
- SWC → CH5: arriba 999–1000, centro 1500, abajo 2000. Confirma A-7.
- SWD → CH6: 999 / 2000.
- SWA y SWB no mueven ningún canal.
- CH7 y CH8 están fijos en 1500.
- Mensaje de la placa: «RCInput: decoding PPM(1)», así que el receptor FS-iA6B va por **PPM**.

**Prueba:**
- Gas a media altura; en el segundo 0:10 de la grabación se apaga la emisora.
- La placa da «**Radio Failsafe - Disarming**» y el HUD muestra FAILSAFE. Según la autora, el aviso llega en ≤ 2 s y CH3 cae, en vez de quedarse en el último valor.
- «Disarming» es la respuesta de ArduCopter a un failsafe de radio con el dron desarmado o posado.
- Al volver a encender, la emisora exige bajar el gas antes de transmitir (aviso propio de FlySky).
- Se hizo una repetición.

**Conclusión:** el receptor **no mantiene el último valor**: la placa detecta la pérdida de la emisora. El failsafe de radio funciona en la placa real. No hace falta configurar el failsafe en la emisora. En el aire, la acción será LAND (`FS_THR_ENABLE` 3, paso 5.4).

**Nota:** CH7 está fijo en 1500. Con `RC7_OPTION` 4, el RTL solo saltaría por encima de ~1800, así que hoy no se activa. Se quita igualmente en 5.4 (D5).

## 5.3 Batería (07/12/2026) [OBS]
**Montaje:** placa por USB más batería, sin hélices, desarmada. Power Module **YRRC v1.2** (analógico, XT60 en los dos extremos y cable de 6 hilos a la Pixhawk). Mission Planner → Battery Monitor: Monitor «Analog Voltage and Current», HW «The Cube or Pixhawk», Sensor «Other» (sin tocar).

| Paso | Polímetro | Placa | Diferencia |
|---|---|---|---|
| Antes (`BATT_VOLT_MULT` 4,16E+34) | — | 655,34 V (valor máximo del campo: desbordamiento) | — |
| Batería 1, `BATT_VOLT_MULT` 10,1 | 11,2 V (3,73/3,74/3,76) | 10,567 V | −0,63 V |
| Batería 1, calibrada → `BATT_VOLT_MULT` **10,71067** | 11,2 V | 11,192 V | **−0,01 V** ✔ |
| Batería 2, sin recalibrar | 11,2 V (3,75/3,75/3,77) | 11,00 V (HUD) | **−0,20 V** ✘ (criterio < 0,1 V) |

**Parámetros escritos** (confirmación de Mission Planner, 4 cambios, y `.param` guardado): `BATT_ARM_VOLT` 14,7 → 11,4, `BATT_LOW_VOLT` 14,4 → 10,8, `BATT_CRT_VOLT` 14 → 10,5, `BATT_FS_CRT_ACT` 0 → 1. `BATT_FS_LOW_ACT` sigue en 0.

**Archivo:** `resultados/fase5/Param_Pixhawk_20261207_tras_5-3.param`. Frente a `…_inicio_F5`, además de los 5 de batería cambian:
- `COMPASS_DEC`, que la placa calcula sola al tener posición GPS en casa;
- `SR0_RC_CHAN`, la frecuencia de telemetría que pide Mission Planner;
- `STAT_RUNTIME`.

Ninguno afecta al vuelo. `BATT_AMP_PERVLT` (18,0018) no se ha tocado; la corriente queda sin calibrar, y no se usa en ningún failsafe (`BATT_*_MAH` = 0).

**Conclusión provisional:**
- La medida de la tensión ya es real (era R-37) y los umbrales son de 3S (R-53).
- La batería 2 da 0,2 V de diferencia. Hay que repetir la comparación de las dos baterías leyendo a la vez el polímetro y el valor con decimales de Battery Monitor (paso 5.4, parte A).
- Una placa que mide **de menos** es el lado seguro: avisa antes de tiempo.
- Las dos baterías están a ~11,2 V (media carga, 3,73–3,77 V por celda). Para volar hay que cargarlas a 12,6 V: con `BATT_ARM_VOLT` 11,4 no armarían.

## 5.4 Sesión 2: comprobación de la batería y parámetros (08/12/2026) [OBS]

### A. Nueva comparación de las baterías (USB + batería)
**Incidencia:** la autora escribió «11.2» en la casilla «Voltage divider» de Battery Monitor. Mission Planner, con configuración regional en español, lo leyó como **112** y lo escribió en `BATT_VOLT_MULT`.
- Se detectó en Full Parameter List y se corrigió a 10,71067 (confirmación de 1 cambio y Refresh).
- Los demás `BATT_*` estaban bien.
- No se armó.
- **Lección [DEC]:** en Battery Monitor no se escribe nada; los cambios se hacen en Full Parameter List, con coma decimal.

| Batería | Medidor de la autora | «Calced» | Diferencia |
|---|---|---|---|
| 1 | 11,7 V | 11,414 V | **−0,29 V** ✘ |
| 2 | 11,2 V | 10,836 V | **−0,36 V** ✘ |

- Las dos miden de menos y en una cantidad parecida, pero esto **no cuadra con el 07/12**: aquel día la batería 1 dio −0,01 V con el mismo multiplicador.
- [HIP]: el fallo está en la referencia, no en el multiplicador.
  - La referencia es un **comprobador de celdas** (confirmado por la autora el 08/12), no un multímetro. También lo fue en la calibración del 07/12.
  - Su «all» solo tiene una cifra decimal, y parece que corta en vez de redondear. En la relectura de la batería 1 marca 11,7, pero sus celdas suman 3,90 + 3,92 + 3,95 = 11,77. No da la precisión que pide el criterio (< 0,1 V).
  - Aun tomando la suma de celdas como valor real, la placa lee unos 0,3 V de menos.
- No se cambia `BATT_VOLT_MULT` hasta medir con un **multímetro** en el XT60, a la vez que «Calced», con 2 decimales. Se hará en la universidad si no hay multímetro en casa, y antes del primer vuelo.

**Medida con multímetro (09/12/2026) [OBS]:**
- El multímetro, en el conector de balanceo, lee ~0,1 V más que la suma de las celdas del comprobador (batería 1: 11,87 frente a 11,77; batería 2: 11,40 frente a 11,31).
- Comparación con la placa, sin simultaneidad exacta. «Calced» fluctúa unos ±0,02 V dentro de una misma conexión.

| Batería | Multímetro | «Calced» | Diferencia |
|---|---|---|---|
| 1 | 11,80 / 11,79 | 11,163 / 11,188 | −0,64 / −0,60 V |
| 2 | 11,35 / 11,33 | 11,066 / 11,048 | −0,28 / −0,28 V |

- **[CALC] No es un error de escala:**
  - la desviación no es proporcional a la tensión (−0,6 V con la batería 1 y −0,3 V con la 2);
  - cambia de un día a otro con la misma batería (batería 1: −0,46 el 08/12 y −0,62 el 09/12; batería 2: −0,56 y −0,28).
  - Ningún multiplicador deja las dos baterías dentro de ±0,1 V.
- [HIP] La causa está en la cadena de medida (módulo de potencia, conexiones o XT60), no en el parámetro.
- **En todos los casos la placa lee de menos o casi igual: el lado seguro.**
- **Propuesta [PROP]:**
  - mantener `BATT_VOLT_MULT` 10,71067;
  - el criterio de 5.3 (< 0,1 V) no se cumple y se acepta este riesgo;
  - antes de cada vuelo, medir la batería con el multímetro: ≥ 12,4 V y ≤ 0,05 V de diferencia entre celdas;
  - vuelos cortos.

  [CALC] Con una lectura entre 0,3 y 0,6 V baja y ~0,4 V de caída con carga en estacionario [HIP], el LAND crítico (10,5 V leídos) saltaría con ~11,3 V reales en reposo, unos 3,78 V por celda: antes de tiempo, pero del lado seguro.
- Medir de menos es el lado seguro, pero acerca la lectura al umbral de armado (11,4 V).

### B. Parámetros D2–D6 y D11–D13
- Confirmación de Mission Planner: **9 cambios**, los de la tabla «Cambios previstos». Releídos tras el reinicio.
- **PreArm** tras el reinicio, con la emisora encendida y sin batería: solo los tres esperados.
  - «VisOdom: not healthy»: no hay visión.
  - «Battery 1 below minimum arming voltage»: sin batería.
  - «Hardware safety switch».
  - No hay ningún aviso de brújula ✔.
- **SWD (D11):**
  - CH6 = 999 con el SWD arriba y 2000 abajo.
  - En Messages salen «RC6: MotorEStop HIGH» y «RC6: MotorEStop LOW».
  - Con el SWD abajo aparece «PreArm: Motor Emergency Stopped».
  - Sentido correcto ✔. Prueba con motores pendiente en 5.4b.
- **Archivo:** `resultados/fase5/Param_Pixhawk_20261208_tras_5-4.param`. Frente a `tras_5-3` cambian los 9 parámetros y, además, valores automáticos:
  - `BARO1_GND_PRESS`, `INS_GYROFFS_*`, `INS_GYR1_CALTEMP`, `COMPASS_DEC` y `STAT_*`;
  - `SR2_*`: frecuencias de telemetría del puerto 2 que fija la estación de tierra al conectar.

  `BATT_VOLT_MULT` 10,71067 sin cambios ✔ (el 112 no llegó a la copia).
- **Conclusión:** la parte B es correcta.

### C. Prearmado con visión
- **Hallazgo [OBS, 09/12]:** con Mission Planner conectado por USB, `f4_banco_vision.py --conexion udpin:0.0.0.0:14550` falla con «WinError 10013».
  - El puerto UDP 14550 lo tiene ocupado **Mission Planner** (`Get-NetUDPEndpoint`: PID de MissionPlanner).
  - **Consecuencia para el vuelo:** en el mismo portátil, Mission Planner y AUD-05 no pueden escuchar a la vez el 14550 de la WiFi. Hay que resolverlo en 5.5/5.6.
- **Solución para esta prueba:** intercambiar los enlaces. La herramienta va por USB (COM3), como en el banco de la Fase 4, y Mission Planner por WiFi (UDP 14550).
- **Resultados (09/12, 11:20–11:23) [OBS]:**
  - Evidencias: vídeo `PRUEBAS CON CLAUDE!/Fase 5 - Sesion 2 C - Grabación 2026-12-09 112644.mp4` y `resultados/fase4/banco_vision_20261209_112040.csv`.
  - Montaje: batería 1, receptor Skydroid como cámara 0, herramienta por COM3, Mission Planner por UDP.
  - El primer intento abrió la cámara del portátil y se cortó el USB («ClearCommError»). En el segundo intento no hubo ningún corte.

| Tramo | Qué pasa |
|---|---|
| 0,9–78 s | Marcador detectado sin cortes. Z = **102,5 cm** (102,3–102,7) con la lente a ~1,00 m. «yaw aligned» e «is using external nav data» a 1,3 s. EKF con indicadores 831 (sano) |
| Desde ~36 s | El aviso de VisOdom desaparece ✔. Tampoco sale el de batería: Mission Planner lee 11,59 V con la batería 1 |
| 66 s | Aparece **«PreArm: GPS 1: Bad fix»**: el GPS pierde la señal dentro de casa (0 satélites, hdop 100) |
| 78–127 s | Lente tapada: «ARUCO_NO_DETECTADO» y «PERDIDA_VIDEO». La posición del EKF deriva hasta ~1,1 m en N y 0,9 m en E. «**EKF3 IMU0 stopped aiding**» a los ~15 s de la pérdida. Vuelve «VisOdom: not healthy» ✔ |
| 127–173 s | Al destapar: «is using external nav data» y la posición vuelve a ~0 (recuperación sola) ✔ |

  - **Altura del EKF:** deriva de −0,45 a −1,02 m en 3 min. Es la deriva del barómetro sin precalentar, ya conocida (B4).
  - **GUIDED estando desarmado ✔:** según el `.tlog` de Mission Planner (`2026-12-09 11-19-19.tlog`, HEARTBEAT), el modo pasa a 4 (GUIDED) de **11:21:45 a 11:21:56** y vuelve a 0. Coincide con el SWC bajado ~10 s (vídeo, min 2:51). La placa acepta GUIDED estando desarmada y con visión. ArduCopter no envía ningún texto cuando el cambio de modo sale bien; las capturas del HUD no coincidieron con ese intervalo.
  - **11:23:38, «Radio Failsafe - Disarming»:** la autora no apagó la emisora, que llevaba un rato pitando sin parar. [HIP] pilas bajas de la emisora; el aviso de inactividad no corta el enlace. **Revisar las pilas antes de la sesión 3: es crítico para volar.** El failsafe actuó como debía.
- **Conclusión:**
  - El prearmado con visión funciona: sin visión la placa no deja armar, y con visión el aviso desaparece.
  - **Nuevo bloqueo para la sala:** con `ARMING_CHECK` 1 (y también con 786430), el GPS sin señal en interior impide armar. [PROP] D14: `GPS_TYPE` = 0. El GPS no es fuente del EKF (`EK3_SRC1_*` = 6/1); se verificará en la sesión 3 [NV].
  - **El módulo no se desconecta:** lleva dentro la brújula externa (`COMPASS_EXTERNAL` 1, `COMPASS_DEV_ID` 855305). Si se quitara, aparecerían avisos de brújula.
  - La autora pidió continuar con la sesión 3, que incluye D14.

## 5.4b Sesión 3: motores sin hélices (09/12/2026) [OBS]
Evidencias:
- vídeos `Fase 5 - Sesion 3C - Grabación 2026-12-09 130035.mp4`, `Fase 5 - Sesion 3E - Video Project 35.mp4` y `Fase 5 - Sesion 3F - Video Project 36.mp4`;
- `.tlog` de Mission Planner `2026-12-09 12-54-11.tlog`;
- `resultados/fase4/banco_vision_20261209_132749.csv`.

| Parte | Resultado |
|---|---|
| A. `GPS_TYPE` 1 → 0 (**D14 [DEC 09/12]**) y `ARMING_CHECK` 1 → 786430 | 2 cambios y reinicio. Solo quedan los PreArm de batería y del botón de seguridad; el HUD muestra «GPS: No GPS» ✔ |
| B. Motor Test (5 %, 2 s) | A = delante-derecha, B = detrás-derecha, C = detrás-izquierda, D = delante-izquierda. Sentido verificado por la autora con banderitas de cinta: A y C antihorario, B y D horario ✔ |
| C. Armado en STABILIZE | No armaba por la batería: la placa leía 11,06 V (5.4 A). **`BATT_ARM_VOLT` 11,4 → 10,8 solo para esta sesión.** Después apareció «RC not found» (emisora). Armado de 13:00:06 a 13:00:23, giro uniforme ✔ |
| D. SWD (D11) | Armado a 13:03:41; «MotorEStop HIGH» a 13:03:50 y los motores se paran en el acto; desarmado a 13:03:55. «Arm: Motors Emergency Stopped» al intentar armar con el SWD abajo ✔ |
| E. Failsafe de radio armado | 1.er intento (13:07:05): con la emisora apagada → **LAND armado**, desarme a los 6 s por aterrizaje detectado. Después, «LAND mode not armable» hasta mover el SWC. 2.º intento, con el gas a cero: armado a 13:16:47 y «Radio Failsafe - Disarming» a 13:16:52, desarme inmediato ✔ |
| F. Armado en GUIDED con visión | Mission Planner cerrado. Armado rechazado por «**GCS failsafe on**» (ya conocido en AUD-03: ninguna estación de tierra envía heartbeat) y por «**AHRS: waiting for home**». No concluyente para `GUID_OPTIONS`; no se repite, porque el procedimiento nunca arma en GUIDED |
| G. Medidas | Lente 10,5 cm delante del centro (X = 0,105 ✔). Y = 1 mm a la derecha (≈ 0). Con el dron posado, sobre la mesa: centro de la Pixhawk a **21,8 cm** y lente a **16,5 cm** → **Z = +0,053 m** (lente por debajo). Peso con batería: **1212 g** |

**Hallazgos:**
1. **Sin GPS no hay origen del EKF ni home** («AHRS: waiting for home»). Las indicaciones del EKF siguen en 831: tiene posición horizontal con la visión. Responde en parte a AUD-01 §14.4.
   - En la sala tampoco habría señal de GPS, así que D14 no crea el problema.
   - **Sin verificar [NV]:** si con el dron armado en ALT_HOLD la placa acepta GUIDED y obedece las velocidades sin origen.
   - [PROP] Prueba en casa sin hélices antes de 5.8, o fijar el origen con Mission Planner («Set EKF Origin»).
2. **Tras un failsafe de radio, el modo se queda en LAND** hasta que se mueve el SWC. Hay que incluirlo en el procedimiento (5.6).
3. **Altura del EKF en F:** −0,15 → −2,77 m en 38 s, con la visión estable (Z = 102,3 cm). En la sesión 2 C fueron 0,6 m en 3 min.
   - [HIP] Placa y batería conectadas ~35 min, con el emisor de vídeo calentando la placa, o reinicio de la ayuda del EKF.
   - Afecta a ALT_HOLD. [PROP] Antes de despegar, comprobar en el HUD que la altura está estable durante 1 min.
4. Emisora: «RC not found» y failsafes repetidos (13:07–13:15). [HIP] Pilas bajas; revisar antes de volar.

**Cierre:**
- `BATT_ARM_VOLT` devuelto a 11,4 y guardado `resultados/fase5/Param_Pixhawk_20261209_tras_5-4b.param`.
- Pilas de la emisora cambiadas durante la sesión.
- La pila AA de un brazo es un contrapeso del receptor, sujeto con brida.
- **Frente a `tras_5-4`**, además de `GPS_TYPE`, `ARMING_CHECK` y los automáticos (`SR0_RC_CHAN`, `SR2_*`, `STAT_*`, sensores):
  - `MOT_THST_HOVER` 0,4066 → **0,3902**.
  - [HIP] Lo aprendió la placa (`MOT_HOVER_LEARN` 2) durante los ~6 s en LAND armado de la parte E, sin hélices: es un dato falso.
  - [PROP] Volver a 0,4066214, el valor aprendido en vuelos reales anteriores.

**Consecuencias de las medidas [CALC]:**
- Para AUD-05: `AUD05_CAMARA_OFFSET_X/Y/Z_M` = 0,105 / 0 / 0,053 y `AUD05_EKF_ORIGEN_Z_WALL_M` = 0,218 (centro posado).
- **D7 confirmado:** con la lente a 0,165 m del suelo, el borde superior del marcador (1,5 + 0,179 m) entra en el campo útil (±41,7°) si la lente está a ≥ (1,679 − 0,165) / tan 41,7° ≈ **1,70 m** de la pared.
- **Cuerda:** el empuje máximo (~3 kg [CALC]) menos el peso (1,21 kg) da ~1,8 kg de tirón. El ancla de ~10 kg es más de 5 veces esa fuerza.

## 5.4c Sesión 4: GUIDED armado sin origen y ensayo con AUD-05 (09/12/2026) [OBS]
**A. ¿Acepta GUIDED armado, sin GPS ni origen?**
- Evidencias: vídeo `Fase 5 - Sesion 4A - Grabación 2026-12-09 151503.mp4`, `.tlog` `2026-12-09 15-13-00.tlog` y `resultados/fase4/banco_vision_20261209_151401.csv`.
- `BATT_ARM_VOLT` 11,4 → 10,8, temporal; la placa leía 11,26 V.
- Herramienta de banco con la geometría nueva (`--offset-camara 0.105 0 0.053 --origen 1.105 0 0.218`): «is using external nav data» a 15:14:06.

| Hora | `.tlog` |
|---|---|
| 15:14:15 | ALT_HOLD desarmado |
| 15:14:18 | **ALT_HOLD ARMADO** |
| 15:14:22–15:14:28 | **GUIDED ARMADO** (6 s) ✔, sin ningún mensaje de rechazo |
| 15:14:28 | ALT_HOLD ARMADO; desarme a 15:14:32 |
| 15:14:33 | «EKF3 IMU0 stopped aiding» |

- **Resultado ✔:** sin GPS, sin origen y sin home, la placa **acepta GUIDED estando armada**. Queda resuelta la duda de 5.4b (hallazgo 1).
- **Matiz:** `f4_banco_vision.py` se cierra solo al detectar el armado (protección de la herramienta). Por eso la visión se cortó a 15:14:18; el EKF siguió con posición hasta 15:14:33, de modo que GUIDED se aceptó con el EKF todavía con posición. La parte B lo repite con AUD-05, que no se cierra al armar.
- Armado en el suelo: `system_status` = 3 (STANDBY), como estaba previsto. AUD-05 exige ACTIVE, así que en el suelo no dará órdenes.

**B. Ensayo con AUD-05: 1.er intento fallido (09/12, tarde) [OBS]**
- Variables puestas a mano y AUD-05 por la WiFi (`udpin:0.0.0.0:14550`).
- Salida:
  - «PreArm: GCS failsafe on» y después «GCS Failsafe Cleared»: el heartbeat de DroneKit llega a la placa, así que **la subida funciona**;
  - después, «Link timeout, no heartbeat in last 5 seconds» y **`TimeoutError: wait_ready experienced a timeout after 30 seconds`**;
  - cierre ordenado: sin órdenes, porque no llegó a haber vehículo.
- **Es la primera vez que AUD-05 (DroneKit) se conecta a la placa real**. En la Fase 4, el banco con la placa se hizo con `f4_banco_vision.py` (pymavlink) y AUD-05 solo se conectó al SITL.
- **Descartado [OBS]:** que `GPS_TYPE` 0 impida a DroneKit completar `gps_0`. La placa sigue enviando `GPS_RAW_INT` sin GPS: 508 mensajes en el `.tlog` de 4A.
- La descarga de parámetros por la WiFi funciona con Mission Planner (4A: 1596 `PARAM_VALUE`).
- [HIP], por orden de probabilidad:
  1. el portátil perdió o cambió la WiFi «DRONE»;
  2. Mission Planner seguía abierto;
  3. la descarga de parámetros de DroneKit no termina en 30 s con el enlace a 57 600 baudios.
- **Siguiente paso:** repetir comprobando 1 y 2 y validar el enlace con `f4_banco_vision.py` por UDP. Si vuelve a fallar con el enlace bien, [PROP] un cambio en la conexión de AUD-05; necesita aprobación, porque el archivo está protegido.

**B. Ensayo con AUD-05: 2.º intento correcto (09/12, 17:17) [OBS]**
- Evidencias: vídeo `Fase 5 - Sesion 4B - Grabación 2026-12-09 171829.mp4`, salida de la terminal y `registro_failsafe_dryrun.txt` (sesión «INICIO SESIÓN 2026-12-09 17:17:22»). Sin `.tlog`, porque Mission Planner estaba cerrado.
- Con Mission Planner cerrado y la WiFi «DRONE» comprobada, **AUD-05 conecta con la placa real**; se descarta la hipótesis 3. El código no se tocó.

| T (s, registro) | Modo | Estado de AUD-05 |
|---|---|---|
| 0,7 | STABILIZE | BUSQUEDA → VALIDANDO; pose publicada |
| 20,4 | ALT_HOLD | `MODO_NO_GUIDED` |
| 27,5–32,0 | **GUIDED** | `ESTADO_SISTEMA_STANDBY`: armado en el suelo, **sin orden** |
| 32,0–95,5 | ALT_HOLD | `MODO_NO_GUIDED` |

- El motivo `ESTADO_SISTEMA_STANDBY` solo se da cuando la placa ya está armada, porque el código comprueba antes `VEHICULO_NO_ARMADO`. Por tanto, GUIDED estuvo **armado** durante ~4,5 s.
- La visión siguió publicando con la placa armada: `POSE_Y_VELOCIDAD_PUBLICADAS`, FSM VALIDANDO (10/10), Z ≈ 102,3 cm estable, MRE 0,3–0,5 px.
- **Ninguna orden de movimiento**:
  - en las 2786 líneas del registro aparecen `Env: NO_ENV` y `ResultadoTx: NO_ENVIADO`;
  - el cierre dice «No se envió orden cero: … el programa no envió ninguna orden en esta sesión».
- Un solo evento: `INTERVENCION_PILOTO (STABILIZE); liberado: PAUSA_CICLO_EXCESIVA (2,044 s)`. Ocurrió al arrancar (se abre la ventana) y no tiene consecuencias.
- El programa se cerró con Ctrl+C (`KeyboardInterrupt`) en vez de **q**. Aun así se ejecutó la secuencia de cierre completa: registro, cámara, ventanas y vehículo.
- **Resultado ✔:** AUD-05 funciona de extremo a extremo con la placa real por la WiFi: conecta, publica la visión al EKF con la placa armada, detecta GUIDED y **no ordena nada en el suelo**, como estaba diseñado.
- **Lección para 5.6:** antes de lanzar AUD-05, Mission Planner cerrado y la WiFi «DRONE» comprobada.

**Cierre de la sesión 4 [OBS]**
- `BATT_ARM_VOLT` 10,8 → **11,4**, escrito en la placa.
- Copia guardada: `resultados/fase5/Param_Pixhawk_20261209_tras_5-4c.param`. Contiene `BATT_ARM_VOLT` 11.4, `MOT_THST_HOVER` 0.4066214, `BATT_VOLT_MULT` 10.71067 y `RC6_OPTION` 31.
- Diferencias con `tras_5-4`:
  - decididas: `ARMING_CHECK` 786430 y `GPS_TYPE` 0 (D14);
  - automáticas:
    - `COMPASS_DEC` 0, porque sin GPS no se calcula la declinación y no influye con `COMPASS_USE` 0;
    - presión de suelo del barómetro y offsets del giróscopo;
    - frecuencias `SR0_*` y `SR2_*` que piden las estaciones de tierra;
    - contadores `STAT_*`.
- **Pendiente antes de 5.8:** volver a poner `ARMING_CHECK` 1.

## Limpieza de AUD-05 (09/12/2026) [COD] + [SINT]
- **Autorización:** la autora aprueba expresamente la propuesta: «perfecto, hazlo. Muy importante, que no deje de funcionar nada».
- **Revisión [COD]:**
  - análisis estático de las definiciones sin uso y lectura del bucle principal;
  - de 2629 líneas, 1107 eran las pruebas integradas (42 %) y ~50 el historial de la cabecera;
  - en el código del programa solo sobraban la constante `EKF_EXTERNAL_NAV_VALUE` (sin ningún uso) y `FSM_Seguridad.reiniciar_a_busqueda()` (usada solo por UT-15f).
- **Cambios:**
  1. Las pruebas pasan, sin cambiar su contenido, a **`test_aud05.py`**:
     - se ejecutan en el espacio de nombres de AUD-05, porque sustituyen temporalmente `mavutil` y `DRONEKIT_DISPONIBLE` del módulo;
     - `--test` las sigue lanzando igual, y también `python test_aud05.py` y pytest (`test_bateria_aud05`);
     - pyflakes marca como «sin definir» los nombres del test, porque se resuelven en AUD-05 al ejecutar. Es lo esperado.
  2. La cabecera queda en 10 líneas que remiten a las AUDITORIAS: el historial está en AUD-00 a AUD-03 y en git.
  3. Se quitan `import tempfile` (solo lo usaban las pruebas), la constante sin uso y el método, junto con las 2 líneas de UT-15f que lo probaban.
  4. El comentario de A-12 en `verificar_configuracion_ekf_externa` se actualiza: guiñada de la visión (6) en la placa (diagnóstico 5.0, punto 5).
  5. La sección «9. Bucle principal» pasa a ser la 8.
- **Verificación [SINT]:**
  - `--test` antes y después: **49/49**, con la salida idéntica línea a línea (`diff`);
  - `python test_aud05.py`: 49/49;
  - pytest `test_percepcion.py` + `test_aud05.py`: **118 passed** (117 + 1);
  - comparación del árbol sintáctico (AST) del programa antes y después: **todas las funciones y clases idénticas**, incluidos `main()`, `ejecutar_ciclo_control_integrado` y la FSM salvo el método retirado. Solo difieren la cabecera y el bloque `__main__`;
  - pyflakes sobre AUD-05: sin avisos;
  - `herramientas/f3_reproducir_aud05.py` y la carga por `importlib` (como `f4_aud05_sitl.py`) siguen funcionando.
- **Resultado:** AUD-05 pasa a **1463 líneas** y `test_aud05.py` tiene 1150.
- **Pendiente:** ejecución real con la placa en la sesión 4 B. El bucle principal no ha cambiado (AST idéntico).

### Estado de las baterías (08/12/2026) [OBS, autora] — bloqueante para volar
- Las dos baterías se descargaron por debajo del límite en el pasado (en una, la FS-i6X avisó de tensión muy baja). El técnico de la universidad las recuperó.
- **Batería 1:** tras un día entero en el cargador del kit, 11,7 V (3,90 / 3,90 / 3,96 V por celda). Una carga completa son 12,6 V (4,20 por celda) en unas 6 h, según el manual.
- **Batería 1, +1,5 h de carga vigilada (08/12, 13:07):** 11,8 V (3,92 / 3,92 / 3,97). Solo sube 0,1 V en 1,5 h y la diferencia entre celdas llega a 0,05 V. Conclusión: con este cargador no llega a carga completa; no se sigue cargando con él.
- **Batería 2:** 11,3 V (3,75 / 3,78 / 3,77).
- **Batería 1, tras las sesiones 2–4 (09/12, tarde):** 1 h en el cargador del kit y se queda en **11,59–11,6 V**, sin subir. Se cumple el criterio de parar («sin subida en 1 h»). Se deja de cargar con este cargador; las dos baterías se cargan con el balanceador del técnico antes de volar.
- **Interpretación [HIP]:** o el cargador no está cargando (fuente USB débil o cargador averiado), o las celdas están dañadas por la descarga profunda. Una LiPo dañada pierde capacidad, cae más de tensión con carga y tiene riesgo de hinchado e incendio.
- **Decisión de procedimiento [PROP]:**
  - no cargar sin vigilancia;
  - revisar si hay hinchado o calor;
  - cargar con un cargador balanceador fiable (p. ej., el del técnico) a ≤ 1C, sobre superficie no inflamable o bolsa LiPo.
  - Una batería que no llegue a ~4,15–4,20 V por celda, que se desequilibre más de 0,05 V entre celdas o que se hinche o caliente **no se usa para volar**.
- Para las pruebas sin hélices de casa (5.3 A, 5.4 y 5.4b) sirven tal como están: consumo bajo y sin vuelo.

### Respuestas de la autora a las dudas de 5.0 (07/12/2026)
- **Hélices:** las del kit F450, 9450 (9,4″ × 5,0), ~24 cm de punta a punta. Las de tuerca plateada van en los motores CW (1 y 2) y las negras en los CCW (3 y 4). Sin protectores.
  - [CALC] Motor a 225 mm del centro, a 45° → 159 mm hacia delante, más 120 mm de radio → la punta de la hélice queda a ~28 cm por delante del centro, **~17 cm por delante de la lente** (offset 0,105 m).
  - Con la lente a 80 cm, la hélice queda a **~63 cm de la pared**. Confirma D8: línea de aborto y tramos cortos en GUIDED.
- **Segunda persona:** el tutor vigilará la pantalla de AUD-05 y avisará de viva voz (D9).
- **Sala:** grande, medidas por confirmar antes de 5.5. Hace falta ≥ 3,5 m libres frente a la pared y saber la altura del techo.
- **Marcador:** sin reimprimir (D-3 pendiente). Mismo tamaño; al reimprimirlo hay que **medir el lado impreso** (35,8 cm, `LADO_REAL_CM`).
- **Power Module:** YRRC v1.2.
- **Experiencia de vuelo (08/12):** un solo intento manual en la etapa anterior, que acabó en choque con el dron a ~0,8 m de la pared. Primer vuelo de esta etapa: práctica en ALT_HOLD (5.7a) en la sala de la universidad (vacía), con una **cuerda anclada al suelo** como limitador. Diseño en estudio (ver la respuesta del 08/12).

### Práctica con cuerda (5.7a) (08/12/2026) [DEC]
- **Cuerda:** atada a la **placa central inferior**, en un punto centrado bajo el centro de gravedad (decisión de la autora). Montaje y reglas en `PREPARACION_PRUEBA_FINAL.md` §7.
- D11, D12 y D13 aprobados (tabla de decisiones de 5.0). Se escriben en la sesión 2, parte B, y la parada de emergencia se prueba sin hélices en 5.4b.

### Pendiente para preparar los vuelos en el laboratorio
- Ancla de ~10 kg que el dron no pueda arrastrar.
- Cuerda fina que no estire y material para atarla.
- ~~Pesar el dron~~: 1212 g (09/12), ancla de ~10 kg suficiente.
- Medidas de la sala: espacio libre frente a la pared y altura del techo.
- Comprobar `BATT_VOLT_MULT` con un multímetro en el XT60, a la vez que «Calced» (5.4 A), y cargar las baterías con el cargador del técnico.
