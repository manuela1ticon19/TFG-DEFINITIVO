# Fase 2 — Visión y pérdida de ArUco

**Inicio:** 02/12/2026 · **Rama:** `Fase-2` · **Base:** Fase 1 cerrada (AUDITORIA_01_ESTADOS_AUTORIZACION_RECUPERACION.md §18).

Bloques: 2.0 Antecedentes · 2.1 Cadena de imagen · 2.2 Detección del marcador · 2.3 Precisión de la distancia · 2.4 Pérdida del marcador · 2.5 Especificación. Método: grabar una vez, analizar sin conexión y no cambiar código hasta 2.5.

## 2.0 Antecedentes (MEJORANDO TFG)

Fuente: `antecedentes/Extracto_fiel_MEJORANDO_TFG_actualizado.docx` (sustituye a la primera versión; añade el inventario de `10. Anexos`), generado con ChatGPT a partir del documento original de unas 408 páginas. Se han copiado de `10. Anexos` a `antecedentes/` `calibracion.py` y `Reg3_SINCELO_Controlador_P.txt`. La elección del controlador P ya se analizó fuera de esta fase y no se reabre. Las páginas citadas son las del original. No se ha cotejado con el original: es un extracto, no evidencia primaria.

| Tema | Lo que consta | Etiqueta | ¿Se reutiliza? |
|---|---|---|---|
| Cadena de vídeo | RunCam Nano 2 → TBS Unify 5,8 GHz → receptor Skydroid UVC → PC; `VideoCapture(0)`, buffer 1 (pp. 51–53) | Descrito | Sí. Coincide con C3 (índice 0, MSMF). Resolución nativa, FPS y PAL/NTSC: **NO CONSTA** → 2.1 |
| Calibración | `calibracion.py`, tablero 9×6, 20 capturas, última ejecución con MRE 0,3341 px (pp. 91–94); fecha, resolución y tamaño del cuadro: NO CONSTA | Medido | **Provisionalmente.** Ver observaciones sobre el `.npz` actual → 2.1 |
| Distancia Z | Referencia de 120 cm (lente–marcador) → lecturas de 134,9–135,1 cm (pp. 119–121) y de ≈137–141 cm en `Reg3_SINCELO_P` (pp. 298–300) | Medido | Como **hipótesis:** sobreestimación de ≈12–17 % a 120 cm, con una sola distancia. Se comprueba en 2.3 |
| Detección | % de detección, MRE por fotograma, distancia mínima y máxima: **NO CONSTA** en ninguna prueba | — | No. Se mide en 2.2 |
| Falsos positivos | Tres falsos positivos de `solvePnP` retenidos durante decenas de frames (`Reg5_CONCELO_P_A90`, p. 319) | Medido, sin números | Antecedente cualitativo; coincide con C3 (IDs espurios) → 2.4 |
| Rayas horizontales en la imagen | Observadas con el Skydroid (pp. 122–123); la causa atribuida (EMI) no está demostrada | Medido / Afirmado | Antecedente cualitativo → 2.1 |
| Pérdida visual / Watchdog | Rechazo de outliers y EMERGENCIA al tapar la cámara (p. 168) | Afirmado (sin log) | No. Además, contradicho por la auditoría posterior (pp. 241–251) |
| Marcador | `DICT_4X4_50`; 36,0 cm y después 35,8 cm (p. 123); ID: NO CONSTA. C3 (30/11): el impreso coincide visualmente con el ID 0 | Código / observado | Medir el lado físico real → 2.2 |
| Vídeos | Todos son **grabaciones de pantalla** (OpenCV o Spyder encima) o SITL; ningún vídeo limpio de la cámara; no hay CSV | — | **No** se pueden reprocesar con `procesar_offline.py`; hay que grabar de nuevo |
| Registros TXT | `Reg3_SINCELO_*`, `Reg4_CONCELO_P_A0`, `Reg5_CONCELO_P_A90` con series de Z (pp. 298–312); conservados en `10. Anexos` | Medido | Solo `Reg3_SINCELO_Controlador_P` (marcador fijo a 120 cm), como indicio de Z; ver abajo |

**Observaciones sobre el `.npz` actual** (leído el 02/12; SHA-256 `929a1803…`, modificado el 25/11/2026):
- fx = 315,7; fy = 321,4; cx = 335,3; cy = 276,8. Distorsión k1 = −0,271, p1 = −0,022. Campo de visión ≈91°×73° a 640×480.
- El centro óptico está desplazado ≈37 px hacia abajo respecto al centro de la imagen y la distorsión tangencial es apreciable. Es compatible con una calibración de cobertura periférica escasa, reserva que ya recoge el propio documento (pp. 90–94), pero no lo demuestra.
- **Es la calibración del 05/10/2026:** el SHA-256 coincide con `10. Anexos/calibracion_runcam.npz` (creado el 23/08, modificado el 05/10/2026 a las 14:30:58). Es compatible con la ejecución de MRE 0,3341 px (pp. 91–94), aunque el `.npz` no guarda el MRE.
- **`calibracion.py` no fija la resolución:** abre `VideoCapture(0)` con buffer 1 y calibra con el tamaño que entregue el dispositivo por defecto (`gray.shape`), que no se registró. AUD-05 y `percepcion.py` fuerzan 640×480. Si el tamaño por defecto no era 640×480, la calibración no corresponde a la imagen de trabajo y la Z quedaría sesgada.
- No se guardaron las imágenes del tablero (el script no las escribe), así que no se puede recalcular nada sin calibrar de nuevo.
- Las dos cosas se comprueban en 2.1.

**`Reg3_SINCELO_Controlador_P.txt`** (marcador fijo a 120 cm según pp. 298–300; 10 457 líneas, solo con "Medido / Error / CTRL", sin tiempo, validez ni MRE):
- Excluidas las 4 líneas iniciales de 120,0: mediana 133,8 cm (+11,5 %), con tramos de mediana entre 132,6 y 139,6 cm.
- Dispersión grande: percentil 5 = 67,5 cm, máximo 277,2 cm. Puede deberse a movimientos o a detecciones erróneas; el registro no permite separarlos.
- Refuerza la hipótesis de sobreestimación a ≈120 cm (+11–17 %), sin cuantificarla mejor. No sirve como medida de precisión.

**Conclusión de 2.0:** se reutilizan la cadena de vídeo identificada y la calibración, esta como provisional. No hay medidas reutilizables de detección ni de exactitud de Z, solo el indicio de sobreestimación a 120 cm. Los bloques 2.2 a 2.4 requieren grabaciones nuevas de la imagen limpia.

## 2.1 Cadena de imagen (02/12/2026)

Herramienta `herramientas/f2_1_cadena_imagen.py` (solo lectura de la cámara); salida en `resultados/fase2/f2_1_20261202_122722.*`. Una ejecución anterior (`…_122547`) se interrumpió en el paso 1, con la imagen en ruido, y no se usa.

| Comprobación | Resultado |
|---|---|
| Índice / backend | 0 / MSMF, OpenCV 5.0.0 |
| Tamaño por defecto (sin fijar, como `calibracion.py`) | **640×480** |
| Tamaño con 640×480 forzado (como AUD-05) | 640×480. Imagen igual a la del defecto: diferencia media de 2,1 niveles de gris, sin recorte ni escalado |
| Resoluciones aceptadas | Solo **640×480** y 352×288 (al pedir 320×240). Cualquier otra petición devuelve 640×480 |
| FPS | Declarados 30,00. **Medidos 29,13** durante 10,3 s; intervalo mediano 31 ms, máximo 63 ms (algún fotograma perdido) |
| PAL/NTSC | No determinable por OpenCV. Entrega ≈30 FPS; si la RunCam emite PAL (25), el receptor lo convierte. Queda sin identificar y sin efecto práctico |

**Conclusiones:**
- La hipótesis de que la calibración se hizo con otra resolución **se descarta**: con el mismo receptor y el mismo backend, el tamaño por defecto es 640×480, que es el de trabajo. Supuesto: en octubre el receptor se comportaba igual.
- La sobreestimación de Z (2.0) queda sin explicar; se mide en 2.3.
- **Detección:** en la imagen de 2.1, con el nuevo montaje (marcador sobre cartón, fijo en la silla, centro a 93 cm del suelo como la lente), se detecta el **ID 0**. `solvePnP` con la calibración actual y lado de 35,8 cm da tvec = (4,3; 3,9; 97,8) cm y MRE de 1,15 px. Contrasta con C3, donde con el marcador muy cerca no se detectaba.
- **Centro óptico:** el centro del marcador, a la misma altura que la lente, aparece en v ≈ 290 px, cerca de cy = 276,8 y lejos del centro geométrico (240). Es un indicio débil de que el desplazamiento de cy es real (óptica o montaje de la cámara) y no un defecto de la calibración. No es una prueba: hay una inclinación de la cámara sin medir.

**Montaje de ensayo (desde el 02/12):** dron sobre la mesa con la lente a 93 cm del suelo. Marcador sobre la silla, a 90° según la autora, con el centro a 93 cm del suelo (cuerda horizontal a 71 cm del suelo y a 22 cm del centro del marcador). Falta: la distancia horizontal entre la lente y el plano del marcador, y el lado real medido del cuadrado negro.

## 2.2 / 2.3 Detección y precisión de la distancia, marcador frontal y estático (02/12/2026)

**Montaje:** el de 2.1, mejorado por la autora antes de la sesión. Lente fija a 93 cm del suelo; marcador de 35,8 cm (lado del cuadrado negro medido por la autora) sobre la silla, centrado y paralelo a la mesa. Distancias horizontales medidas con cinta, de la lente al cartón. Rango posible en la habitación: 71–140 cm.

**Método:** `herramientas/f2_grabar.py` (vídeo FFV1 sin pérdidas, 640×480, ≈10 s por posición, 0 lecturas fallidas en las 6 tomas) → `procesar_offline.py` sin modificar (calibración actual, lado 35,8 cm, ID 0). Resultados en `resultados/fase2/grab_d*.{avi,csv}` y `resultados/fase2/proc_grab_d*/registro.csv`.

| Real (cinta) | Frames | Detección / válidos | Z mediana | Desv. típica | Error | Error % | MRE mediano |
|---|---|---|---|---|---|---|---|
| 71,0 | 302 | 100 % / 100 % | 74,6 | 0,03 | +3,6 | +5,1 % | 0,89 px |
| 80,0 | 300 | 100 % / 100 % | 83,8 | 0,04 | +3,8 | +4,7 % | 1,03 px |
| 93,0 | 300 | 100 % / 100 % | 97,7 | 0,05 | +4,7 | +5,1 % | 0,99 px |
| 110,0 | 300 | 98,7 % / 98,7 % | 114,9 | 0,08 | +4,9 | +4,5 % | 0,70 px |
| 125,0 | 301 | 100 % / 100 % | 131,0 | 0,07 | +6,0 | +4,8 % | 0,30 px |
| 140,0 | 301 | 100 % / 100 % | 146,5 | 0,12 | +6,5 | +4,6 % | 0,29 px |

(distancias en cm; a 110 cm, 4 fotogramas sin detección, `ARUCO_NO_DETECTADO`)

**Resultados:**
- **Detección:** prácticamente continua en 71–140 cm, de frente y con el marcador quieto. Sin rechazos por MRE, salto ni rango.
- **Error sistemático proporcional:** Z = 1,042·real + 0,55 cm; con un ajuste proporcional, Z = **1,047·real**, con un residuo máximo de 0,31 cm. **El programa sobreestima la distancia un ≈4,7 %** de forma constante en todo el rango.
  - La sobreestimación del +11–17 % de MEJORANDO TFG (2.0) no se reproduce con este montaje; la diferencia queda sin explicar.
- **Ruido estático muy bajo:** desviación de 0,03–0,12 cm. Crece con la distancia, pero queda muy por debajo del umbral de salto de 40 cm.
- **Posición lateral y vertical:** x ≈ 5 cm, constante (el marcador está algo desplazado). y crece de 3 a 8 cm con la distancia, ≈2,5–3,2°: compatible con una ligera inclinación de la cámara o del marcador.

**Interpretación (hipótesis, no demostrada):**
- Un error proporcional y casi sin término constante indica un **factor de escala**: o una focal de calibración ≈4,7 % mayor que la real, o un lado efectivo del marcador distinto de 35,8 cm.
- Con el lado medido, la calibración es la candidata principal, coherente con su escasa cobertura (2.0).
- Un desplazamiento del centro óptico respecto al cristal de la lente daría un error constante, que aquí apenas aparece (+0,55 cm).

**Consecuencia para el control:** con la consigna de AUD-05 (80 cm), el dron se detendría a ≈76,4 cm reales. El efecto es pequeño, pero sistemático. Corregirlo (recalibrar o aplicar un factor) se decide en 2.5.

**Límites:**
- Una sesión, un montaje y una iluminación; marcador frontal y estático; cámara fija en la mesa, sin vibración ni movimiento.
- La distancia máxima de detección no se alcanza en la habitación (≥ 140 cm).
- La exactitud de la cinta y la perpendicularidad dependen de la colocación manual (≈±0,5–1 cm).

### Cobertura de la calibración del 05/10/2026 (análisis de la grabación de pantalla)

Fuente: `10. Anexos/Grabación FASE 1.3 AJEDREZ 2026-10-05 145205.mp4` (1918×1024, 30 FPS, 4 min 19 s; grabación de pantalla, no se ha copiado al proyecto). Se recortó el área de imagen de la ventana de OpenCV, se reescaló a 640×480 y se buscó el tablero 9×6 en 1 de cada 6 fotogramas. Se detecta en 296 de 1296. No se pudieron identificar las 20 fotos guardadas, así que el análisis describe **dónde se mostró el tablero durante toda la sesión**, no exactamente las fotos usadas. Mapa: `resultados/fase2/cobertura_calibracion_20261005.png`.

| Zona de la imagen | Cubierta alguna vez |
|---|---|
| Centro | 77 % |
| Borde superior / esquinas superiores | 74 % / 37–43 % |
| **Mitad inferior, esquinas y borde inferior** | **0 %** |
| Total | 47 % de la imagen |

- El tablero ocupó como máximo el 14 % de la imagen (mediana del 9 %).
- **La mitad inferior de la imagen nunca tuvo tablero.** La distorsión, el centro óptico (cy) y la focal quedan mal determinados en esa zona.
- Es coherente con cy = 276,8, desplazado hacia la zona sin datos, y con el error de escala del +4,7 % de 2.3. Esto refuerza la hipótesis de calibración deficiente, pero no la demuestra: la comprobación es recalibrar y reprocesar los vídeos `grab_d*` ya grabados.
- Limitación: la detección sobre una grabación de pantalla con anotaciones puede perder posiciones. Que el borde inferior no aparezca en ningún fotograma es, aun así, un resultado robusto.

**Sobre la explicación anterior ("1 píxel de diferencia"):**
- A 93 cm el lado del marcador mide ≈122 px, así que 1 px equivale a ≈0,8 cm. El error observado (+4,7 cm) son ≈6 px.
- Un error de cuantización sería aleatorio y no proporcional. El ruido medido (0,05 cm) muestra precisión subpíxel.
- No explica el sesgo observado.

### Recalibración (02/12/2026, tarde)

Herramienta: `herramientas/f2_calibrar.py`. Tablero de 9×6 esquinas interiores con cuadros de 2,5 cm, pegado a un soporte rígido y con la luz encendida. Las fotos se guardan, y `calibracion_runcam.npz` no se ha modificado.

**Incidencia de la herramienta, corregida.** La primera ejecución dio un RMS de 3,4 px. La causa fue que `cornerSubPix` tenía una ventana fija de 11×11. En tableros pequeños en la imagen, con cuadros de unos 10 px, la búsqueda abarcaba los cuadros vecinos y las esquinas se desplazaban hacia el centro de los cuadros (comprobado visualmente). Ahora la ventana es el 40 % del lado del cuadro. Las mismas fotos, recalculadas con `--desde`, dan:

| Sesión | Fotos | RMS | fx | fy | cx | cy |
|---|---|---|---|---|---|---|
| Antigua (05/10/2026) | ? | ? | 315,7 | 321,4 | 335,3 | 276,8 |
| A `calib_20261202_165822` | 35 | 0,39 px | 305,8 | 313,8 | 348,5 | 238,5 |
| B `calib_20261202_164615` | 14 | 0,40 px | 304,7 | 311,4 | 341,4 | 246,1 |

- **Cobertura de A** (fotos por zona, de arriba abajo): 6/10/6, 10/20/12, 5/11/6. La mitad inferior ya está cubierta.
- **Repetibilidad:** las dos sesiones, hechas de forma independiente, coinciden en la focal con menos del 1 % de diferencia.

**Reprocesado de los 6 vídeos `grab_d*`**, sin grabarlos de nuevo. Mediana de Z; ruido (desviación típica) entre 0,03 y 0,09 cm.

| Real (cm) | Calibración antigua | Calibración A | Calibración B |
|---|---|---|---|
| 71 | 74,6 (+5,1 %) | 71,8 (+1,1 %) | 71,6 (+0,9 %) |
| 80 | 83,8 (+4,7 %) | 80,7 (+0,9 %) | 80,5 (+0,6 %) |
| 93 | 97,7 (+5,1 %) | 94,2 (+1,3 %) | 94,0 (+1,1 %) |
| 110 | 114,9 (+4,5 %) | 110,9 (+0,9 %) | 110,6 (+0,6 %) |
| 125 | 131,0 (+4,8 %) | 126,5 (+1,2 %) | 126,2 (+0,9 %) |
| 140 | 146,5 (+4,6 %) | 141,5 (+1,0 %) | 141,1 (+0,8 %) |

**Conclusión (observado y calculado):**
- El sesgo de +4,7 % se debía principalmente a la calibración antigua.
- Con la calibración nueva baja a entre +0,6 % y +1,3 % (≤ 1,5 cm). Con la consigna de 80 cm, el dron pararía a unos 79,3 cm en lugar de 76,4 cm.
- El residuo de alrededor del 1 % está dentro de la incertidumbre de la medida con cinta y del lado del marcador (±0,3 cm sobre 35,8 cm ≈ ±0,8 %), así que no se atribuye a nada más.
- **Pendiente (2.5):** decidir si se adopta A como calibración oficial, sustituyendo `calibracion_runcam.npz` con copia de seguridad. Requiere la aprobación del usuario.

**Decisión (02/12/2026, aprobada por el usuario):** se adopta la calibración A como oficial.
- `calibracion_runcam.npz` contiene ahora la calibración A (SHA `fa1d5267…`).
- La calibración antigua (SHA `929a1803…`) se conserva como `calibracion_runcam_mejorandotfg.npz`, en el proyecto y en `10. Anexos`.
- `percepcion.cargar_calibracion` la carga correctamente.
- AUD-05 y `percepcion.py` leen el archivo por su nombre y solo usan `mtx` y `dist`, así que no ha hecho falta cambiar el código.

## 2.2 / 2.3 Marcador girado y desplazado hacia los bordes (02/12/2026)

**Montaje y método.**
- Montaje: el de 2.2/2.3, con la cámara fija. Las tomas son `grab_a15/a30/a45/bizq/bder_*`, procesadas con la calibración oficial nueva (`proc_grab_*`).
- **Medido por el usuario:**
  - Ángulos con la orientación de la silla: inicial 11°, luego 26°, 41° y 56°. Son giros relativos de 15°, 30° y 45°.
  - Desplazamiento lateral, medido desde la ventana: inicial 72 cm; `bizq` 33 cm (39 cm a la izquierda); `bder` 174 cm (102 cm a la derecha).
- El ángulo estimado es el giro de la normal del marcador alrededor del eje vertical de la cámara, calculado a partir de rvec.

| Toma | Detección | Z (cm) | x (cm) | Ángulo estimado | Ruido de Z (desv. típica, cm) | MRE (px) |
|---|---|---|---|---|---|---|
| a15 | 284/301 (94 %) | 90,7 | +8,4 | −12,2° | 0,04 | 1,01 |
| a30 | 294/301 (98 %) | 87,0 | +9,9 | −28,1° | 0,04 | 0,94 |
| a45 | 300/300 | 85,9 | +12,0 | −42,4° | 0,06 | 0,15 |
| bizq | 300/300 | 93,7 | −45,5 | +1,1° | 0,19 | 0,32 |
| bder | 289/300 (96 %) | 96,8 | +96,0 | +4,3° | 0,51 | 0,27 |
| ref. d093 (mañana) | 300/300 | 94,2 | +0,7 | +2,8° | 0,04 | — |

Todos los fallos son `ARUCO_NO_DETECTADO`.

**Ángulo (calculado).**
- Los incrementos entre tomas no dependen de la posición inicial: 15,9° de a15 a a30 y 14,3° de a30 a a45, frente a 15° medidos.
- Si se toma como inicio la orientación de la mañana (+2,8°), los giros totales salen 15,0°, 30,9° y 45,2°.
- La orientación inicial de la tarde no se grabó, así que esta última comparación es **plausible, no verificada**.

**Z con giro: no validada.**
- Z baja de 90,7 a 85,9 cm.
- Al girar la silla, el centro del marcador se desplaza (x pasa de +8 a +12 cm), y la distancia real al centro no se volvió a medir en cada toma.
- Solo queda demostrado que la detección (≥ 94 %) y el ruido (≤ 0,06 cm) se mantienen hasta 45°.

**Desplazamiento lateral (calculado).**
- Separación entre `bizq` y `bder`, independiente del punto de partida: estimada 141,5 cm, medida 141 cm (174 − 33).
- Si se toma como inicio x ≈ −6,6 cm, cada desplazamiento coincide con lo medido con menos de 1 cm de diferencia. El inicio de la tarde no se grabó.

**Bordes.**
- `bder`: el marcador ocupa los píxeles x 551–602, a 38 px del borde derecho; es un caso de borde real. Resultado: Z 96,8 cm frente a 93 cm medidos en profundidad (+3,8 cm, +4 %); ruido 0,51 cm; 4 % de fotogramas sin detección.
- `bizq`: la pared y la cortina impidieron desplazarlo más. El marcador ocupa los píxeles x 170–263, así que **no** está en el borde y se considera zona intermedia: Z 93,7 cm (+0,7 cm).

**Conclusión:**
- La detección es robusta hasta 45° de giro y hasta el borde de la imagen.
- La Z es precisa en el centro y en la zona intermedia (alrededor del 1 %), pero **en el borde lateral sobrestima unos 4 cm**, con más ruido.
- Para el control esto es relevante solo si el marcador se sale mucho del centro. AUD-05 ya centra el marcador; el umbral de tolerancia se decidirá en 2.5.
- Pendiente opcional: borde izquierdo real y Z con giro midiendo la distancia al centro. No es imprescindible.

### Repetición v2 (02/12/2026, noche)

**Montaje y medidas.** La mesa se desplazó y quedó fija durante todas las tomas. Se usa la última toma de cada etiqueta.
- **Medido por el usuario:**
  - Brújula del iPhone: a00v2 23°, a15v2 38°, a30v2 53°, a45v2 68°.
  - Distancia de la lente al centro del marcador, comprobada con cinta: 93 cm en cada toma con giro.
  - bizqv2: de 144 a 37 cm de la ventana, es decir, 107 cm a la izquierda.

| Toma | Detección | Z (cm) | Distancia 3D (cm) | x (cm) | Giro estimado | Desv. típica de Z (cm) |
|---|---|---|---|---|---|---|
| a00v2 | **13/300 (4 %)** | 95,5 | 96,0 | +1,5 | 0,0° | 0,05 |
| a15v2 | 201/300 (67 %) | 94,6 | 95,1 | +4,2 | −14,9° | 0,04 |
| a30v2 | 266/300 (89 %) | 94,9 | 95,5 | +4,9 | −19,3° | 0,05 |
| a45v2 | 164/300 (55 %) | 94,1 | 94,9 | +7,9 | −33,2° | 0,89 |
| bizqv2 | 289/294 (98 %) | 101,0 | 148,3 | −107,9 | +0,3° | 0,13 |

**1. Pérdida de detección por brillos (observado).**
- El marcador está forrado con plástico o cinta. Con la luz del techo encendida, el plástico produce reflejos y franjas sobre la imagen.
- En la toma de frente, el reflejo va directo a la cámara: se detecta el 4 % de los fotogramas y hay 26 candidatos rechazados en un fotograma de ejemplo. Al girar el marcador, el reflejo se aparta y la detección sube (67 % y 89 %).
- En a45v2, además, hay **interferencia de vídeo analógico** visible: líneas rotas y color alterado.
- → Para 2.4 y 2.5: un marcador brillante con luz cenital es una causa real de pérdida. Recomendación operativa: **marcador mate, sin plastificar**.

**2. Z con giro, ahora con la distancia medida.**
- Para el mismo valor medido (93 cm), la distancia 3D estimada se mantiene entre 94,9 y 96,0 cm con giros de 0° a 33°. **El giro no altera Z más de 1 cm.**
- El valor absoluto sale entre 2 y 3 cm por encima de lo medido, frente al +1,3 % de la mañana. La diferencia cabe en la incertidumbre de medir con cinta desde la lente hasta el centro del marcador (observado y calculado).

**3. Ángulos: la brújula no concuerda en a30 y a45.**
- La brújula indica 15°, 30° y 45°; solvePnP estima 14,9°, 19,3° y 33,2°.
- Un método independiente, la relación ancho/alto del marcador en la imagen (normalizada por a00v2), también indica giros menores que los de la brújula: ~10°, ~14° y ~27°. Es un método aproximado.
- Causa probable: la brújula del iPhone se desvía junto a la silla, que tiene partes metálicas. **No hay referencia fiable para validar la precisión del ángulo en esta repetición.** En la sesión de la tarde los incrementos sí coincidieron (15,9° y 14,3° frente a 15°).

**4. Borde izquierdo real** (marcador en los píxeles x 86–132).
- Desplazamiento lateral: estimado 109,4 cm (−107,9 − 1,5) frente a 107 cm medidos (+2,2 %).
- Z: 101,0 cm frente a 93 cm (+8 cm, +8,6 %), con el marcador a unos 49° del eje.
- Junto con bder (+3,8 cm a unos 45°), **el error de Z crece fuera del eje**.
- Parte de este error podría deberse a que la línea de 93 cm no esté exactamente paralela al frente de la cámara: 4° de desviación sobre 107 cm suponen unos 7 cm. No se puede separar con estos datos.

## 2.4 Pérdida del marcador (02/12/2026, análisis sin cámara)

Fuentes:
- los registros de `procesar_offline` de las 17 tomas de 2.2 y 2.3 (estáticas, 10 s a 30 FPS);
- el registro de C3 (`c3_opencv_20261130_231541.csv`, 170 s con cortes de vídeo provocados).

### Qué hace AUD-05 ante la pérdida (código, líneas 410–447)
- **En CONTROL_ACTIVO**, un solo fotograma no válido enclava EMERGENCIA con la causa `PERDIDA_VISION_EN_CONTROL`. La tolerancia es cero.
- `TIMEOUT_EMERGENCIA_S = 0.5` existe, pero solo se usa como vigilante de pausa del ciclo, no como tolerancia a la pérdida.
- **Para entrar en control** hacen falta 10 fotogramas válidos consecutivos, con huecos ≤ 0,25 s. Un falso positivo aislado no puede iniciar el control.
- **Filtros por fotograma:** ID objetivo; MRE ≤ 8 px; 20 ≤ Z ≤ 250 cm; salto de Z ≤ 40 cm respecto al valor anterior.

### Cómo se pierde el marcador en la práctica (observado)

| Toma | Válidos | Huecos | Hueco máximo (fotogramas) | Huecos de 1 fotograma |
|---|---|---|---|---|
| d071–d140 (frontales, sin brillo) | 99–100 % | 0–2 | 3 | 1 |
| a15 / a30 / bder (tarde) | 94–98 % | 6–15 | 3 | 5–14 |
| a15v2 / a30v2 / a45v2 (con brillo o interferencia) | 55–89 % | 27–65 | 13 | 21–32 |
| a00v2 (brillo de frente) | 4 % | — | 53 | — |

La mayoría de las pérdidas son **huecos de 1 a 3 fotogramas (33–100 ms)**, incluso con el marcador quieto y bien visible.

### Efecto de la tolerancia (calculado)
Se ha simulado la regla de AUD-05 sobre las secuencias reales: con 10 válidos se entra en control, y si se superan N fotogramas perdidos seguidos se enclava la emergencia. La tabla indica cuántas veces se habría enclavado en 10 s.

| Toma | N = 0 (AUD-05 actual) | N = 1 | N = 3 (0,1 s) | N = 15 (0,5 s) |
|---|---|---|---|---|
| d110 | 2 | 1 | 0 | 0 |
| a15 | 9 | 1 | 0 | 0 |
| a30 | 4 | 1 | 0 | 0 |
| bder | 6 | 0 | 0 | 0 |
| bizqv2 | 4 | 1 | 0 | 0 |
| a30v2 | 13 | 6 | 0 | 0 |
| a15v2 | 3 | 2 | 2 | 0 |
| a45v2 | 2 | 2 | 1 | 0 |

- **Con la regla actual, el control se cortaría varias veces cada 10 s** en condiciones normales, y cada corte requiere la intervención del piloto, que debe mover SWC según A-10.
- Una tolerancia de 3 a 15 fotogramas eliminaría casi todos los cortes.
- Mientras dure la tolerancia, el controlador no debe usar una pose antigua: debe mantener la consigna a cero o la última velocidad decreciente. Esto se decide en 2.5.

### "Sin señal" frente a "sin marcador" (observado en C3)

| Tipo de fotograma | Media de gris | Desv. típica | Diferencia con el fotograma anterior | n |
|---|---|---|---|---|
| Imagen real | 123–125 | 66–68 | 2,5–7 | 2847 |
| Ruido por pérdida de vídeo | 25–30 | 46–54 | 30–33 | 2186 |

- Un umbral simple (media de gris < 60 **o** diferencia con el anterior > 20) separa ambos casos en todos los tramos de C3. Los únicos casos dudosos son fotogramas de transición sueltos.
- OpenCV entrega el ruido con `ret=True`, así que AUD-05 hoy lo trata como "sin marcador" y no como un fallo del enlace de vídeo.
- **Falsos positivos en ruido:** 8 detecciones, con los ID 17, 3, 37 y 24. **Ninguna es ID 0.** El ID 0 espurio de C3 (153,6 s) aparece en la transición al reconectar la batería.
- Ningún falso positivo se repite 10 fotogramas seguidos, así que no podrían iniciar el control. En control, un ID 0 espurio todavía tendría que pasar los filtros de MRE y de salto de Z.

### Otras causas de pérdida observadas
- Brillo del marcador plastificado con luz cenital (a00v2: 4 % de detección).
- Interferencia de vídeo analógico (a45v2).
- Marcador demasiado cerca, con arrugas o curvatura (C3).

### Pendiente para 2.5 (decisiones con aprobación del usuario; el código no se toca todavía)
- **D-1:** tolerancia a la pérdida en CONTROL_ACTIVO. Propuesta: 3 a 15 fotogramas (0,1–0,5 s), con un comportamiento seguro durante ese tiempo.
- **D-2:** detector de "sin señal de vídeo" (media de gris o diferencia entre fotogramas) para registrar la causa como fallo del enlace de vídeo.
- **D-3:** marcador mate, sin plastificar (requisito operativo).

### Prueba de oclusión y recuperación (02/12/2026, noche)

**Montaje.** Mesa en su posición inicial; marcador de frente a unos 93 cm; luz de techo encendida, porque sin ella no hay imagen. La mano pasa por delante del marcador hacia los 10 s y hacia los 20 s.

**Toma `grab_perd_..._200602`** (una toma anterior se descartó porque el receptor y el dron estaban desconectados): 839 de 899 fotogramas válidos (93 %).**
- Los huecos solo aparecen al pasar la mano: 11,3–12,5 s y 21,0–22,9 s.
- Cada paso de la mano se fragmenta en 4 a 6 huecos de 1 a 15 fotogramas (0,03–0,50 s), separados por detecciones válidas sueltas.

**Recuperación (observado):**
- La detección vuelve en el primer fotograma en que el marcador está libre, sin retraso adicional.
- El primer valor de Z tras cada hueco está a menos de 0,6 cm de los anteriores, con MRE de 0,25 a 0,8 px.
- Ninguna Z válida se aleja más de 2,4 cm de la mediana (94,9 cm) en toda la toma. La oclusión parcial **no produjo medidas válidas erróneas**: los fotogramas tapados se rechazan como `ARUCO_NO_DETECTADO`.

**Efecto en D-1 (calculado).** El hueco más largo, 15 fotogramas (0,50 s), queda justo en el límite de una tolerancia de 0,5 s. Una oclusión deliberada de la mano debe seguir provocando la salida del control. Por tanto, la tolerancia debe cubrir los huecos de 1 a 3 fotogramas observados en estático y no oclusiones de medio segundo. **Propuesta para 2.5: alrededor de 0,2 s (6 fotogramas).**

## 2.5 Decisiones (02/12/2026, aprobadas por el usuario)

El código no se modifica en la Fase 2. Las decisiones se implementan en la Fase 3 y se verifican en la 4 y la 6.

| Id | Decisión | Justificación (datos de la Fase 2) |
|---|---|---|
| D-0 | Calibración nueva adoptada (SHA `fa1d5267…`) | El sesgo de Z baja de +4,7 % a alrededor de +1 % (2.3) |
| D-1 | **Tolerancia a la pérdida en CONTROL_ACTIVO = 0,5 s (15 fotogramas).** Durante el hueco se ordena velocidad 0. Si se supera, se enclava EMERGENCIA, como ahora. Al recuperar la visión, el control sigue, porque los filtros MRE, rango y salto siguen activos | Con tolerancia 0: entre 2 y 13 cortes cada 10 s en estático. Con 0,5 s: 0 cortes en todas las tomas. El vuelo real añade vibración del F450, turbulencia cerca de la pared y arrugas del marcador, por lo que se esperan más huecos que en estático. A 0,30 m/s como máximo, en 0,5 s el dron recorre ≤ 15 cm aunque no frenase, frente a 80 cm de margen |
| D-2 | **Detección de pérdida de vídeo:** media de gris < 60 o diferencia con el fotograma anterior > 20 → motivo `PERDIDA_VIDEO`, y se descartan las detecciones de ese fotograma. Cuenta como pérdida dentro de D-1 | C3: separación completa entre imagen (124 / 3) y ruido (28 / 31). Los 8 falsos positivos aparecieron en fotogramas de ruido |
| D-3 | Marcador sin plastificar ni satinar, plano y sin arrugas, sobre soporte rígido. Se reimprimirá; mientras tanto se usa el actual. La luz cenital no debe reflejarse de frente sobre el marcador | a00v2: 4 % de detección por el brillo. C3: arrugas y curvatura rompen el contorno |
| D-4 | `percepcion.py` es la implementación de referencia, y AUD-05 debe usarla en lugar de su copia (cierra RQ-47) | Todas las medidas de la Fase 2 se hicieron con `percepcion.py`, que además tiene pruebas automáticas |
| D-5 | **Z válida solo si el centro del marcador está a ≤ 25° del eje óptico** en horizontal (atan(x/z)). Fuera de ese margen, el fotograma cuenta como pérdida (D-1) | 26° → +0,7 %; 45° → +4 %; 49° → +8,6 %. A 80 cm, 25° equivalen a ±37 cm de desplazamiento lateral, holgado para una aproximación frontal |

### Notas para la implementación en la Fase 3 (observado en el código)
- **D-1 está acoplada a la publicación de la pose al EKF.** `PublicadorVisionExterna.publicar` (líneas 981–988) reinicia el historial si pasan más de `TIMEOUT_POSE_EXTERNA_S = 0.25` s entre envíos. Con eso, el recuento de poses vuelve a cero y se retira la disponibilidad, lo que enclavaría `DISPONIBILIDAD_PERDIDA_EN_CONTROL` a los 0,25 s. Ambos tiempos deben ajustarse juntos.
- **D-1, comportamiento durante el hueco.** La velocidad 0 en GUIDED es una orden activa de frenar y mantenerse. Durante el hueco, el EKF no recibe la pose visual y estima solo con la IMU, lo que es aceptable durante décimas de segundo. Debe comprobarse en SITL (Fase 4).
- **D-4.** AUD-05 conserva escrita en el código la calibración antigua (`MTX_RUNCAM_CALIBRADA` y `DIST_RUNCAM_CALIBRADA`, líneas 102–110). Se usa como respaldo y en las pruebas internas, pero no al cargar el `.npz`, porque `verificar_correspondencia_runcam=False` y `EXIGIR_NPZ_DESDE_DISCO=True`. Hoy no afecta al vuelo; debe retirarse o actualizarse al aplicar D-4.

**Estado de la Fase 2:** cerrada. Queda pendiente reimprimir el marcador (D-3).
