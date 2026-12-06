# Preparación de la prueba final en la instalación (Fase 5)

Lista práctica de todo lo que hay que hacer y tener en cuenta al ir a la sala del vuelo final. Recoge los resultados de la Fase 4 (`AUDITORIA_04_PRUEBAS_REPRODUCIBLES.md`).
- La Fase 5 la completará con lo que se decida allí.
- Las marcas **[PROP]** son propuestas todavía sin aprobar.
- Las marcas **[DEC]** son decisiones ya tomadas.

Creado el 06/12/2026, al cerrar la Fase 4.

---

## 1. Material
- [ ] Dron F450 con las **hélices aparte**: no se montan hasta el momento del vuelo.
- [ ] Baterías 3S **cargadas**, más una de repuesto.
- [ ] Emisora FS-i6X con pilas cargadas.
- [ ] Portátil con su cargador; cable USB de la Pixhawk.
- [ ] Receptor de vídeo Skydroid (USB-C). Sus antenas siempre **en «V» hacia arriba**.
- [ ] Marcador ArUco **ID 0, de 35,8 cm de lado**, impreso plano y sin arrugas, con su margen blanco. Cinta para fijarlo.
- [ ] Metro, cinta de carrocero para marcar el suelo y nivel (opcional).
- [ ] Este documento y `AUDITORIA_04` a mano.

## 2. Estado de la placa que debe encontrarse (comprobar en Full Parameter List)
| Parámetro | Valor | Origen |
|---|---|---|
| `VISO_TYPE` | 1 | R-10 |
| `VISO_DELAY_MS` | 120 | A4 + B3 |
| `VISO_VEL_M_NSE` | 0,2 | B3 |
| `EK3_SRC1_POSXY` / `VELXY` / `VELZ` | 6 / 6 / 6 | Sesión B |
| `EK3_SRC1_POSZ` | 1 (barómetro) | A-12 [DEC] |
| `EK3_SRC1_YAW` | 6 (visión) | A-12 [DEC] |
| `EK3_SRC_OPTIONS` | 0 | Sesión B |
| `LOG_DISARMED` | 0 | Los registros se graban solos al armar |

**Por decidir en la Fase 5, antes de volar [PROP]:**
- `ARMING_CHECK` (hoy 0; propuesta 786430);
- `FS_EKF_ACTION` (hoy 1 = aterrizar; alternativa 2 = ALT_HOLD);
- `GUID_OPTIONS`;
- RTL en CH7 (`RC7_OPTION` 4; A-13: en interior no hay RTL posible);
- batería: R-37 y R-53.

**Comprobar** a qué modo corresponde cada posición del SWC en la placa real (`FLTMODE1..6`). El `.param` del 25/11 da: arriba = STABILIZE, centro = ALT_HOLD, abajo = GUIDED. **No es igual que en el SITL**, donde arriba era LOITER.

## 3. Montaje en la sala
1. **Marcador:**
   - en la pared, plano y vertical;
   - **centro exactamente a 1,50 m del suelo**: es lo que asume AUD-05 (`ALTURA_CENTRO_ARUCO_M`). Si no puede ser 1,50, hay que cambiar el código, con aprobación;
   - con luz uniforme, sin brillos ni reflejos sobre él;
   - pared sin otros marcadores.
2. **Punto de despegue:**
   - en el suelo, frente al marcador y centrado;
   - referencia de la Fase 4: **1,20 m de la pared a la lente**; objetivo, 80 cm;
   - el margen de seguridad frente a la pared se decide en la Fase 5 [PROP];
   - marca la posición y la orientación con cinta.
3. **Medidas para AUD-05** (variables de entorno, en metros):

   | Variable | Qué medir |
   |---|---|
   | `AUD05_RUMBO_NORMAL_PARED_DEG` | **180**, el convenio usado en el SITL y en el banco. Con `EK3_SRC1_YAW` = 6, el rumbo lo define la visión |
   | `AUD05_CAMARA_OFFSET_X_M` | Lente delante del centro del dron (banco: **0,105**) |
   | `AUD05_CAMARA_OFFSET_Y_M` / `_Z_M` | Lente a la derecha y por debajo del centro del dron (≈ 0 si están alineados; medir) |
   | `AUD05_EKF_ORIGEN_X_WALL_M` | Distancia de la pared al **centro** del dron en el punto de despegue |
   | `AUD05_EKF_ORIGEN_Y_WALL_M` | Desplazamiento lateral del centro del dron respecto al centro del marcador (0 si está centrado) |
   | `AUD05_EKF_ORIGEN_Z_WALL_M` | Altura del centro del dron sobre el suelo, posado |
   | `AUD05_CONEXION` | Por defecto `udpin:0.0.0.0:14550`, la WiFi del ESP8266 |

   Las confirmaciones `AUD05_HABILITAR_VUELO_AUTONOMO`, `_MAVLINK_CONFIG_VALIDADA`, `_VISION_EKF_VALIDADA`, `_MARCO_NED_VALIDADO`, `_EXTRINSECOS_CAMARA_VALIDADOS` y `_EKF_FUSION_CONFIRMADA` se ponen a 1 **solo después** de comprobar lo de los apartados 4 y 5.
4. **Portátil** fuera de la zona de vuelo, a ≥ 1,5–2 m del dron.

## 4. Comprobaciones en la sala, sin hélices
1. **Brújula (solo verificación; el rumbo ya no depende de ella):**
   - el portátil fijo a ≥ 1,5–2 m;
   - en cada posición, **15 s quieto** antes de anotar el rumbo y `magfield` (pestaña Status);
   - posiciones como en A3: punto de despegue mirando a la pared, giros de 90°, 1 m a la izquierda y a la derecha, a 40 cm de la pared.
   - Si sale estable (pocos grados), se documenta como alternativa, sin reabrir A-12 salvo un motivo concreto.
2. **Imagen y detección** con `herramientas/f4_banco_vision.py`, el dron en el punto de despegue y la batería conectada **poco tiempo**:
   - «validas seguidas» debe subir sin parar;
   - Z debe coincidir con el metro (±2–3 cm);
   - la luz de la sala no debe provocar pérdidas.
   - Comando de ejemplo (cambiar las medidas): `--conexion COM3 --rumbo-pared 180 --offset-camara 0.105 0 0 --origen X 0 Z`.
3. **Enlace WiFi:** comprobar que el ESP8266 conecta bien desde donde estará el portátil.

## 5. Orden el día del vuelo
1. **Calentar la placa por USB ≥ 15 min, con la batería desconectada** (B4). Así el barómetro se estabiliza sin calentar el emisor de vídeo.
2. Emisora encendida; dron en la marca del suelo, mirando al marcador.
3. **Conectar la batería poco antes de volar.** Con ~15 min de batería en tierra, la imagen se degradó (B4, 1.er intento).
4. Arrancar AUD-05 con el dron posado viendo el marcador. Comprobar:
   - «EKF3 IMU0 is using external nav data» y «yaw aligned»;
   - **≥ 20 s de visión publicada sin cortes antes de armar**: el EKF tarda ~10 s en converger (B4);
   - los 10 fotogramas válidos de AUD-05 no cambian.
5. Montar las hélices y seguir el procedimiento de vuelo de la Fase 5:
   - despegue en ALT_HOLD;
   - GUIDED con el SWC;
   - salida por ALT_HOLD.
6. **Reglas del piloto [DEC]:**
   - en EMERGENCIA o ante una pérdida de marcador de más de 1–2 s, **tomar el mando enseguida** (SWC al centro = ALT_HOLD);
   - **no cerrar AUD-05 ni otras herramientas con el dron en el aire**.
7. Grabar la pantalla y el vuelo. Al terminar, descargar el registro de la placa y guardar todo **fuera del repositorio** (`PRUEBAS CON CLAUDE!` / `resultados/`).

## 6. Lo que se sabe del comportamiento (para no sorprenderse)
- **Pérdida corta del marcador (≤ 0,5 s):** se tolera sola, con orden 0 (D-1).
- **Pérdida más larga:** EMERGENCIA enclavada, orden 0 y deriva.
  - Banco, dron quieto: 6–26 cm a los 5 s. En vuelo, más.
  - Sin visión, a los ~7 s el EKF deja de tener posición horizontal, y la placa aplica `FS_EKF_ACTION`.
- **Giros de más de 25° respecto al marcador:** AUD-05 no publica (D-5).
- **Altura:** el barómetro deriva al calentarse (~2,5 m en 10 min) y luego se estabiliza. Con la placa caliente, ≤ 0,3 cm/s: ~5 cm en una aproximación de 15 s. Fría, hasta 1,2 cm/s: ~20 cm.
- **Pendiente de comprobar:** si ArduCopter reinicia la referencia de altura al armar.
