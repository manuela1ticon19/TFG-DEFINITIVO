# Análisis del hardware inicial del TFG y sustitución de un componente

## 1. Contexto y punto de partida

Este documento describe la plataforma física de dron de la que se partía inicialmente para desarrollar el Trabajo de Fin de Grado (TFG). Se trata de un cuadricóptero construido sobre un chasis F450, con una controladora Pixhawk y los subsistemas de propulsión, alimentación, comunicaciones, control manual y vídeo FPV. La plataforma original no debe confundirse con el sistema autónomo que se pretende desarrollar e integrar durante el TFG: el hardware constituye la base experimental sobre la que se realizarán las modificaciones, programación, pruebas y validaciones.

La finalidad prevista del proyecto está relacionada con el vuelo y la navegación en interiores, donde el posicionamiento GPS convencional no es fiable o no está disponible, y con la incorporación de capacidades de percepción y control asistidas por visión artificial y software externo.

## 2. Arquitectura general de la plataforma inicial

El dron se organiza en varios subsistemas interconectados:

- **Estructura mecánica:** chasis F450 y brazos que sostienen los motores y la electrónica.
- **Propulsión:** cuatro motores brushless y sus variadores electrónicos de velocidad (ESC), con hélices asociadas.
- **Control de vuelo:** controladora Pixhawk, que recibe información de sensores y órdenes de control y genera las señales para los motores.
- **Distribución y suministro de energía:** batería LiPo, Power Module y placa o sistema de distribución de potencia (PDB).
- **Sensores y orientación:** unidad de sensores de la controladora y módulo GPS/compás externo.
- **Control manual y seguridad:** emisora FlySky, receptor RC y mecanismos de control manual o intervención.
- **Telemetría y vídeo:** enlace de telemetría, cámara FPV y transmisor de vídeo.
- **Sistema de desarrollo:** ordenador, Mission Planner y herramientas/software que se emplearían para programar, supervisar, procesar información y desarrollar las funciones del TFG.

## 3. Componentes de partida

### 3.1. Chasis F450

El chasis F450 constituye la estructura mecánica del cuadricóptero. Sus cuatro brazos permiten montar los motores y distribuir el conjunto de electrónica, batería y sistemas auxiliares. La estructura también determina la disposición geométrica de los motores y la configuración de vuelo.

En el montaje descrito, los brazos rojos y blancos ayudan a identificar la orientación del dron. El chasis incluye una placa central de distribución de potencia (PDB) o una estructura de distribución integrada, según el montaje concreto.

### 3.2. Controladora de vuelo Pixhawk 2.4.8

La Pixhawk 2.4.8 es la unidad central de control de vuelo. Integra y procesa información de los sensores, ejecuta el firmware de vuelo y genera las órdenes de control que se envían a los variadores de los motores.

La controladora permite configurar la plataforma, calibrar sensores, comprobar salidas, seleccionar modos de vuelo y supervisar el estado del dron mediante software como Mission Planner. Es el elemento central de la arquitectura de control, pero no implica por sí sola que el dron disponga de navegación autónoma avanzada: esas capacidades requieren sensores, configuración y desarrollo adicional.

### 3.3. Motores brushless

La plataforma inicial utiliza cuatro motores brushless, identificados en la documentación como motores de la familia 2212. Estos motores proporcionan la fuerza de empuje necesaria para mantener el vuelo y realizar maniobras.

Cada motor está asociado a un ESC y a una salida de control de la Pixhawk. La correcta combinación de sentido de giro, posición, conexión de fases y hélice es esencial para que la configuración cuadricóptero funcione correctamente.

### 3.4. Variadores electrónicos de velocidad (ESC)

Los ESC regulan la energía eléctrica suministrada a cada motor brushless y traducen las órdenes de control recibidas en una actuación sobre la velocidad de giro. La plataforma cuenta con cuatro variadores, uno por motor. En este análisis no se atribuye a los ESC la avería que sufrió la plataforma: el componente dañado identificado es el módulo de radiotelemetría.

### 3.5. Placa de distribución de potencia (PDB)

La PDB distribuye la energía procedente de la batería a los distintos ESC. En el montaje F450 descrito, la distribución se realiza mediante conexiones de potencia y conectores, incluidos conectores XT60 en las ramas correspondientes.

La PDB no ejecuta la lógica de control de vuelo; su función es suministrar y distribuir energía. Su integridad, soldaduras, conexiones y capacidad de corriente son esenciales para evitar pérdidas de alimentación o fallos de propulsión.

### 3.6. Power Module

El Power Module conecta el suministro de la batería con la alimentación y la monitorización eléctrica de la controladora, según el modelo y montaje. Permite alimentar la Pixhawk y, cuando está equipado para ello, medir variables como tensión y corriente para que el sistema de control pueda supervisar el estado energético.

Debe distinguirse entre la función de suministro/monitorización del Power Module y la distribución de potencia hacia los ESC, que corresponde a la PDB o al cableado de distribución.

### 3.7. Batería LiPo

La plataforma utiliza una batería LiPo de 3 celdas (3S), con capacidad documentada de 4200 mAh. Es la fuente principal de energía del sistema.

La batería alimenta la cadena de propulsión y, a través del sistema de alimentación correspondiente, la electrónica. Su tensión, capacidad, estado de carga, conectores y capacidad de suministrar corriente son factores relevantes para la autonomía y la seguridad de las pruebas.

### 3.8. Módulo GPS y brújula externa

La plataforma incluye un módulo GPS basado en la familia u-blox NEO-M8N, con magnetómetro/brújula externa según el conjunto documentado. El GPS proporciona posicionamiento por satélite cuando existe recepción adecuada, mientras que la brújula aporta información sobre orientación magnética.

El GPS tiene limitaciones importantes en interiores. Aunque el posicionamiento por satélite no sea utilizable dentro de un edificio, la brújula externa puede seguir proporcionando orientación, siempre que esté correctamente instalada, conectada, calibrada y no sufra interferencias magnéticas. La disponibilidad de brújula no resuelve por sí sola la localización espacial indoor.

### 3.9. Receptor RC FlySky FS-iA6B

El receptor RC FlySky FS-iA6B recibe las órdenes enviadas por la emisora y las comunica a la controladora de vuelo. Se utiliza para el pilotaje manual, la selección de modos de vuelo y la posibilidad de intervención del piloto.

La existencia de control manual constituye una capa de supervisión y respaldo durante las pruebas, aunque su efectividad depende de la configuración del receptor, los modos de vuelo, el failsafe y las pruebas realizadas.

### 3.10. Emisora FlySky FS-i6X

La emisora FlySky FS-i6X permite al operador transmitir órdenes de pilotaje al receptor del dron. Se utiliza para control manual, configuración de entradas y, según la configuración, selección de modos o activación de funciones.

En el marco del TFG, el mando manual debe considerarse una vía de control y seguridad que convive con el desarrollo de funciones automatizadas, y no una prueba de que estas últimas estén ya implementadas.

### 3.11. Cámara FPV RunCam Nano 2

La RunCam Nano 2 es la cámara de vídeo embarcada que proporciona imágenes del entorno. Está destinada al sistema FPV y puede servir como fuente visual para el procesamiento de imágenes, dependiendo de la arquitectura de transmisión y procesamiento que se desarrolle.

La cámara por sí sola no ejecuta detección de obstáculos ni localización: esas funciones requieren procesamiento, algoritmos, calibración y una integración adecuada con el sistema de control.

### 3.12. Transmisor de vídeo TBS Unify

El TBS Unify es el transmisor de vídeo analógico (VTX) que permite transmitir la señal de la cámara FPV hacia un receptor o sistema de visualización. Forma parte del enlace de vídeo, no del enlace de control de vuelo.

Su funcionamiento requiere una antena compatible correctamente conectada y una instalación que permita disipar calor. La documentación de trabajo destaca expresamente la precaución de no energizar el transmisor sin antena.

### 3.13. Enlace de telemetría Wi-Fi (ESP8266, 2,4 GHz)

Tras la avería del sistema de radiotelemetría original de 433 MHz, este enlace fue sustituido por un módulo de telemetría Wi-Fi de 2,4 GHz basado en el microcontrolador ESP8266. El módulo está diseñado para integrarse con controladoras de vuelo de la familia Pixhawk/APM y utiliza MAVLink 2 como protocolo de comunicación. Su función es actuar como puente inalámbrico bidireccional entre la interfaz serie (UART) de la controladora y una conexión Wi-Fi.

El kit de actualización está compuesto, según la documentación, por la placa del microcontrolador, un adaptador para conectar una antena externa y una funda termorretráctil de aislamiento. El conjunto presenta un formato compacto (aproximadamente 60 × 40 × 10 mm) y una masa indicada de unos 30 g, lo que facilita su montaje en plataformas de tamaño reducido.

La arquitectura de red descrita es de tipo Punto de Acceso (Access Point, AP): el módulo genera su propia red inalámbrica, a la que puede conectarse directamente la estación de tierra, sin depender de una infraestructura de red externa. Esta configuración permite sustituir el enlace radioeléctrico de telemetría de 433 MHz por una conexión Wi-Fi para la comunicación de datos con la Pixhawk.

Este sistema de telemetría Wi-Fi debe diferenciarse del enlace RC de pilotaje manual y del sistema FPV de vídeo, ya que desempeñan funciones distintas. La sustitución documentada afecta al enlace de datos de telemetría, no a los sistemas de control manual o transmisión de vídeo.

### 3.14. Cableado, conectores y elementos auxiliares

El cableado y los conectores forman parte funcional de la arquitectura eléctrica. Incluyen conexiones de señal, cables de potencia, conectores XT60, conexiones trifásicas entre motores y ESC, cables de control hacia la Pixhawk y conexiones de sensores y periféricos.

El cableado y los conectores deben considerarse parte funcional del sistema, aunque no sean módulos electrónicos independientes.

## 4. Sustitución del enlace de telemetría de 433 MHz por telemetría Wi-Fi

### 4.1. Componente original y motivo del cambio

El enlace de telemetría original, basado en un módulo de radio de 433 MHz para la comunicación entre la Pixhawk y la estación de tierra, sufrió una avería. En lugar de mantener ese sistema, se sustituyó por un módulo de telemetría Wi-Fi basado en ESP8266 y con comunicación en la banda de 2,4 GHz.

### 4.2. Características del módulo sustituto

El nuevo módulo emplea MAVLink 2 y funciona como puente inalámbrico bidireccional entre la UART de la controladora de vuelo y Wi-Fi. El kit descrito incluye la placa del ESP8266, un adaptador para antena externa y material termorretráctil de aislamiento. La documentación señala unas dimensiones aproximadas de 60 × 40 × 10 mm y una masa de alrededor de 30 g.

### 4.3. Arquitectura de conexión Wi-Fi

El módulo funciona como Punto de Acceso (Access Point), generando una red Wi-Fi propia. De esta manera, el ordenador o estación de tierra puede conectarse directamente a la red generada por el módulo, sin necesidad de una infraestructura WLAN externa. El enlace sustituye el medio radioeléctrico de 433 MHz por Wi-Fi de 2,4 GHz, manteniendo la función de comunicación de datos de telemetría con la controladora, de acuerdo con la arquitectura descrita.

### 4.4. Distinción entre los sistemas de comunicación

- **Telemetría Wi-Fi (ESP8266, 2,4 GHz):** enlace de datos entre la Pixhawk y la estación de tierra, mediante UART y MAVLink 2 sobre Wi-Fi. Sustituye al módulo de 433 MHz averiado.
- **RC (FlySky):** enlace de pilotaje manual.
- **FPV (RunCam Nano 2 y TBS Unify):** captura y transmisión de vídeo.

La sustitución afecta al enlace de telemetría; no supone sustituir el sistema de pilotaje manual ni el enlace de vídeo FPV.

## 5. Software y herramientas asociadas al hardware

- **ArduPilot:** firmware de control de vuelo instalado/configurado en la controladora, según el desarrollo documentado.
- **Mission Planner:** estación de configuración, calibración, supervisión y prueba de la Pixhawk.
- **MAVLink:** protocolo de comunicación empleado en el ecosistema de control y telemetría, dependiendo de la integración.
- **Python y DroneKit:** herramientas previstas o utilizadas para interactuar programáticamente con la controladora, dependiendo de las fases de desarrollo.
- **OpenCV:** biblioteca de visión artificial para procesamiento de imágenes.
- **YOLOv8:** modelo de detección de objetos considerado para tareas de percepción, sujeto a implementación e integración.

Estos programas y frameworks se consideran parte del entorno de desarrollo del TFG. Su mención no debe interpretarse como que todas las funciones asociadas estaban implementadas y operativas en la configuración inicial.

## 6. Limitaciones de la plataforma inicial

La plataforma física de partida era un cuadricóptero convencional cuya controladora podía estabilizar y gestionar el vuelo de acuerdo con su firmware y configuración. Sin embargo, el proyecto de autonomía indoor requiere desarrollo adicional.

Entre las limitaciones relevantes se encuentran:

- Ausencia de posicionamiento GPS fiable en interiores.
- Necesidad de desarrollar o integrar métodos alternativos de percepción/localización.
- La cámara FPV no realiza procesamiento autónomo por sí misma.
- La telemetría Wi-Fi, el RC y el FPV son enlaces separados con funciones diferentes.
- La autonomía requiere algoritmos, integración, validación y pruebas, y no se deriva automáticamente del hardware existente.
- El módulo original de radiotelemetría de 433 MHz sufrió una avería y fue sustituido por un módulo Wi-Fi ESP8266 de 2,4 GHz; no se debe atribuir ese daño a los ESC ni al VTX FPV.

## 7. Resumen del inventario y estado

| Componente | Función | Estado descrito en la documentación |
|---|---|---|
| Chasis F450 | Estructura mecánica | Plataforma de partida |
| Pixhawk 2.4.8 | Control de vuelo | Plataforma de partida |
| 4 motores brushless 2212 | Propulsión | Motor 3 comprobado como funcional en diagnóstico |
| 4 ESC | Control de velocidad de los motores | Componentes de la plataforma de propulsión; no se atribuye aquí la avería documentada |
| PDB | Distribución de potencia | Parte del montaje F450 |
| Power Module | Alimentación/monitorización de la controladora | Parte del sistema eléctrico |
| LiPo 3S 4200 mAh | Fuente de energía | Batería de partida documentada |
| GPS/compás u-blox NEO-M8N | Posicionamiento y orientación | Limitado para posicionamiento indoor; brújula utilizable si está bien integrada |
| FlySky FS-i6X | Control manual | Sistema de control manual |
| FlySky FS-iA6B | Recepción de órdenes RC | Sistema de control manual |
| RunCam Nano 2 | Captura de vídeo | Cámara FPV de partida |
| TBS Unify | Transmisión de vídeo | VTX del sistema FPV |
| Telemetría Wi-Fi ESP8266 (2,4 GHz) | Comunicación de datos entre Pixhawk y estación de tierra mediante UART/MAVLink 2 sobre Wi-Fi | Sustituyó al módulo original de 433 MHz averiado; opera como Punto de Acceso (AP) según la documentación |
| Cableado y conectores | Interconexión eléctrica | Parte integral del montaje |

## 8. Síntesis del punto de partida del TFG

El TFG parte de una plataforma cuadricóptero F450 equipada con una controladora Pixhawk 2.4.8, cuatro motores brushless, cuatro ESC, sistema de distribución y alimentación, batería LiPo, GPS/compás, radio-control, telemetría y sistema FPV. Esta plataforma proporciona una base física de vuelo y experimentación sobre la que desarrollar funcionalidades de percepción, automatización y navegación en interiores.

Durante el desarrollo del proyecto, el módulo de radiotelemetría original de 433 MHz sufrió una avería y fue sustituido por un módulo de telemetría Wi-Fi basado en ESP8266, que opera en la banda de 2,4 GHz y utiliza MAVLink 2 como protocolo. Este módulo actúa como puente UART-Wi-Fi y genera una red propia en modo Punto de Acceso (AP), a la que puede conectarse la estación de tierra. Esta modificación representa una evolución de la plataforma y debe distinguirse de los enlaces RC de pilotaje y FPV de vídeo. El desarrollo de las capacidades autónomas del TFG debe situarse como una fase posterior de integración y experimentación sobre esta base física.


---

## 9. Actualización del inventario de hardware (25/11/2026)

Esta sección complementa el inventario anterior y corrige omisiones; no sustituye la verificación física de cada componente.

### 9.1 Controladora y firmware

- **Controladora:** Pixhawk 2.4.8 (denominación confirmada por la usuaria).
- **Firmware mostrado en Mission Planner:** ArduCopter V4.5.7; captura aportada de Mission Planner 1.3.83. La imagen es evidencia documental de la versión mostrada, pero la identificación debe registrarse como evidencia de la sesión y no como verificación independiente del binario.

### 9.2 Batería

- LiPo **3S1P**, 4200 mAh, 11,1 V nominales, 35C.
- Conectores XT60 de potencia y JST-XH de balanceo.
- La usuaria informa que las celdas están actualmente aproximadamente a 3,80–3,85 V por celda (estado de almacenamiento). Este dato es de estado actual y no es una entrada del programa de percepción/control; se documenta para el inventario y la revisión de configuración energética, no como dato que el código deba utilizar.
- Debe corregirse cualquier descripción o interpretación del `.param` que presuponga una batería 4S: la batería física documentada es 3S. Los parámetros deben contrastarse con la batería y el sistema de monitorización reales, sin inferir ni modificar valores automáticamente.

### 9.3 Receptor y sistema Skydroid de vídeo

Se incorpora al inventario el **sistema Skydroid**, cuya presencia ha sido confirmada por la usuaria y cuya imagen del receptor se ha aportado. La función exacta, modelo, conexión y recorrido de la señal de vídeo hasta el PC (receptor Skydroid, salida de vídeo, capturadora USB y dispositivo de captura/OpenCV) aún deben describirse con precisión a partir del modelo, conexiones y código. No se debe asumir que Python recibe directamente la imagen Skydroid, ni que la captura procede de una cámara USB conectada directamente al PC, hasta comprobarlo.

La RunCam Nano 2 es la cámara FPV embarcada documentada; el sistema de recepción/captura Skydroid se añade como subsistema distinto.

### 9.4 Conexión Wi-Fi del PC durante el trabajo con el dron

Durante la sesión prevista de trabajo con el dron, el PC se conecta a la red Wi-Fi **«DRONE»**, por lo que deja de disponer de acceso a Internet a través de esa conexión. La auditoría debe contemplar esta condición al planificar dependencias, documentación, fuentes, telemetría y captura de vídeo. No se presume que el enlace Wi-Fi «DRONE» sea también el enlace de vídeo: deben verificarse por separado los caminos de vídeo y telemetría.

### 9.5 Canales de la emisora

- **SWC: canal 5 (CH5)**, configurado en la emisora y comprobado visualmente por la usuaria mediante Mission Planner.
- **SWD: canal 6 (CH6)**, configurado y comprobado, pero **descartado para esta versión del sistema** por decisión de la usuaria. No se debe diseñar ni implementar lógica de autorización, rearme o confirmación que dependa de SWD.
- SWC es la señal de selección/solicitud de autonomía contemplada. Su significado exacto, lectura por software y transiciones deben auditarse en el código y en pruebas controladas; esta ficha de hardware no demuestra que el AUD-05 lea CH5.

### 9.6 GPS

El GPS continúa físicamente instalado, según confirmación de la usuaria. No se debe describir la plataforma como si el GPS hubiera sido retirado. Debe investigarse qué fuentes de navegación y estimación utiliza realmente el EKF en la configuración actual, sin presuponer que la operación prevista sea exclusivamente sin GPS.

### 9.7 Calibración de la RunCam

La calibración de cámara existente corresponde a una RunCam y se realizó mediante tablero de ajedrez, considerando distorsión de lente/«ojo de pez». El archivo `calibracion_runcam.npz` se fecha **05/10/2026** (no 25/11/2026); contiene la calibración existente. El resultado de reproyección medio informado en el registro/documentación de la prueba es **0,3341 px**, pero no está almacenado como metadato dentro del NPZ. La grabación de pantalla de la sesión y otros vídeos de pruebas se conservan fuera de la carpeta actual del proyecto; se revisarán cuando se repita/valide el procedimiento, sin incorporarlos ahora al repositorio. No se debe recalibrar ni modificar `mtx`/`dist` por iniciativa propia.

### 9.8 Identificación y límites de evidencia

Los datos anteriores son información aportada por la usuaria o capturas/documentos. No sustituyen la inspección física, la lectura de parámetros desde la controladora ni la comprobación del recorrido de vídeo y telemetría. Las discrepancias se registrarán explícitamente.
