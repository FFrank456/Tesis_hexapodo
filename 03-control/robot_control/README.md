# robot_control — control del hexápodo desde la PC (28-nov)

Une `pata_MOD_DRV/dashboard/pata_dashboard.html` (una pata por USB) y `prueba_can/robot_dashboard.html` (robot por la maestra). La **PC calcula todo**: cinemática de cada pata, secuencias por pata y secuencias del cuerpo, y valida antes de mover. La sintonía, la identificación y la calibración de gravedad siguen en `pata_dashboard.html`.

| Archivo | Qué hace |
|---|---|
| `robot_control.html` | La página. Abrir en Chrome o Edge (Web Serial) |
| `cinematica.js` | Signos por pata, secuencias y validación. El dashboard de cuatro patas usa la cinemática del gemelo digital y la punta del pie de Fusion. El modo de seis patas se conserva para las pruebas de paridad con C. |
| `enlaces.js` | Las dos conexiones: USB directo a cada pata (con telemetría TEL,MULTI a 100 Hz) y por la maestra (oculta desde el 28-nov) |
| `gemelo3d.js` | Gemelo digital 3D (visor WebGL de `dashboard_ik_pata1`, sin librerías) |
| `gemelo_robot.js` | Generado por `fusion/exportar_robot.py`: montaje de las coxas y mallas del chasis, la electrónica y las patas inoperativas |
| `fusion/exportar_robot.py` | Lee Fusion por el MCP local (solo lectura) y escribe `gemelo_robot.js` |
| `tests/test_cinematica.js` | `node tests/test_cinematica.js`: compara con el C (error 0 en 20 000 poses y en la demo) y prueba las secuencias por pata |

## Gemelo digital y desempeño (28-nov)

**Origen.** Fusion, documento «segundo robot diseño», leído con el MCP local (`http://127.0.0.1:53157/mcp`, scripts de solo lectura): `python 03-control/robot_control/fusion/exportar_robot.py` (≈ 1 min). Corregido el 29-nov: **el frente es −X de Fusion** (lado de la cámara). Marco del robot = Fusion girado 180° alrededor de z. Asignación: **ID 1 = Pata 3 de Fusion, ID 2 = Pata 4, ID 3 = Pata 1, ID 4 = Pata 6**; las Patas 2 y 5 de Fusion (centro) quedan inoperativas (ID 5 = Fusion 2, ID 6 = Fusion 5). Las coxas quedan en (±61,6; ±46,6) mm del centro: **1 delantera izquierda, 2 delantera derecha, 3 trasera izquierda, 4 trasera derecha** (y del robot hacia la izquierda, lado de las patas 1 y 3).

**Marcos.** Pata: origen en el eje de la coxa, x a lo largo de la pata estirada, z arriba (el de `geometria_pata1.js`). Robot: origen en el centro de las coxas a su altura, x al frente (patas 1 y 2), y a la izquierda (patas 1 y 3), z arriba.

**Pestaña Patas.** El gemelo reemplaza a la vista superior: chasis, electrónica y patas inoperativas de Fusion; las 4 patas activas con las mallas de la pata movidas por la cinemática CAD con la lectura real (o la consigna / pose de reposo si no hay lectura). Selector de pata (también con clic en la pata), vistas 3D/superior/frente/lado, capas (consigna como fantasma azul, ejes del robot y de la pata elegida, suelo, rótulos) y «Guardar imagen». Al lado, la cinemática de la pata elegida: ángulos medidos y de consigna con su posición en el rango CAN, y el pie en el marco de la pata y del robot con el error.

**Pestaña Desempeño** (una pata a la vez, con selector): 11 gráficas con cursor común (ángulo de cada articulación, error articular, pie en el marco de la pata y del robot, error cartesiano del pie, corriente, velocidad y PWM de cada motor, consigna en discontinua), ventana de 10/20/60/180 s, pausa, métricas (error máx./RMS/medio, retardo consigna→medida, corriente RMS, PWM máx., error del pie máx./RMS; y tabla de las 4 patas) y exportación: PNG de cada gráfica, **lámina PNG** con todas y las métricas (para la expo), CSV de la pata y CSV de métricas. La consigna articular es la de la secuencia en marcha o, con la pata armada, la referencia del lazo de posición que manda la propia pata.

## Dos formas de conectar (se elige en la pestaña Conexión)

| | USB directo | Por la maestra (CAN) |
|---|---|---|
| Cables | Uno USB por pata (hub alimentado) | Uno USB a la ESP32-S3 (COM4) + bus CAN |
| Firmware de las patas | `pata_MOD_DRV` del 28-nov (órdenes `LEG,…`) | `pata_MOD_DRV` del 27-nov o posterior (SEGUIR) |
| Firmware de la maestra | no se usa | `maestra_s3` del 28-nov (órdenes `s`, `q`, `eco`) |
| Latido | la página manda `LEG,STATUS` cada 100 ms; armada, la pata se suelta si pasan 0,5 s sin órdenes | la maestra, como siempre |
| Puntos de trayectoria | `LEG,FOLLOW` a 50 Hz por pata | `s <id> c f t ms` a 50 Hz; la maestra manda SEGUIR por CAN |

**Órdenes `LEG` de la pata (USB, 460800 baudios):** `LEG,ARM`, `LEG,DISARM`, `LEG,STATUS`, `LEG,ZERO,mask`, `LEG,GOTO,mask,c,f,t` (rad, como IR_A), `LEG,FOLLOW,c,f,t,ms` (como SEGUIR), `LEG,REPOSE` (desarmada: los encoders vuelven a la pose de arranque guardada en NVS con `NVS,POSE`; firmware del 29-nov). Respuestas `LEG,ACK,…`, `LEG,REJ,…,motivo` y `LEG,ST,ms,flags,c,f,t`. Hacen lo mismo que las órdenes CAN (llaman a las mismas funciones). `TEL,OFF` apaga la telemetría continua. La pata recuerda quién la armó: armada por USB, el CAN no la puede mover ni le da latido, y un BUS_OFF ya no la suelta; armada por CAN, el USB no la mueve. PARO (CAN) y `STOP` (USB) funcionan siempre.

**Órdenes nuevas de la maestra:** `s <id> <c> <f> <t> <ms>` (un punto SEGUIR; solo responde si falla: `SG,ERR,…`), `q <id> <c> <f> <t>` (IR_A de las tres) y `eco 0|1`. Lee hasta 512 caracteres por vuelta (antes 16).

## Lo que se puede hacer

### Configuración actual de cuatro patas

Las patas activas son la 1 delantera izquierda, la 2 delantera derecha, la 3 trasera izquierda y la 4 trasera derecha. Las posiciones centrales llevan la marca ⊗, con la 5 a la izquierda y la 6 a la derecha.

**Marcha estática (Patas → Simular / Ejecutar marcha, `Cin.planMarcha`).** Orden de vuelo 3 → 1 → 4 → 2. Antes de levantar cada pata, con los cuatro pies apoyados, el cuerpo se desplaza hasta dejar el centro (centro de masa supuesto en el centro del cuerpo) a «margen» mm dentro del triángulo de las otras tres; luego la pata sube, avanza un paso y baja sin que el cuerpo se mueva. El cuerpo avanza un cuarto de paso en cada desplazamiento. La validación comprueba en cada instante, con los pies que están en el suelo, que el margen no baje de la mitad del pedido (además de alcance, límites, choques y velocidad); todas las patas empiezan sincronizadas.

Sin desplazar el cuerpo (como la versión anterior) el margen con una pata en el aire era 0,2 mm: el robot se volcaba. **Valores por defecto (29-nov, tibia ±1 rad, «más movimiento»):** pie a 185 mm de la coxa y 60 mm bajo ella, margen 15 mm, elevación 50 mm, paso 24 mm, cambios de 4 s y vuelos de 8 s: fémur −0,73…+0,35 rad y tibia −0,19…+0,99 rad; 2 ciclos en 104 s, avanza 48 mm, máx. 0,76 rad/s. Alternativa de más avance: pie 175 / cuerpo 75 / paso 32 / elevación 20 / vuelo 6 s (88 s, 64 mm). La misma marcha como texto por pata está en secuencias/marcha_crawl_*.txt. Probarla primero con el robot en el aire; en el suelo, partir de pie en la postura base.

- **Pestaña Patas**, por cada pata: armar, desarmar, *Cero aquí* (dos pulsaciones), ir a unos ángulos, o llevar el pie a un punto (x, y, z) en el **marco de la pata** (origen en su coxa: x hacia fuera, y de lado, z arriba) o en el **marco del cuerpo** (origen en el centro: x al frente, y hacia la izquierda, lado de las patas 1 y 3).
- **Encoder (pata desarmada), en cada tarjeta:** *Cero 3* (las tres articulaciones) o *C/F/T* (una), *Reiniciar encoder* (`LEG,REPOSE`: vuelve a la pose de arranque guardada) y *Guardar pose de arranque* (`NVS,POSE`). Todas piden dos pulsaciones. Arriba, *Reiniciar los 4 encoders* junto al cero global. *Actual* copia la posición del pie. Todo movimiento es una trayectoria suave (jerk mínimo, pico ≤ 0,35 rad/s) validada antes.
- **Secuencias por pata:** líneas `pata t x y z marco`. Cada pata recorre sus puntos; todas empiezan a la vez. El primer tramo va de la pose actual al primer punto en el espacio articular; los siguientes, el pie en línea recta.
- **Secuencias del cuerpo:** líneas `t x y altura alabeo cabeceo giro`, como en la maestra. Se mueven las patas armadas.
- **Validación:** alcance, límites del modelo y del CAN en el encoder de cada pata, signos por pata, separación ≥ 25 mm entre vecinas, estabilidad (solo cuerpo) y velocidad ≤ 1 rad/s.
- Ejecución a 50 Hz desde la página. Si la pestaña queda oculta, se aborta (el navegador frena los temporizadores): las patas sostienen el último punto y, sin latido, se sueltan a los 0,5 s.
- Al terminar: error máximo de seguimiento de cada articulación y CSV (consigna y medida).
- **Pestaña Signos:** signo del encoder de cada pata respecto de la pata 1; se guarda en el navegador.

## Abrir la página

Con doble clic (`file://`) en Chrome o Edge. Para probarla sin robot se puede servir con `python -m http.server 8765 --directory 03-control/robot_control` y abrir `http://localhost:8765/robot_control.html`.
