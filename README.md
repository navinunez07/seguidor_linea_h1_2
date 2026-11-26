# Simulador del reto seguidor de línea del H1-2 (R40-RT-H1_2-0001)

El H1-2, la D435i de la cabeza y las pistas de los niveles 1 a 4 en MuJoCo, con **puentes** que imitan las
interfaces del robot real. El código del seguidor se escribe contra `LocoClient`, `rt/lowstate` y `pyrealsense2`, y
corre igual aquí que en el PC2: solo cambia `--iface lo`.

```
           tu programa (sin cambios)                          puente_sim.py (MuJoCo)
  ┌─────────────────────────────────────┐        ┌────────────────────────────────────────────┐
  │ LocoClient.Move / StopMove / FSM ───┼─ DDS ─▶│ servicio RPC "loco"  ─▶ planta de marcha   │
  │ ChannelSubscriber("rt/lowstate") ◀──┼─ DDS ──│ rt/lowstate 500 Hz (IMU + 27 juntas)       │
  │ import pyrealsense2 as rs        ◀──┼─ shm ──│ D435i: color, profundidad, IR1, IR2 30 fps │
  └─────────────────────────────────────┘        │ verdad de terreno ─▶ registros_sim/*.csv   │
                                                 └────────────────────────────────────────────┘
```

## Imágenes

**El H1-2 simulado andando sobre las pistas** (MuJoCo, marcha RL de `unitree_rl_gym` con física):

![Los cinco niveles en el simulador](docs/figuras/sim_niveles.png)

**Lo que ve la D435i simulada** (izquierda, color; derecha, IR1 sin emisor), en los niveles 3, 2 y 4:

![Cámara simulada: color e IR](docs/figuras/niveles_color_ir.png)

**Percepción:** vista desde arriba (1 cm por píxel), línea detectada en verde y barra de fin en rojo:

![Percepción en vista de pájaro](docs/figuras/percepcion_bev.png)

**Primera tirada en el robot real** (26/11/2026, media velocidad, llegó a la barra: error lateral medio de 2.1 cm):

![Tirada real 074554](registros_robot_real/metricas/20261126_074554.png)

Las imágenes del simulador se regeneran con `python3 herramientas/capturas_simulador.py`, y las métricas y
gráficas de las tiradas con `python3 herramientas/metricas_tiradas.py <carpeta_de_registros>`.

## Bringup: que camine solo

```bash
./bringup.sh --nivel 1        # simulador + seguidor; ver COMANDOS.md para todas las opciones
./bringup.sh --todos          # los 4 niveles seguidos, con el resultado de cada uno
```

## El seguidor (`seguidor/`)

Son los cinco bloques de la sección 5, con interfaces separadas. Ganancias y límites están en
`seguidor/config_seguidor.yaml`. Solo usa `LocoClient`, `rt/lowstate` y `pyrealsense2`, así que es **el mismo programa
para el robot** (`--iface eth0`, con sudo y el python de `teleop_venv`).

| Bloque | Fichero | Qué hace |
|---|---|---|
| Percepción | `percepcion.py` | IR1 (no ve la sombra y cubre más suelo que el color) → mediana 5×5 contra los puntos del emisor → **vista de pájaro** con la geometría medida (sin corregir roll/pitch: en el robot empeora) → umbral adaptativo en las **dos polaridades** (cinta oscura del PDF o clara del laboratorio; `polaridad: auto`) → **recorrido del trazo** a pasos de 4 cm buscando la cinta en perpendicular. Así sigue curvas cerradas y cruza el hueco de 40 cm manteniendo la curvatura. La cinta transversal se clasifica como **barra** (T, ~30 cm a cada lado) o **esquina** (L, un solo lado). Salida: trazo en metros, desplazamiento lateral, ángulo, curvatura, confianza y tiempo (~6–15 ms) |
| Estimación | `estimacion.py` | Rumbo de la IMU y avance con las órdenes pasadas por el modelo de la planta (no hay odometría). **Memoria de la línea** para la zona ciega, el hueco y el final. Estimación de la **deriva de rumbo** (giro medido − giro ordenado). Barra y esquina con la mediana de las observaciones |
| Control | `control.py` | **Pure pursuit** con predicción de la latencia (0.3 s), punto de mira adaptativo (0.85 m en recta, hasta 0.5 m en curvas cerradas) y compensación de la deriva; `vy` proporcional al error bajo los pies; `vx` baja con la curvatura y la confianza; giro sobre el eje con la IMU para la esquina |
| Supervisor | `supervisor.py` | Estados `ESPERA → SEGUIMIENTO ⇄ LINEA_PERDIDA → APROX_FIN → FIN`, `APROX_ESQUINA → GIRO`, `PARADA` y `EMERGENCIA`. Es el **único** que llama a `Move`/`StopMove`. Para con roll/pitch > 20°, motor en fallo, sin lowstate, sin cámara, excepción o Ctrl+C. Un **vigilante** (hilo aparte) para el robot si el lazo deja de latir 0.5 s. Pide teclear `ANDAR` y toma la referencia de rumbo justo al empezar |
| Registro | `registro.py` | CSV por ciclo y JSON con las métricas de la sección 9 en `registros_seguidor/` |

Al arrancar, el seguidor **calibra la altura y la inclinación de la cámara** con el plano del suelo de la
profundidad (pregunta 6.1-2). Cada fotograma se corrige con la IMU para que el balanceo no sesgue el resultado. En
simulación (marcha RL) mide 1.696 m y 50.76°, frente a 50.8° reales; con la marcha cinemática, 1.640 m.

Opciones: `--simulacro` (no manda órdenes, para el hito 3), `--ver` (ventana de depuración), `--factor 0.5`.

## Uso a mano

```bash
cd ~/Humanoide_ws/seguidor_linea_sim
./lanzar_sim.sh --nivel 1                      # terminal 1: el "robot" (ventana de MuJoCo)
./con_sim.sh ../code_cap/wasd.py --iface lo    # terminal 2: teleoperar, el wasd.py original
./con_sim.sh herramientas/ver_camara.py        # terminal 3: ver las 4 imágenes + IMU (e = emisor)
```

En el terminal del puente, el **mando simulado** (letra + ENTER):

| Orden | Equivale a | Efecto |
|---|---|---|
| `1`..`4` | colocar el robot en la salida | va al cuadro de salida del nivel N |
| `r` | recolocar | vuelve a la salida del nivel actual (cambia el signo de la deriva) |
| `b` | **L2 + B** | FSM 1: el robot se queda quieto, `Move` no hace nada; cuenta como intervención |
| `u` | **L2 + arriba** | FSM 201 |
| `s` | — | estado: pose, velocidad, órdenes recibidas, fps de la cámara |
| `q` | — | salir |

Opciones: `--sin-visor` (más rápido), `--aleatorio` (salida con ±5 cm y ±3°).

`con_sim.sh` solo pone `pyrealsense2_sim/` y `../unitree_sdk2_python` en el `PYTHONPATH`. Así, `import pyrealsense2`
carga la cámara simulada. No hace falta `sudo`.

## Qué imita cada puente

**`LocoClient` (RPC `loco`).**
- `SetVelocity`/`Move`/`StopMove` funcionan. `Move` usa `duration = 1 s`: si dejan de llegar órdenes, el robot para solo.
- `GetFsmId` (API 8001) devuelve la FSM. `SetFsmId` se **ignora**, como en el robot: la FSM solo la cambia el mando
  (`u`/`b`). Fuera de 201/204, `Move` no mueve el robot.

**`rt/lowstate` (`unitree_hg LowState_`, 500 Hz).**
- `imu_state.quaternion` (w, x, y, z), `rpy`, `gyroscope` (marco del cuerpo) y `accelerometer` (fuerza específica, unos
  9.8 m/s² en z).
- Las 27 juntas (`q`, `dq`) en el orden del robot, con `motorstate = 0`, `temperature`, `mode_machine` y `tick`.

**D435i (`pyrealsense2` simulado).**
- Color `bgr8`/`rgb8`, profundidad `z16` (escala 0.001 m) e IR 1 y 2 en `y8`, a 640×480 y 30 fps.
- **Intrínsecos medidos del enunciado** (color fx = 604.1 …, IR fx = 378.8 …). Están comprobados: un punto de la cinta
  proyectado con ellos cae a menos de 0.5 px de donde aparece en la imagen.
- Extrínseco depth→color de [0.015, 0, 0] m y base estéreo de 50 mm.
- Profundidad con ruido σ = k·z², huecos aleatorios y alcance de 0.28 a 8 m.
- **Emisor**: un patrón de puntos en el IR. Con `set_option(rs.option.emitter_enabled, 0)` los puntos desaparecen y la
  profundidad pierde las zonas lisas: queda ~17 % válida frente al ~99 % con el emisor.
- **Iluminación**: el IR lleva su propia luz, así que **no ve la sombra del nivel 3**; el color sí.
- Latencia de captura de 40 ms; la marca de tiempo es `get_timestamp()` en ms de reloj del sistema.
- **Solo un proceso** puede abrir la cámara: el segundo recibe `Device or resource busy`, como en el robot.
- Hay `align`, `colorizer`, `rs2_deproject_pixel_to_point`/`rs2_project_point_to_pixel`, `get_distance` y
  `hardware_reset`. `align` tarda ~0.1 s: sirve para analizar datos, no para el lazo.
- No hay `accel`/`gyro` de la cámara (usad la IMU del robot) ni grabación `.bag`.

**Controlador de marcha** (`config_sim.yaml > tipo_marcha`). Hay dos, y por defecto se usa el primero:

- **`rl` (por defecto): la política de marcha del H1-2 de [`unitree_rl_gym`](https://github.com/unitreerobotics/unitree_rl_gym)**
  (`../unitree_rl_gym/deploy/pre_train/h1_2/motion.pt`, BSD-3), en `sim/marcha_rl.py`.
  - Es una red LSTM entrenada por Unitree con aprendizaje por refuerzo. Recibe `(vx, vy, vyaw)`, la IMU y las 12 juntas
    de las piernas, y devuelve sus ángulos objetivo a 50 Hz; un PD a 500 Hz los convierte en par.
  - El robot camina con **física de verdad** y **puede caerse**: el puente avisa y se recoloca con `r`.
  - **No es el controlador del firmware del H1-2 (FSM 201)**, que es cerrado. Es el ejemplo público de Unitree, que hace
    lo mismo. Su README lo marca como *preview*. Usa el modelo de 12 juntas, con torso y brazos fijos.
  - Respuesta medida con escalones (es la que lleva `seguidor/config_seguidor.yaml > estimacion`):

    | eje | ganancia | retardo | τ |
    |---|---|---|---|
    | `vx` | 1.0 | ~0 s | 0.6 s |
    | `vy` | 0.7 | ~0.14 s | 0.5 s |
    | `vyaw` | 0.7 | ~0 s | 0.16 s |

    Además: deriva de rumbo de ~2 °/s al andar y ciclo de marcha de 0.8 s (2.5 pasos/s; el real da 1.43).
  - Con orden cero, la política se va girando y desplazando. El robot real en FSM 201 se queda quieto, así que el
    simulador le aplica un pequeño **anclaje en reposo** mientras no hay `Move` activo (`marcha_rl.anclar_en_reposo`).
- **`cinematica`**: la planta propia anterior (`sim/marcha.py`, sección `marcha`): retardo de 0.25 s, primer orden,
  deriva de 2 °/s, balanceo a 1.43 Hz y pisadas con cinemática inversa. No se cae. Sus parámetros son supuestos.

**Pistas** (`sim/pista.py`). Cinta mate de 5 cm sobre suelo claro con juntas de baldosa cada 60 cm (son distractores),
cuadro de salida de 60×60 cm y barra de fin de 60 cm. Cada nivel está en su zona del suelo:

| Nivel | Trazado |
|---|---|
| 1 | recta de 4 m; el robot sale girado +10° |
| 2 | recta de 2 m, curva de 90° con R = 2 m, recta de 2 m |
| 3 | recta de 1 m y S con R = 1.2 m (+90°, −90°); **hueco de 40 cm** en s = 3.9–4.3 m; **sombra de 1 m** en s = 2.4–3.4 m (40 % de luz y penumbra de 25 cm); recta de 2 m |
| 4 | recta de 2 m, **esquina de 90°**, recta de 2 m |
| 5 | **pista real del laboratorio** (05/10/2026): recta con la barra a 4.00 m de la puntera, **cinta negra sobre moqueta**, pórtico, muebles, X pintada y reflejos de focos |

**Verdad de terreno** (`registros_sim/verdad_n<N>_<fecha>.csv/.json`). Sustituye a la cinta métrica. Una tirada
empieza cuando el robot se mueve y termina tras 2 s parado. El CSV va a 50 Hz con:
- pose real;
- velocidad real y pedida;
- error lateral de la base y de cada pie respecto de la línea;
- `pasado_barra`: la puntera más adelantada respecto de la barra (+ = pasado);
- roll y pitch.

El JSON resume el error máximo del pie, la distancia de parada, las intervenciones (`b`) y si hubo **éxito**. El éxito
exige llegar a la barra (puntera a menos de 10 cm), no pasarla más de 30 cm, que ningún pie se aleje más de 30 cm de
la línea y ninguna intervención. Lo de "llegar = a menos de 10 cm" es un criterio nuestro: el enunciado no lo fija.

## Medidas del robot real que usa el simulador

Salen del repositorio de un compañero, [`smorales2405/h1_2_utec`](https://github.com/smorales2405/h1_2_utec)
(`seguidor_linea/docs/RESULTADOS.md` y `config/geometria.yaml`; última actualización: commit `0c74acb`, 05/10/2026,
"Hito 1 con la cinta negra"). Solo se usan sus **números**; su código no se copia ni se mezcla con este.

| Qué | Valor medido | Dónde se usa |
|---|---|---|
| Pista del laboratorio | desde el 05/10, **cinta negra** sobre moqueta (IR: suelo − cinta = 62.6 niveles, suelo ~89); barra de fin a **4.00 m de la puntera**; pórtico, muebles | nivel 5 y `laboratorio` en `config_sim.yaml` |
| Cámara | altura 1.66 m; inclinación **52.29° respecto del torso** (54.10° con el torso a +1.81°); roll −0.67° (torso a +1.51°); el yaw estático no es fiable | montaje en `config_sim.yaml > camara` (ajustado respecto del torso del robot RL) y geometría en `config_seguidor.yaml > camara` |
| Postura del torso | su pitch cambia entre sesiones (−1° a +1.8°) y baja 0.5–1° al andar; corregir la postura **lenta** (IMU filtrada 1.5 s) divide entre 3–4 el error de distancias | seguidor: `postura_lenta_s: 1.5`, `imu_ref_deg: [1.512, 1.81]` |
| Profundidad | el plano da ~0.8–0.9° de menos y +1.5 % de altura; sin emisor dispersa 3–15 cm | `sesgo_profundidad_k2: 0.013`, `ruido_sin_emisor` |
| Respuesta a `vyaw` andando a 0.2 m/s | ganancia ~0.95, retardo efectivo 0.3–0.45 s, t63 0.48–0.64 s, t90 0.8–1.2 s, deriva a la izquierda 1.2–1.7°/s | `marcha_rl`: retardo 0.15 s, filtro de 0.30 s, ganancia ×1.23 y deriva −0.0125 rad/s; la marcha simulada da 0.97, 0.45 s, 0.56 s, 0.94 s y +1.5°/s |
| Avance real | **0.228 m/s para `vx = 0.2`** (+14 %) y **en diagonal, 7.5 ± 1.0° a la izquierda** del eje de la cámara | `marcha_rl`: `ganancia_extra` en vx 1.06 y `diagonal_por_vx` 0.031; la marcha simulada da 0.225 m/s y 7.0° |
| Balanceo | corregir **cada paso** con roll/pitch de la IMU empeora la medida; el yaw de la IMU 10 ms antes del fotograma sí ayuda | seguidor: `compensar_imu: false`, `compensar_yaw: true`, `desfase_imu_s: 0.010` |
| Emisor IR | con emisor, el margen frente a falsos positivos cae 4 veces: apagado al andar | seguidor: `emisor_andando: false` |

Sin medir aún en el robot: la respuesta a `vy` (se usa la de la marcha simulada) y la cadencia, que la política no
puede cambiar (2.5 pasos/s frente a 1.41–1.46 reales).

## Lo que hay que medir igual que en el robot

La cámara está donde dice el URDF de Unitree (`camera_joint`: z = 0.688 m sobre `torso_link`, pitch = 0.886 rad). Con
el robot de pie, el centro óptico queda a **~1.70 m** del suelo con la marcha RL (1.640 m con la cinemática, de rodillas más flexionadas) y **50.8°** de inclinación. El enunciado avisa de que
la inclinación real no está documentada. Para practicar la medida (6.1-2, el ajuste del plano del suelo con la
profundidad), cambiad `camara.pitch_rad`/`pos` en `config_sim.yaml` y comprobad que vuestro método recupera el valor.

## Diferencias con el robot real

- `cuadrado.py` no corre tal cual: lee la FSM con el binario `lectores_h1_2/build/lee_fsm` del robot. Aquí la FSM se
  lee con `LocoClient()._Call(8001, "{}")` → `{"data": 201}`.
- La marcha es la política de `unitree_rl_gym`, no el controlador del firmware: su respuesta (tabla de arriba) y su
  cadencia no son las del robot real. Hay que medir el robot real y llevar sus valores a `config_seguidor.yaml`.
- La sombra es una penumbra pintada (el shadow-mapping costaba unos 80 ms por fotograma en la GPU integrada).
- Rendimiento en este PC (AMD Renoir integrada): ~25 fps con 3–4 flujos, 30 fps con color solo.

## Ficheros

| Ruta | Qué es |
|---|---|
| `config_sim.yaml` | todo lo ajustable: planta de marcha, cámara, escena, registro |
| `sim/puente_sim.py` | proceso principal: simulación, RPC `loco`, mando, verdad de terreno; lanza `lowstate` y la cámara como procesos aparte (por el GIL) |
| `sim/escena.py` | escena MuJoCo: el MJCF de Unitree sin tocar más el suelo, la cinta, la sombra y la D435i |
| `sim/pista.py` | geometría de los niveles y proyección sobre la línea (verdad de terreno) |
| `sim/marcha_rl.py` | marcha con física: política del H1-2 de `unitree_rl_gym` (por defecto) |
| `sim/marcha.py` | marcha cinemática alternativa (`tipo_marcha: cinematica`) |
| `sim/camara_shm.py`, `sim/estado_shm.py` | memoria compartida (seqlock) puente ↔ cámara ↔ `lowstate` |
| `pyrealsense2_sim/pyrealsense2/` | el `pyrealsense2` simulado |
| `herramientas/ver_camara.py` | visor de los 4 flujos + IMU (vale también en el robot) |
| `lanzar_sim.sh`, `con_sim.sh`, `bringup.sh` | lanzadores |
| `seguidor/` | el seguidor de línea (5 bloques + `seguidor.py` + `config_seguidor.yaml`) |
| `COMANDOS.md` | chuleta de comandos |
