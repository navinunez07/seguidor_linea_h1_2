# Comandos del simulador del seguidor de línea (H1-2 en MuJoCo)

```bash
cd ~/Humanoide_ws/seguidor_linea_sim
```

## Bringup: que camine solo (un solo comando)

Arranca el simulador y el seguidor de línea; el robot recorre la pista y para en la barra.

```bash
./bringup.sh                     # nivel 1, con ventana de MuJoCo
./bringup.sh --nivel 3           # otro nivel (1 a 4 del PDF)
./bringup.sh --nivel 5           # pista REAL del laboratorio (cinta negra sobre moqueta, barra a 4 m)
./bringup.sh --todos             # niveles 1 a 5 seguidos
./bringup.sh --nivel 2 --ver     # + ventana del seguidor (vista de pájaro, trazo, punto de mira)
./bringup.sh --factor 0.5        # velocidades a la mitad
./bringup.sh --simulacro         # el seguidor calcula pero no manda órdenes
./bringup.sh --sin-visor         # sin ventana de MuJoCo
./bringup.sh --dominio 5         # si ya tienes otro simulador abierto
```

`Ctrl+C` para todo. Al acabar imprime, por nivel, si la tirada fue un éxito, cuánto se alejó el pie de la línea y a
cuántos cm de la barra paró.

Solo el seguidor, contra un simulador ya abierto (terminal 1 de abajo):

```bash
./con_sim.sh seguidor/seguidor.py --iface lo --ver
```

Pide teclear `ANDAR` para empezar, como en el robot. En el robot real (PC2) es el mismo programa:
`sudo PYTHONNOUSERSITE=1 <python de teleop_venv> seguidor/seguidor.py --iface eth0`.

## En el H1-2 real

Detalle completo en `robot/README_ROBOT.md`. Nada sin el visto bueno de fenix966; L2 + B listo.

```bash
robot/seguidor_robot.sh instalar        # desde tu PC: copia el proyecto a ~/seguidor_linea_sim del robot
# en el robot (ssh -t unitree@192.168.0.143; cd ~/seguidor_linea_sim):
robot/seguidor_robot.sh camara          # terminal 1: la D435i real (sudo)
robot/seguidor_robot.sh comprobar       # terminal 2: solo lectura, tiene que salir TODO BIEN
robot/seguidor_robot.sh simulacro       # terminal 2: HITO 3, calcula pero NO manda Move
robot/seguidor_robot.sh andar           # terminal 2: tirada real a media velocidad
```

Probar la percepción con un dataset real del equipo (en tu PC, sin robot):

```bash
python3 herramientas/evaluar_dataset.py <carpeta_del_dataset>
```

## A mano: simulador + teleoperación + cámara

Abrir tres terminales en la carpeta del simulador.

## Terminal 1: el robot simulado

```bash
./lanzar_sim.sh --nivel 1          # abre la ventana de MuJoCo con el nivel 1
```

| Opción | Hace |
|---|---|
| `--nivel N` | elige el nivel de la pista (1 a 4) |
| `--sin-visor` | sin ventana (más rápido) |
| `--aleatorio` | la salida varía ±5 cm y ±3° en cada tirada |

### Mando simulado (escribir la letra en este terminal + ENTER)

| Orden | Equivale a | Hace |
|---|---|---|
| `1` … `5` | colocar el robot | va a la salida de ese nivel (5 = laboratorio) |
| `r` | recolocar | vuelve a la salida del nivel actual |
| `b` | **L2 + B** | parada de emergencia (FSM 1) |
| `u` | **L2 + arriba** | vuelve a FSM 201 (lista para andar) |
| `s` | — | muestra el estado (pose, velocidad, fps de la cámara) |
| `q` | — | salir |

## Terminal 2: mover el robot con el teclado

```bash
./con_sim.sh ../code_cap/wasd.py --iface lo
```

Pulsar ENTER para empezar.

| Tecla | Hace |
|---|---|
| `w` / `s` | adelante / atrás |
| `a` / `d` | lateral izquierda / derecha |
| `q` / `e` | girar izquierda / derecha |
| espacio | parar |
| `+` / `-` | subir / bajar la escala de velocidad |
| `x` | salir |

## Terminal 3: ver la cámara D435i

```bash
./con_sim.sh herramientas/ver_camara.py
```

| Tecla | Hace |
|---|---|
| `e` | encender / apagar el emisor IR |
| `g` | guardar capturas en `capturas/` |
| `q` | salir |

## Correr un programa propio contra la simulación

```bash
./con_sim.sh mi_programa.py --iface lo
```

`con_sim.sh` hace que `import pyrealsense2` cargue la cámara simulada y que `unitree_sdk2py` sea el de
`../unitree_sdk2_python`. El mismo código corre en el robot cambiando `--iface lo` por `--iface eth0`.

## Resultados

El seguidor deja en `registros_seguidor/` un CSV por ciclo (estado, medida, órdenes, IMU) y un JSON con las métricas de
la sección 9: error lateral medio y máximo, % del tiempo con confianza sobre el umbral, roll y pitch máximos, y tiempo.

Cada tirada deja también, en `registros_sim/`:

- `verdad_n<N>_<fecha>.csv`: datos a 50 Hz (pose, velocidades, error lateral de cada pie, distancia a la barra,
  roll y pitch).
- `verdad_n<N>_<fecha>.json`: resumen (error máximo del pie, distancia de parada, intervenciones, éxito sí/no).

## Ajustes

Todo lo configurable (marcha, cámara, escena) está en `config_sim.yaml`. El detalle técnico está en `README.md`.

## Si algo falla

| Problema | Solución |
|---|---|
| `No device connected` | el puente (terminal 1) no está corriendo |
| `Device or resource busy` | otro programa ya tiene abierta la cámara: cerrarlo |
| `Move` no mueve el robot | el robot no está en FSM 201: escribir `u` en el terminal 1 |
| No llega `rt/lowstate` | falta `--iface lo` |
| `Ya hay un simulador corriendo` | cerrar el otro con `q`, o usar `--dominio 5` |
