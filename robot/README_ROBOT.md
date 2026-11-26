# Seguidor de línea en el H1-2 real

Todo corre en el **PC2 del robot** (`unitree-h1-2-pc4`): por la WiFi hay picos de 0.5 s. El PC solo copia,
lanza por SSH y mira. **Nada se lanza sin el visto bueno de fenix966. L2 + B es la parada de emergencia.**

## Por qué hay dos procesos

En el PC2 la D435i solo se abre con `sudo`, y el DDS de Unitree **no arranca con `sudo`**
(`fs.protected_regular=2`; lo encontró el equipo el 05/10/2026). Por eso:

```
terminal 1 (sudo)                         terminal 2 (usuario unitree, sin sudo)
robot/camara_d435i.py  --/dev/shm/-->     seguidor/seguidor.py  --DDS-->  LocoClient.Move / rt/lowstate
  D435i real, IR1 30 fps, emisor apagado      (lee la cámara con pyrealsense2_sim, igual que en el simulador)
```

## Paso a paso

**0. Copiar el proyecto al robot** (desde tu PC; va a `~/seguidor_linea_sim`, carpeta propia: `~/robotics40` no se toca):

```bash
cd ~/Humanoide_ws/seguidor_linea_sim
robot/seguidor_robot.sh instalar
```

**1. Cámara** (terminal 1):

```bash
ssh -t unitree@192.168.0.143
cd ~/seguidor_linea_sim
~/robotics40/camara.sh parar          # si la cámara web estaba abierta (solo un proceso puede abrirla)
robot/seguidor_robot.sh camara        # pide la contraseña de sudo; dejarlo abierto
```

**2. Comprobar, sin mover nada** (terminal 2, robot de pie en FSM 201 sobre la pista):

```bash
ssh -t unitree@192.168.0.143
cd ~/seguidor_linea_sim
robot/seguidor_robot.sh comprobar
```

Revisa `rt/lowstate`, los motores, la FSM, la cámara (fps, intrínsecos) y que **se vea la línea** con la geometría de
`seguidor/config_seguidor.yaml`. Tiene que acabar en `TODO BIEN`.

**3. Simulacro: HITO 3** (terminal 2). El seguidor calcula y registra las órdenes pero **no manda `Move`**. El
operador lleva el robot con el mando (o `wasd.sh` en otra terminal) a lo largo de la pista:

```bash
robot/seguidor_robot.sh simulacro     # teclear ANDAR (en simulacro tampoco se mueve)
```

Hay que enseñar con el registro (`registros_seguidor/seguidor_*_simulacro.csv`):

- que las órdenes tienen el **signo correcto**: línea a la izquierda → `vyaw` > 0;
- que **tapando la cámara** el supervisor pasa a `EMERGENCIA` o `PARADA`;
- que detecta la barra de fin y la distancia estimada baja al acercarse.

**4. Tiradas reales, a media velocidad** (solo con el hito 3 aprobado):

```bash
robot/seguidor_robot.sh andar         # --factor 0.5 por defecto; teclear ANDAR
```

Con FSM 201, el operador detrás del robot con L2 + B, y nadie en la franja de 1.5 m. Tras cada tirada fallida, se
analiza el registro antes de repetir. Velocidad completa (`andar --factor 1.0`) solo después.

## Qué se ha comprobado sin robot y qué no

| Comprobado (en el PC) | Cómo |
|---|---|
| Cadena cámara → memoria compartida → seguidor | simulador → `camara_d435i.py --prueba-con-simulador` → seguidor, hasta la barra |
| Percepción sobre una imagen IR **real** de la D435i | imagen de la calibración del 05/10: línea de 0.24 a 2.57 m y marca de 1 m a 1.123 m (verdad: 1.116 m) |
| Código con las versiones de `teleop_venv` | numpy 1.26.4 y OpenCV 4.11 en un entorno aparte |
| `comprobar.py` | contra el simulador |

| Sin comprobar | Qué hacer |
|---|---|
| Datasets reales completos | `python3 herramientas/evaluar_dataset.py <carpeta_dataset>` sobre los del equipo (formato de `grabar_dataset.py`) |
| La lectura de la FSM en el robot | `GetFsmId` por RPC y, si no responde, `lectores_h1_2/build/lee_fsm` (como `cuadrado.py`) |
| El servidor con la D435i real | primera vez: `seguidor_robot.sh camara` y mirar fps e intrínsecos con `comprobar` |
| La compensación de la diagonal con `vy` | en el simulacro, ver que `vy` ≈ −0.03 m/s a 0.2 m/s; en las tiradas, si corrige el desvío |

## Cuidado

- La **marca transversal de 1 m** (la de la calibración) se detecta como **barra de fin**: quitarla de la pista para
  las tiradas.
- La geometría (`config_seguidor.yaml > camara`) es la del 05/10/2026. Si se vuelve a calibrar, copiar los valores
  nuevos, **incluido `imu_ref_deg`** (roll y pitch del torso durante la calibración).

## Cambios del 25/11/2026 (guiados por h1_2_utec)

- **Parada en la barra:** la distancia se ancla en el último avistamiento. El tramo a ciegas se cuenta con la
  odometría multiplicada por la escala (avance real / estimado) que se mide con los avistamientos. La columna
  `escala_fin` del CSV la registra; en el robot debería salir cerca de 1 si `ganancia[0]` está bien medida.
  Si sale lejos de 1, corregir `estimacion > ganancia`.
- **Arranque:** después de teclear ANDAR se exige un fotograma de menos de 0.3 s y se hace un `StopMove` de
  calentamiento. Si falla cualquiera de los dos, sale sin mover el robot. Si salta el vigilante, el mensaje dice
  en qué etapa estaba el lazo.
- **Paradas nuevas** (25/11/2026, como en h1_2_utec); todas mandan `StopMove` y pasan a `EMERGENCIA`:
  - FSM distinta de 201/204, leída cada 2 s en segundo plano con un cliente RPC propio;
  - cualquier joystick del mando por encima de 0.05 (solo en `andar`: en `simulacro` el operador lo lleva con el mando);
  - tirada de más de 120 s.
  Probadas en el simulador: tecla `j` del puente (joystick), `b` (L2+B → FSM 1) y `duracion_max_s` de 8 s.
- **Velocidad mínima:** el modelo de la marcha supone que, andando, no baja de 0.18 m/s (`estimacion > v_minima`).
- **No ejecutar el simulador dos veces a la vez.** Con el PC sobrecargado, la simulación va más lenta que el reloj:
  la escala de la barra sale falsa (0.5) y el `Move` por RPC tarda más de 0.5 s, así que salta el vigilante.
- **ESPACIO en el terminal del seguidor** = parada del operador: `StopMove`, el robot se queda **de pie**. Es la
  parada normal; **L2+B solo como último recurso**, porque en el real amortigua y, sin grúa, el robot se desploma.
  Hace falta `ssh -t` (sin terminal, la tecla no funciona y lo avisa al arrancar).
