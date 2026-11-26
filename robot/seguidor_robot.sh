#!/usr/bin/env bash
# Seguidor de linea en el H1-2 REAL. Todo corre en el PC2 del robot (la WiFi tiene picos de 0.5 s).
#
# Desde tu PC:
#   robot/seguidor_robot.sh instalar        copia este proyecto a ~/seguidor_linea_sim del robot
#                                           (carpeta propia: ~/robotics40 no se toca)
# En el robot (ssh -t unitree@192.168.0.143, cd ~/seguidor_linea_sim):
#   robot/seguidor_robot.sh camara          [terminal 1] D435i real -> memoria compartida (pide sudo)
#   robot/seguidor_robot.sh comprobar       [terminal 2] solo lectura: lowstate, FSM, camara, linea
#   robot/seguidor_robot.sh simulacro       [terminal 2] HITO 3: calcula y registra, NO manda Move
#   robot/seguidor_robot.sh andar           [terminal 2] tirada real a MEDIA velocidad (--factor 0.5)
#   robot/seguidor_robot.sh andar --factor 1.0          velocidad completa (solo tras tiradas a media)
#
# Antes de 'andar': simulacro superado (hito 3), visto bueno de fenix966, FSM 201 (L2+arriba),
# operador con el mando y L2+B listo, nadie en la franja de 1.5 m. Pide teclear ANDAR.
# La camara (sudo) y el seguidor (sin sudo: el DDS de Unitree no arranca con sudo) van en
# procesos separados y se hablan por /dev/shm/h12_d435i_real.
AQUI="$(cd "$(dirname "$0")/.." && pwd)"
ROBOT_SSH=${ROBOT_SSH:-unitree@192.168.0.143}
PY=${PY_TELEOP:-/home/unitree/teleop_venv/bin/python}   # unitree_sdk2py.h1 + pyrealsense2 + cv2
IFACE=${IFACE:-eth0}
export D435I_SIM_SHM=h12_d435i_real
export PYTHONNOUSERSITE=1
SDK="/home/unitree/unitree_sdk2_python"
ORDEN="${1:-}"; shift || true

en_robot() { [ "$(hostname)" = "unitree-h1-2-pc4" ]; }

case "$ORDEN" in
    instalar)
        en_robot && { echo "Esto se ejecuta en tu PC, no en el robot."; exit 1; }
        echo "Copiando a $ROBOT_SSH:~/seguidor_linea_sim (sin registros ni docs)"
        exec rsync -a --info=progress2 --exclude registros_sim --exclude registros_seguidor \
             --exclude docs --exclude __pycache__ --exclude '*.png' \
             "$AQUI/" "$ROBOT_SSH:seguidor_linea_sim/" ;;
    camara)
        en_robot || echo "AVISO: no parece el PC2 del robot."
        echo "Abriendo la D435i real (sudo). Antes: ~/robotics40/camara.sh parar si estaba la web."
        exec sudo PYTHONNOUSERSITE=1 "$PY" "$AQUI/robot/camara_d435i.py" "$@" ;;
    comprobar)
        exec env PYTHONPATH="$AQUI/pyrealsense2_sim:$SDK${PYTHONPATH:+:$PYTHONPATH}" \
             "$PY" "$AQUI/robot/comprobar.py" --iface "$IFACE" "$@" ;;
    simulacro)
        exec env PYTHONPATH="$AQUI/pyrealsense2_sim:$SDK${PYTHONPATH:+:$PYTHONPATH}" \
             "$PY" "$AQUI/seguidor/seguidor.py" --iface "$IFACE" --simulacro --etiqueta simulacro "$@" ;;
    andar)
        [ -t 0 ] || { echo "Hace falta un terminal (ssh -t) para teclear ANDAR."; exit 1; }
        echo "TIRADA REAL. Operador con L2+B listo. Primeras tiradas de cada nivel a media velocidad."
        exec env PYTHONPATH="$AQUI/pyrealsense2_sim:$SDK${PYTHONPATH:+:$PYTHONPATH}" \
             "$PY" "$AQUI/seguidor/seguidor.py" --iface "$IFACE" --factor 0.5 "$@" ;;
    *)
        sed -n '2,19p' "$0"; exit 1 ;;
esac
