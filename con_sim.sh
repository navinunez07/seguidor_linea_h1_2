#!/usr/bin/env bash
# Ejecuta un programa contra el robot SIMULADO sin tocar su codigo:
#   * `import pyrealsense2` carga la D435i simulada (pyrealsense2_sim/)
#   * unitree_sdk2py es el de ../unitree_sdk2_python (LocoClient, rt/lowstate)
#   * el DDS va por loopback: pasad --iface lo a los scripts que lo admitan
#
#   ./con_sim.sh ../code_cap/wasd.py --iface lo          teleoperar el robot simulado
#   ./con_sim.sh herramientas/ver_camara.py               ver la D435i simulada
#   ./con_sim.sh mi_seguidor.py --iface lo --simulacro
#
# No hace falta sudo (la camara simulada se ve como usuario).
AQUI="$(cd "$(dirname "$0")" && pwd)"
[ $# -ge 1 ] || { sed -n '2,11p' "$0"; exit 1; }
export PYTHONPATH="$AQUI/pyrealsense2_sim:$AQUI/../unitree_sdk2_python${PYTHONPATH:+:$PYTHONPATH}"
[ -e "/dev/shm/${D435I_SIM_SHM:-h12_d435i_sim}" ] || echo "AVISO: no parece haber puente corriendo (./lanzar_sim.sh)" >&2
exec python3 "$@"
