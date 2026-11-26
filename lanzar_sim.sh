#!/usr/bin/env bash
# Arranca el H1-2 simulado (MuJoCo) con sus puentes: RPC 'loco', rt/lowstate y la D435i.
#   ./lanzar_sim.sh                 nivel de config_sim.yaml, con visor
#   ./lanzar_sim.sh --nivel 3       otro nivel
#   ./lanzar_sim.sh --sin-visor     sin ventana (mas rapido)
#   ./lanzar_sim.sh --aleatorio     salida con +-5 cm y +-3 grados al azar
# En ESTE terminal: 1-4 nivel, r reiniciar, b L2+B, u L2+UP, s estado, q salir.
AQUI="$(cd "$(dirname "$0")" && pwd)"
export PYTHONPATH="$AQUI/../unitree_sdk2_python${PYTHONPATH:+:$PYTHONPATH}"
cd "$AQUI/sim" && exec python3 puente_sim.py "$@"
