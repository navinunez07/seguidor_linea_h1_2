#!/usr/bin/env bash
# BRINGUP: simulador + seguidor de linea. El H1-2 simulado recorre la pista solo.
#
#   ./bringup.sh                    nivel 1, con ventana de MuJoCo
#   ./bringup.sh --nivel 3          otro nivel (1-4 del PDF, 5 = pista real del laboratorio)
#   ./bringup.sh --todos            niveles 1 a 5 seguidos
#   ./bringup.sh --nivel 2 --ver    + ventana del seguidor (vista de pajaro, trazo, punto de mira)
#   ./bringup.sh --sin-visor        sin ventana de MuJoCo
#   ./bringup.sh --factor 0.5       velocidades a la mitad
#   ./bringup.sh --simulacro        el seguidor calcula pero no manda ordenes
#   ./bringup.sh --dominio 5        otro dominio DDS y otra camara (si ya hay un simulador abierto)
#
# Ctrl+C para todo. Registros: registros_seguidor/ (seguidor) y registros_sim/ (verdad de terreno).
AQUI="$(cd "$(dirname "$0")" && pwd)"
NIVELES="1"; VISOR=""; EXTRA=(); DOMINIO=0
while [ $# -gt 0 ]; do
    case "$1" in
        --nivel) NIVELES="$2"; shift 2 ;;
        --todos) NIVELES="1 2 3 4 5"; shift ;;
        --sin-visor) VISOR="--sin-visor"; shift ;;
        --dominio) DOMINIO="$2"; shift 2 ;;
        -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
        *) EXTRA+=("$1"); shift ;;
    esac
done
PRIMERO=${NIVELES%% *}
export D435I_SIM_SHM="h12_d435i_sim"
[ "$DOMINIO" != 0 ] && export D435I_SIM_SHM="h12_d435i_sim_d$DOMINIO"
SHM="/dev/shm/$D435I_SIM_SHM"

TMP=$(mktemp -d)
MANDO="$TMP/mando"; mkfifo "$MANDO"
touch "$TMP/inicio"
sleep infinity > "$MANDO" &          # mantiene abierto el mando del puente
SLEEP_PID=$!
limpiar() {
    echo q > "$MANDO" 2>/dev/null
    sleep 2
    kill "$PUENTE_PID" "$SLEEP_PID" 2>/dev/null
    wait "$PUENTE_PID" 2>/dev/null
    rm -rf "$TMP"
}
trap limpiar EXIT
trap 'exit 130' INT TERM

echo "== Arrancando el simulador (nivel $PRIMERO) =="
"$AQUI/lanzar_sim.sh" --nivel "$PRIMERO" $VISOR --dominio "$DOMINIO" < "$MANDO" > >(sed -u 's/^/  [sim] /') 2>&1 &
PUENTE_PID=$!

for i in $(seq 1 60); do
    kill -0 "$PUENTE_PID" 2>/dev/null || { echo "El simulador no arranco (mira el mensaje de arriba)."; exit 1; }
    [ -e "$SHM" ] && break
    sleep 0.5
done
[ -e "$SHM" ] || { echo "El simulador no arranco."; exit 1; }
sleep 3     # que la camara y el lowstate esten en marcha

for N in $NIVELES; do
    echo
    echo "== Nivel $N =="
    if [ "$N" != "$PRIMERO" ]; then
        echo "$N" > "$MANDO"; sleep 2
    fi
    "$AQUI/con_sim.sh" "$AQUI/seguidor/seguidor.py" --iface lo --dominio "$DOMINIO" --confirmar-auto \
        --etiqueta "n$N" "${EXTRA[@]}" || break
    sleep 3   # que el puente cierre la tirada y escriba la verdad de terreno
done
echo
echo "Verdad de terreno (ultimas tiradas):"
CARP="$AQUI/registros_sim"; [ "$DOMINIO" != 0 ] && CARP="$CARP/dominio_$DOMINIO"
find "$CARP" -maxdepth 1 -name '*.json' -newer "$TMP/inicio" 2>/dev/null | sort | while read -r j; do
    python3 - "$j" <<'PY'
import json, sys, os
r = json.load(open(sys.argv[1]))
print(f"  nivel {r['nivel']}: {'EXITO' if r['exito'] else 'no superada'} · {r['duracion_s']} s · "
      f"pie max {100*r['lat_pie_max_m']:.1f} cm de la linea · barra {100*r.get('pasado_barra_m', 0):+.1f} cm "
      f"· {os.path.basename(sys.argv[1])}")
PY
done
