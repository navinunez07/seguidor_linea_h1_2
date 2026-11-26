#!/usr/bin/env python3
"""Comprobacion previa en el robot, SOLO LECTURA (no manda ninguna orden de marcha).

    robot/seguidor_robot.sh comprobar

Mira: rt/lowstate (frecuencia, IMU, motores en fallo), la FSM (201/204 para andar), la camara
del servidor (fotogramas por segundo, edad, intrinsecos) y que la percepcion vea la linea con
la geometria de config_seguidor.yaml.
"""

import argparse
import math
import os
import sys
import time

import numpy as np
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, os.path.join(RAIZ, "seguidor"))
sys.path.insert(0, os.path.join(RAIZ, "sim"))

import camara_shm  # noqa: E402
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_  # noqa: E402

from percepcion import GeometriaCamara, Percepcion  # noqa: E402
from seguidor import leer_fsm  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--dominio", type=int, default=0)
    ap.add_argument("--shm", default=os.environ.get("D435I_SIM_SHM", "h12_d435i_real"))
    args = ap.parse_args()
    bien = True

    ChannelFactoryInitialize(args.dominio, args.iface)
    msgs = []
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(lambda m: msgs.append(m), 10)
    time.sleep(2.0)
    if not msgs:
        print(f"[MAL] no llega rt/lowstate por {args.iface}")
        bien = False
    else:
        m = msgs[-1]
        r, p, y = (math.degrees(v) for v in m.imu_state.rpy)
        fallos = [i for i, ms in enumerate(m.motor_state[:27]) if ms.motorstate != 0]
        print(f"[ok] rt/lowstate {len(msgs) / 2.0:.0f} Hz · IMU roll {r:+.2f} pitch {p:+.2f} yaw {y:+.1f} grados")
        print(f"[{'MAL' if fallos else 'ok'}] motores en fallo: {fallos or 'ninguno'}")
        bien &= not fallos
        if max(abs(r), abs(p)) > 10:
            print("[MAL] el robot esta inclinado mas de 10 grados")
            bien = False

    from unitree_sdk2py.h1.loco.h1_loco_client import LocoClient
    loco = LocoClient()
    loco.SetTimeout(5.0)
    loco.Init()
    fsm = leer_fsm(loco, args.iface)
    print(f"[{'ok' if fsm in (201, 204) else 'MAL'}] FSM {fsm} (para andar: 201, con L2+arriba en el mando)")
    bien &= fsm in (201, 204)

    try:
        lec = camara_shm.Lector(args.shm)
    except FileNotFoundError:
        print(f"[MAL] no hay camara en /dev/shm/{args.shm}: arranca antes 'seguidor_robot.sh camara'")
        sys.exit(1)
    c0 = lec.cabecera()
    time.sleep(1.0)
    c1 = lec.cabecera()
    fps = c1["n"] - c0["n"]
    edad = time.time() - c1["t_ms"] / 1000.0
    print(f"[{'ok' if fps >= 20 else 'MAL'}] camara {lec.info.get('nombre')} S/N {lec.info.get('serie')}: "
          f"{fps} fps · ultimo fotograma hace {1000 * edad:.0f} ms · emisor {'ON' if c1['emisor'] else 'OFF'}")
    bien &= fps >= 20
    ir = lec.info["ir"]
    print(f"     intrinsecos IR fx {ir['fx']:.1f} fy {ir['fy']:.1f} cx {ir['cx']:.1f} cy {ir['cy']:.1f} "
          "(enunciado: 378.8 378.8 321.5 236.0)")

    cfg = yaml.safe_load(open(os.path.join(RAIZ, "seguidor", "config_seguidor.yaml")))
    cc = cfg["camara"]
    K = np.array([[ir["fx"], 0, ir["cx"]], [0, ir["fy"], ir["cy"]], [0, 0, 1]])
    g = GeometriaCamara(K, cc["x"], cc["y"], cc["altura"], math.radians(cc["pitch_deg"]),
                        math.radians(cc["roll_deg"]), math.radians(cc.get("yaw_deg", 0.0)))
    if msgs:
        rr, pp = cc.get("imu_ref_deg", [0, 0])
        d_r = msgs[-1].imu_state.rpy[0] - math.radians(rr)
        d_p = msgs[-1].imu_state.rpy[1] - math.radians(pp)
    else:
        d_r = d_p = 0.0
    per = Percepcion(g, cfg["percepcion"])
    _, (_, _, ir1, _) = lec.leer(None, 2.0)
    med = per.procesar(ir1, 0, d_r, d_p)
    if med.ok:
        print(f"[ok] linea vista ({med.polaridad}) · confianza {med.confianza:.2f} · desplazamiento "
              f"{100 * med.e_lat:+.1f} cm · angulo {math.degrees(med.angulo):+.1f} grados · "
              f"de {med.pts[:, 0].min():.2f} a {med.pts[:, 0].max():.2f} m · {med.t_proc_ms:.1f} ms")
    else:
        print("[MAL] no se ve la linea (¿robot sobre la pista? ¿geometria? ¿luz?)")
        bien = False
    print(f"     postura del torso respecto de la calibracion: roll {math.degrees(d_r):+.2f} pitch "
          f"{math.degrees(d_p):+.2f} grados")
    lec.cerrar()
    print("\nTODO BIEN: se puede pasar al simulacro." if bien else "\nHAY PROBLEMAS: no seguir.")
    sys.exit(0 if bien else 1)


if __name__ == "__main__":
    main()
