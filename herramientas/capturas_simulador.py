#!/usr/bin/env python3
"""Imagenes del simulador para el README y el informe: el H1-2 andando sobre cada pista.

    python3 herramientas/capturas_simulador.py                 # niveles 1 a 5 -> docs/figuras/sim_nivel*.png
    python3 herramientas/capturas_simulador.py --niveles 3 5 --avance 2.5

No usa el seguidor ni DDS: la marcha RL del simulador recibe ordenes de un pure pursuit sobre la
VERDAD de terreno de la pista (solo para colocar al robot en una postura de marcha creible a mitad
de recorrido). Renderiza sin ventana con una camara que sigue al robot desde atras y arriba.
"""

import argparse
import math
import os
import sys

import mujoco
import numpy as np
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, os.path.join(RAIZ, "sim"))
import escena  # noqa: E402
from marcha_rl import MarchaRL  # noqa: E402


def avanzar(marcha, pista, avance_m, vx=0.30, lookahead=0.6):
    """Hace andar al robot sobre la pista hasta recorrer `avance_m` (s de la pista)."""
    d = marcha.d
    t = 0.0
    dt_ctrl = 0.05
    pasos = int(round(dt_ctrl / marcha.dt))
    for _ in range(int(60 / dt_ctrl)):
        p = np.array([marcha.x, marcha.y])
        i = int(np.argmin(np.linalg.norm(pista.pts - p, axis=1)))
        if pista.s[i] >= avance_m or marcha.caido:
            break
        j = min(len(pista.pts) - 1, int(np.searchsorted(pista.s, pista.s[i] + lookahead)))
        dx, dy = pista.pts[j] - p
        c, s = math.cos(marcha.yaw), math.sin(marcha.yaw)
        xl, yl = c * dx + s * dy, -s * dx + c * dy
        vyaw = float(np.clip(2 * vx * yl / max(xl * xl + yl * yl, 0.04), -0.8, 0.8))
        marcha.recibir(t, vx, 0.0, vyaw, 1.0)
        marcha.pasos(pasos, t)
        t += dt_ctrl
    return not marcha.caido


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--niveles", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    ap.add_argument("--avance", type=float, default=None, help="m recorridos antes de la foto")
    ap.add_argument("--salida", default=os.path.join(RAIZ, "docs", "figuras"))
    ap.add_argument("--ancho", type=int, default=1280)
    ap.add_argument("--alto", type=int, default=720)
    args = ap.parse_args()

    with open(os.path.join(RAIZ, "config_sim.yaml")) as f:
        cfg = yaml.safe_load(f)
    cfg["tipo_marcha"] = "rl"
    model, pistas = escena.construir(cfg)
    model.vis.global_.offwidth = max(model.vis.global_.offwidth, args.ancho)
    model.vis.global_.offheight = max(model.vis.global_.offheight, args.alto)
    data = mujoco.MjData(model)
    marcha = MarchaRL(model, data, cfg, RAIZ)
    marcha.c = dict(marcha.c, anclar_en_reposo=False)
    render = mujoco.Renderer(model, args.alto, args.ancho)
    pelvis = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
    os.makedirs(args.salida, exist_ok=True)

    import cv2
    fotos = []
    for n in args.niveles:
        pista = pistas[n]
        x, y, yaw = pista.pose_salida()
        marcha.reiniciar(0.0, x, y, yaw)
        avance = args.avance if args.avance is not None else min(1.6, 0.4 * pista.longitud)
        ok = avanzar(marcha, pista, avance)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = data.xpos[pelvis] + np.array([1.5 * math.cos(marcha.yaw), 1.5 * math.sin(marcha.yaw), -0.7])
        cam.distance = 5.6
        cam.elevation = -38
        cam.azimuth = math.degrees(marcha.yaw) + 25           # mira hacia donde anda: detras y a su derecha
        opt = mujoco.MjvOption()
        opt.geomgroup[3] = 1
        render.update_scene(data, camera=cam, scene_option=opt)
        img = render.render()
        ruta = os.path.join(args.salida, f"sim_nivel{n}.png")
        cv2.imwrite(ruta, cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        print(f"nivel {n}: {pista.nombre} · s = {avance:.1f} m{'' if ok else ' (SE CAYO)'} -> {ruta}")
        fotos.append((n, pista.nombre, img))

    # mosaico para el README: 2 columnas, con el nombre de cada nivel
    if len(fotos) > 1:
        w, h = args.ancho // 2, args.alto // 2
        filas = (len(fotos) + 1) // 2
        mos = np.full((filas * h, 2 * w, 3), 252, np.uint8)
        for k, (n, nombre, img) in enumerate(fotos):
            r = cv2.resize(cv2.cvtColor(img, cv2.COLOR_RGB2BGR), (w, h), interpolation=cv2.INTER_AREA)
            texto = f"Nivel {n}: {nombre}"
            cv2.rectangle(r, (0, 0), (w, 30), (252, 252, 251), -1)
            cv2.putText(r, texto, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (11, 11, 11), 1, cv2.LINE_AA)
            y0, x0 = (k // 2) * h, (k % 2) * w
            mos[y0:y0 + h, x0:x0 + w] = r
        ruta = os.path.join(args.salida, "sim_niveles.png")
        cv2.imwrite(ruta, mos)
        print("mosaico ->", ruta)


if __name__ == "__main__":
    main()
