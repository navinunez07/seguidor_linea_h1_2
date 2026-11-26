#!/usr/bin/env python3
"""Pasa NUESTRA percepcion por un dataset real grabado en el robot, sin robot.

Lee el formato de los datasets del repo h1_2_utec (grabar_dataset.py de seguidor_linea):
    <carpeta>/fotogramas.csv   n, t_cam, t_rx, emisor, ir, color, prof
    <carpeta>/ir/*.png         IR izquierdo 640x480
    <carpeta>/meta.json        intrinsecos (opcional; si no, los del enunciado)
    <carpeta>/lowstate.csv     t, roll_deg, pitch_deg, yaw_deg, ... (mismo reloj que t_rx)
Solo LEE esos ficheros; no usa su codigo.

    python3 herramientas/evaluar_dataset.py <carpeta_dataset> [--cada 1] [--imagenes 12]

Saca, con la geometria y la configuracion de seguidor/config_seguidor.yaml:
  * % de fotogramas con linea y con confianza >= umbral, y polaridad detectada;
  * tiempo de la percepcion por fotograma (mediana y p95);
  * desplazamiento lateral y angulo de la linea, y su oscilacion rapida (la medida menos su
    media movil de ~1 s), con y sin sumar el yaw de la IMU al angulo (como en RESULTADOS.md);
  * detecciones de barra de fin y de esquina (distancia);
  * evaluacion_<carpeta>.csv (una fila por fotograma) y un mosaico PNG con la linea detectada.
"""

import argparse
import csv
import json
import math
import os
import sys

import cv2
import numpy as np
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, os.path.join(RAIZ, "seguidor"))
from percepcion import GeometriaCamara, Percepcion  # noqa: E402


class ImuCsv:
    def __init__(self, ruta):
        t, r, p, y = [], [], [], []
        with open(ruta) as f:
            for fila in csv.DictReader(f):
                try:
                    t.append(float(fila["t"]))
                    r.append(float(fila["roll_deg"]))
                    p.append(float(fila["pitch_deg"]))
                    y.append(float(fila["yaw_deg"]))
                except (KeyError, ValueError):
                    continue
        self.t = np.array(t)
        self.r = np.radians(r)
        self.p = np.radians(p)
        self.y = np.unwrap(np.radians(y))

    def en(self, t):
        return tuple(float(np.interp(t, self.t, v)) for v in (self.r, self.p, self.y))

    def lento(self, t, T):
        """roll/pitch medios en [t - T, t] (postura del torso, sin el balanceo de cada paso)."""
        k = (self.t >= t - T) & (self.t <= t)
        if not k.any():
            return self.en(t)[:2]
        return float(self.r[k].mean()), float(self.p[k].mean())


def rapida(x, n):
    """Parte rapida de una senal: x menos su media movil centrada de n muestras."""
    x = np.asarray(x, float)
    if len(x) < n + 2:
        return np.array([])
    k = np.ones(n) / n
    m = np.convolve(x, k, mode="same")
    return (x - m)[n // 2:-n // 2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("carpeta")
    ap.add_argument("--cada", type=int, default=1, help="procesar 1 de cada N fotogramas")
    ap.add_argument("--imagenes", type=int, default=12, help="fotogramas del mosaico")
    ap.add_argument("--config", default=os.path.join(RAIZ, "seguidor", "config_seguidor.yaml"))
    args = ap.parse_args()

    cfg = yaml.safe_load(open(args.config))
    cc = cfg["camara"]
    meta = {}
    if os.path.exists(os.path.join(args.carpeta, "meta.json")):
        meta = json.load(open(os.path.join(args.carpeta, "meta.json")))
    ir_i = meta.get("ir") or meta.get("intrinsecos_ir") or {}
    fx = float(ir_i.get("fx", 378.8)); fy = float(ir_i.get("fy", 378.8))
    cx = float(ir_i.get("cx", ir_i.get("ppx", 321.5))); cy = float(ir_i.get("cy", ir_i.get("ppy", 236.0)))
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
    g = GeometriaCamara(K, cc["x"], cc["y"], cc["altura"], math.radians(cc["pitch_deg"]),
                        math.radians(cc["roll_deg"]), math.radians(cc.get("yaw_deg", 0.0)))
    g.ref_roll, g.ref_pitch = (math.radians(v) for v in cc.get("imu_ref_deg", [0.0, 0.0]))
    per = Percepcion(g, cfg["percepcion"])

    imu = None
    if os.path.exists(os.path.join(args.carpeta, "lowstate.csv")):
        imu = ImuCsv(os.path.join(args.carpeta, "lowstate.csv"))
    filas = list(csv.DictReader(open(os.path.join(args.carpeta, "fotogramas.csv"))))
    filas = [f for f in filas if f.get("ir")][::args.cada]
    print(f"{len(filas)} fotogramas · K fx {fx:.1f} cx {cx:.1f} cy {cy:.1f} · IMU {'si' if imu else 'no'} · "
          f"geometria {cc['altura']} m, {cc['pitch_deg']} grados")

    T_lento = float(cc.get("postura_lenta_s", 0.0))
    desfase = float(cc.get("desfase_imu_s", 0.0))
    conf_min = cfg["control"]["confianza_min"]
    nombre = os.path.basename(os.path.normpath(args.carpeta))
    salida = os.path.join(args.carpeta, f"evaluacion_{nombre}.csv")
    res = []
    muestras = set(np.linspace(0, len(filas) - 1, min(args.imagenes, len(filas))).astype(int).tolist())
    mosaico = []
    for i, f in enumerate(filas):
        img = cv2.imread(os.path.join(args.carpeta, f["ir"]), cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        t = float(f["t_rx"])
        d_r = d_p = 0.0
        yaw = None
        if imu is not None:
            if T_lento > 0:
                rl, pl = imu.lento(t, T_lento)
                d_r, d_p = rl - g.ref_roll, pl - g.ref_pitch
            yaw = imu.en(t - desfase)[2]
        m = per.procesar(img, t, d_r, d_p, depurar=i in muestras)
        res.append(dict(n=f["n"], t=t, ok=int(m.ok), conf=m.confianza, pol=m.polaridad,
                        quiebre=getattr(m, "quiebre", 0.0),
                        e_lat=m.e_lat if m.ok else np.nan, ang=m.angulo if m.ok else np.nan,
                        yaw=yaw if yaw is not None else np.nan,
                        x_max=float(m.pts[:, 0].max()) if m.ok else np.nan,
                        fin=m.fin[0] if m.fin else np.nan,
                        esq=m.esquina[0] if m.esquina else np.nan, ms=m.t_proc_ms,
                        emisor=f.get("emisor", "")))
        if i in muestras:
            v = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
            if m.ok:
                H = g.homografia(d_r, d_p)
                P = np.column_stack([m.pts, np.ones(len(m.pts))]) @ H.T
                for u, w in (P[:, :2] / P[:, 2:3]).astype(int):
                    cv2.circle(v, (u, w), 2, (0, 255, 0), -1)
            cv2.putText(v, f"#{f['n']} conf {m.confianza:.2f} {m.polaridad}", (8, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            mosaico.append(cv2.resize(v, (320, 240)))

    with open(salida, "w", newline="") as fo:
        w = csv.DictWriter(fo, fieldnames=list(res[0].keys()))
        w.writeheader()
        w.writerows(res)
    ok = np.array([r["ok"] for r in res], bool)
    conf = np.array([r["conf"] for r in res])
    ms = np.array([r["ms"] for r in res])
    e = np.array([r["e_lat"] for r in res])
    a = np.array([r["ang"] for r in res])
    yaw = np.array([r["yaw"] for r in res])
    fps = 30.0 / args.cada
    n1 = max(3, int(round(fps)))
    print(f"\nlinea detectada: {100 * ok.mean():.1f} % · confianza >= {conf_min}: {100 * (conf >= conf_min).mean():.1f} %"
          f" · polaridad: {dict(zip(*np.unique([r['pol'] for r in res], return_counts=True)))}")
    print(f"tiempo de percepcion: mediana {np.median(ms):.1f} ms · p95 {np.percentile(ms, 95):.1f} ms")
    bueno = conf >= 0.8
    print(f"linea vista con confianza >= 0.8: {100 * bueno.mean():.1f} % de los fotogramas")
    v = bueno & np.isfinite(e)
    # parte rapida por TRAMOS SEGUIDOS de fotogramas buenos (no se mezclan tramos separados)
    def por_tramos(x):
        out = []
        i = 0
        while i < len(v):
            if not v[i]:
                i += 1
                continue
            j = i
            while j < len(v) and v[j]:
                j += 1
            if j - i > n1 + 2:
                out.append(rapida(x[i:j], n1))
            i = j
        return np.concatenate(out) if out else np.array([])
    re_, ra = por_tramos(e), por_tramos(a)
    if len(re_):
        print(f"oscilacion rapida (confianza >= 0.8, tramos seguidos): desplazamiento {100 * np.std(re_):.2f} cm · "
              f"angulo {math.degrees(np.std(ra)):.2f} grados")
        if np.isfinite(yaw[v]).all():
            print(f"   angulo + yaw de la IMU ({1000 * desfase:.0f} ms antes): "
                  f"{math.degrees(np.std(por_tramos(a + yaw))):.2f} grados")
    fin = np.array([r["fin"] for r in res]); esq = np.array([r["esq"] for r in res])
    if np.isfinite(fin).any():
        print(f"barra de fin vista en {int(np.isfinite(fin).sum())} fotogramas · distancias "
              f"{np.nanmin(fin):.2f} a {np.nanmax(fin):.2f} m (desde la pelvis; la puntera esta ~0.10 m delante)")
    if np.isfinite(esq).any():
        print(f"esquina vista en {int(np.isfinite(esq).sum())} fotogramas")
    if mosaico:
        while len(mosaico) % 4:
            mosaico.append(np.zeros_like(mosaico[0]))
        filas_m = [np.hstack(mosaico[k:k + 4]) for k in range(0, len(mosaico), 4)]
        ruta_m = os.path.join(args.carpeta, f"evaluacion_{nombre}.png")
        cv2.imwrite(ruta_m, np.vstack(filas_m))
        print(f"mosaico: {ruta_m}")
    print(f"por fotograma: {salida}")


if __name__ == "__main__":
    main()
