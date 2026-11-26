#!/usr/bin/env python3
"""Verifica con la VERDAD DE TERRENO del simulador si el robot rastreo la linea.

Lee registros_sim/verdad_n<N>_*.csv/.json (la ultima tirada de cada nivel, o los que se
pasen) y genera una figura por nivel:
  * arriba: la pista real (cinta, hueco, sombra, barra) y la trayectoria del robot
    coloreada por el error lateral;
  * abajo: error lateral de la pelvis a lo largo de la linea (s) y de cada pie, con las
    franjas de +-5 cm y el limite de 30 cm del pie.
Imprime las metricas: error medio, RMS, maximo, % del recorrido a menos de 5 cm, pie
maximo, distancia de parada a la barra y si la tirada cumple el criterio de exito.

    python3 herramientas/verificar_tirada.py                 # ultima tirada de cada nivel
    python3 herramientas/verificar_tirada.py registros_sim/verdad_n3_XXXX.csv
"""

import csv
import glob
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, os.path.join(RAIZ, "sim"))
from pista import ANCHO_CINTA, NIVELES, Pista  # noqa: E402


def cargar(csv_path):
    filas = list(csv.DictReader(open(csv_path)))
    col = lambda k: np.array([float(r[k]) for r in filas])
    d = {k: col(k) for k in ("t", "x", "y", "yaw_deg", "lat_base", "s_base", "lat_pie_izq",
                             "lat_pie_der", "pasado_barra", "vx_real")}
    d["nivel"] = int(filas[0]["nivel"])
    js = csv_path[:-4] + ".json"
    d["resumen"] = json.load(open(js)) if os.path.exists(js) else {}
    # solo mientras anda (fuera los segundos quieto al final)
    k = np.nonzero(np.abs(d["vx_real"]) > 0.01)[0]
    fin = k[-1] + 1 if len(k) else len(d["t"])
    for key in list(d):
        if isinstance(d[key], np.ndarray):
            d[key] = d[key][:fin]
    return d


def metricas(d, pista):
    lat = d["lat_base"]
    s = d["s_base"]
    fuera_hueco = np.array([not pista.en_hueco(v) for v in s])
    pie = np.maximum(np.abs(d["lat_pie_izq"]), np.abs(d["lat_pie_der"]))
    return dict(
        error_medio_cm=100 * float(np.mean(np.abs(lat))),
        error_rms_cm=100 * float(np.sqrt(np.mean(lat ** 2))),
        error_max_cm=100 * float(np.max(np.abs(lat))),
        dentro_5cm_pct=100 * float(np.mean(np.abs(lat) < 0.05)),
        dentro_10cm_pct=100 * float(np.mean(np.abs(lat) < 0.10)),
        pie_max_cm=100 * float(pie.max()),
        recorrido_pct=100 * float(min(1.0, s.max() / pista.longitud)),
        barra_cm=100 * float(d["resumen"].get("pasado_barra_m", d["pasado_barra"][-1])),
        exito=bool(d["resumen"].get("exito", False)),
        duracion_s=float(d["t"][-1] - d["t"][0]),
        muestras_fuera_hueco=int(fuera_hueco.sum()),
    )


def dibujar(d, pista, m, salida):
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 10), gridspec_kw=dict(height_ratios=[3, 2]))
    # ---- vista superior
    for cx, cy, yaw, L, W in pista.trozos_cinta():
        c, s_ = np.cos(yaw), np.sin(yaw)
        R = np.array([[c, -s_], [s_, c]])
        esq = np.array([[-L / 2, -W / 2], [L / 2, -W / 2], [L / 2, W / 2], [-L / 2, W / 2]]) @ R.T + [cx, cy]
        a1.fill(esq[:, 0], esq[:, 1], color="0.15", lw=0)
    for cx, cy, yaw, L, W in pista.cajas_sombra():
        c, s_ = np.cos(yaw), np.sin(yaw)
        R = np.array([[c, -s_], [s_, c]])
        esq = np.array([[-L / 2, -W / 2], [L / 2, -W / 2], [L / 2, W / 2], [-L / 2, W / 2]]) @ R.T + [cx, cy]
        a1.fill(esq[:, 0], esq[:, 1], color="0.6", alpha=0.25, lw=0, label="sombra")
    sc = a1.scatter(d["x"], d["y"], c=100 * np.abs(d["lat_base"]), cmap="viridis_r", vmin=0, vmax=10, s=6,
                    zorder=3, label="pelvis del robot")
    fig.colorbar(sc, ax=a1, label="|error lateral| (cm)", shrink=0.8)
    a1.plot(d["x"][0], d["y"][0], "go", ms=8, zorder=4, label="salida")
    a1.plot(d["x"][-1], d["y"][-1], "rs", ms=8, zorder=4, label="parada")
    a1.set_aspect("equal")
    a1.set_xlabel("x (m)")
    a1.set_ylabel("y (m)")
    a1.grid(alpha=0.3)
    h, l = a1.get_legend_handles_labels()
    u = dict(zip(l, h))
    a1.legend(u.values(), u.keys(), loc="best", fontsize=8)
    a1.set_title(f"Nivel {pista.nivel}: {pista.nombre}\n"
                 f"{'EXITO' if m['exito'] else 'NO superada'} · error medio {m['error_medio_cm']:.1f} cm · "
                 f"max {m['error_max_cm']:.1f} cm · {m['dentro_5cm_pct']:.0f} % a < 5 cm · "
                 f"barra {m['barra_cm']:+.1f} cm", fontsize=10)
    # ---- error a lo largo de la linea
    s = d["s_base"]
    a2.axhspan(-5, 5, color="g", alpha=0.12, label="±5 cm")
    for a, b in pista.huecos:
        a2.axvspan(a, b, color="orange", alpha=0.25, label="hueco 40 cm")
    for a, b in pista.sombras:
        a2.axvspan(a, b, color="0.5", alpha=0.2, label="sombra")
    a2.plot(s, 100 * d["lat_base"], "b-", lw=1.5, label="pelvis")
    a2.plot(s, 100 * d["lat_pie_izq"], color="tab:purple", lw=0.6, alpha=0.6, label="pie izq")
    a2.plot(s, 100 * d["lat_pie_der"], color="tab:red", lw=0.6, alpha=0.6, label="pie der")
    a2.axhline(30, color="r", ls="--", lw=1)
    a2.axhline(-30, color="r", ls="--", lw=1, label="límite pie 30 cm")
    a2.axhline(0, color="k", lw=0.8)
    a2.set_xlabel("s: distancia a lo largo de la línea (m)")
    a2.set_ylabel("error lateral (cm, + = izquierda)")
    a2.set_xlim(0, pista.longitud + 0.3)
    a2.grid(alpha=0.3)
    h, l = a2.get_legend_handles_labels()
    u = dict(zip(l, h))
    a2.legend(u.values(), u.keys(), loc="upper right", fontsize=7, ncol=3)
    fig.tight_layout()
    fig.savefig(salida, dpi=110)
    plt.close(fig)


def main():
    args = sys.argv[1:]
    carpeta = os.path.join(RAIZ, "registros_sim")
    if "--dominio" in args:
        i = args.index("--dominio")
        carpeta = os.path.join(carpeta, f"dominio_{args[i + 1]}")
        del args[i:i + 2]
    rutas = args
    if not rutas:
        for n in NIVELES:
            c = sorted(glob.glob(os.path.join(carpeta, f"verdad_n{n}_*.csv")))
            c = [x for x in c if os.path.exists(x[:-4] + ".json")]
            if c:
                rutas.append(c[-1])
    if not rutas:
        sys.exit("No hay tiradas en registros_sim/. Ejecuta antes ./bringup.sh")
    print(f"{'nivel':>5} {'exito':>6} {'medio':>7} {'rms':>6} {'max':>6} {'<5cm':>6} {'<10cm':>6} "
          f"{'pie max':>8} {'barra':>7} {'recorrido':>9}")
    for r in rutas:
        try:
            d = cargar(r)
        except (IndexError, ValueError):
            print(f"  (sin datos: {os.path.basename(r)})")
            continue
        p = Pista(d["nivel"])
        m = metricas(d, p)
        png = r[:-4] + "_verificacion.png"
        dibujar(d, p, m, png)
        print(f"{d['nivel']:>5} {'SI' if m['exito'] else 'NO':>6} {m['error_medio_cm']:6.1f}c {m['error_rms_cm']:5.1f}c "
              f"{m['error_max_cm']:5.1f}c {m['dentro_5cm_pct']:5.0f}% {m['dentro_10cm_pct']:5.0f}% "
              f"{m['pie_max_cm']:7.1f}c {m['barra_cm']:+6.1f}c {m['recorrido_pct']:8.0f}%   {os.path.basename(png)}")


if __name__ == "__main__":
    main()
