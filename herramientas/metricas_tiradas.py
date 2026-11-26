#!/usr/bin/env python3
"""Metricas (seccion 9 del reto) y graficas de las tiradas del seguidor, a partir de sus registros.

    python3 herramientas/metricas_tiradas.py ~/Humanoide_ws/datos_reales/registros_robot
    python3 herramientas/metricas_tiradas.py <carpeta> --salida <carpeta_salida> --min-s 3

Por cada tirada (CSV + JSON de seguidor.py) calcula:
  * error lateral medio y maximo MEDIDO POR LA PERCEPCION, solo en el tramo con la linea visible
    (fotograma valido y confianza >= umbral del control);
  * % del tiempo con confianza sobre el umbral; duracion; roll y pitch maximos (IMU);
  * intervenciones con el mando (parada por joystick) y motivo del final;
  * Hito 3: % de ciclos en que el giro pedido tiene el signo de la linea (punto de mira a la
    izquierda -> vyaw > 0), y tiempo desde que se pierde la linea hasta la PARADA.
La distancia de parada respecto de la barra se mide con cinta: queda una columna para anotarla.

Escribe en <salida>: metricas.md (tabla para el informe), metricas.csv y una figura por tirada
(<tirada>.png) con paneles que comparten el eje de tiempo.
"""

import argparse
import csv
import glob
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Paleta de referencia (dataviz, modo claro): categoricos en orden fijo y colores de estado aparte
SERIE = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300", "#6250d6", "#e34948"]
TEXTO, TEXTO2, REJILLA, FONDO = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
CRITICO = "#d03b3b"
ESTADOS = ["SEGUIMIENTO", "LINEA_PERDIDA", "APROX_FIN", "APROX_ESQUINA", "GIRO", "FIN", "PARADA", "EMERGENCIA"]
COLOR_ESTADO = {e: SERIE[i] for i, e in enumerate(ESTADOS)}


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def cargar(base):
    with open(base + ".csv") as f:
        filas = list(csv.DictReader(f))
    with open(base + ".json") as f:
        res = json.load(f)
    if not filas:
        return None
    col = {k: np.array([num(r.get(k)) for r in filas]) for k in filas[0] if k not in ("estado", "polaridad")}
    col["estado"] = np.array([r["estado"] for r in filas])
    col["t"] = col["t"] - col["t"][0]
    return col, res


def metricas(nombre, col, res):
    cfg = res.get("config", {})
    umbral = res.get("confianza_min", cfg.get("control", {}).get("confianza_min", 0.35))
    activo = col["estado"] != "ESPERA"
    visible = activo & (col["ok"] > 0.5) & (col["confianza"] >= umbral) & np.isfinite(col["e_lat_med"])
    e = np.abs(col["e_lat_med"][visible])
    # signo del giro (Hito 3): punto de mira a un lado claro (> 5 cm) y giro pedido no nulo
    my, w = col["mira_y"], col["vyaw"]
    sel = activo & np.isfinite(my) & (np.abs(my) > 0.05) & (np.abs(w) > 0.01)
    signo_ok = float(np.mean(np.sign(my[sel]) == np.sign(w[sel])) * 100) if sel.any() else math.nan
    # linea perdida -> PARADA (camara tapada)
    t_perdida = math.nan
    if res.get("estado_final") == "PARADA" and "linea perdida" in (res.get("motivo") or ""):
        bueno = np.where(visible)[0]
        if len(bueno):
            t_perdida = float(col["t"][-1] - col["t"][bueno[-1]])
    motivo = res.get("motivo") or ""
    return dict(
        tirada=nombre, tipo="simulacro" if res.get("simulacro") else "real",
        factor=res.get("factor"), estado_final=res.get("estado_final"), motivo=motivo,
        duracion_s=float(col["t"][activo][-1] - col["t"][activo][0]) if activo.any() else 0.0,
        e_lat_medio_cm=float(e.mean() * 100) if len(e) else math.nan,
        e_lat_max_cm=float(e.max() * 100) if len(e) else math.nan,
        conf_sobre_umbral_pct=float(np.mean(col["confianza"][activo] >= umbral) * 100) if activo.any() else 0.0,
        roll_max_deg=float(np.nanmax(np.abs(col["roll_deg"][activo]))) if activo.any() else math.nan,
        pitch_max_deg=float(np.nanmax(np.abs(col["pitch_deg"][activo]))) if activo.any() else math.nan,
        intervenciones=int("joystick" in motivo),
        signo_giro_ok_pct=signo_ok,
        perdida_a_parada_s=t_perdida,
        escala_fin=float(col["escala_fin"][np.isfinite(col["escala_fin"])][-1])
        if "escala_fin" in col and np.isfinite(col["escala_fin"]).any() else math.nan,
        umbral=umbral)


def estilo(ax):
    ax.set_facecolor(FONDO)
    ax.grid(True, color=REJILLA, linewidth=0.8)
    ax.tick_params(colors=TEXTO2, labelsize=8)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(REJILLA)
    ax.yaxis.label.set_color(TEXTO2)


def figura(nombre, col, m, ruta):
    t = col["t"]
    hay_fin = np.isfinite(col["d_fin"]).any()
    paneles = ["estado", "elat", "conf", "vx", "vyaw", "imu"] + (["dfin"] if hay_fin else [])
    alto = {"estado": 0.35}
    fig, axs = plt.subplots(len(paneles), 1, sharex=True, figsize=(9, 1.55 * len(paneles) + 0.6),
                            gridspec_kw={"height_ratios": [alto.get(p, 1.0) for p in paneles]})
    fig.patch.set_facecolor(FONDO)
    ax = dict(zip(paneles, axs))
    for a in axs:
        estilo(a)

    # franja de estados (con leyenda: el color nunca va solo)
    a = ax["estado"]
    est = col["estado"]
    i0 = 0
    vistos = []
    for i in range(1, len(est) + 1):
        if i == len(est) or est[i] != est[i0]:
            c = COLOR_ESTADO.get(est[i0], REJILLA)
            a.axvspan(t[i0], t[min(i, len(t) - 1)], color=c, linewidth=0)
            if est[i0] in COLOR_ESTADO and est[i0] not in vistos:
                vistos.append(est[i0])
            i0 = i
    a.set_yticks([])
    a.grid(False)
    a.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=COLOR_ESTADO[e]) for e in vistos], labels=vistos,
             loc="lower left", bbox_to_anchor=(0, 1.02), ncol=len(vistos), fontsize=7, frameon=False,
             handlelength=1.2, labelcolor=TEXTO2)
    titulo = (f"{nombre} · {m['tipo']} · factor {m['factor']} · {m['estado_final']}: {m['motivo'][:60]}")
    fig.suptitle(titulo, fontsize=10, color=TEXTO, x=0.01, ha="left")

    umbral = m["umbral"]
    vis = (col["ok"] > 0.5) & (col["confianza"] >= umbral)
    a = ax["elat"]
    e = np.where(vis, col["e_lat_med"] * 100, np.nan)
    a.plot(t, e, color=SERIE[0], linewidth=2)
    a.axhline(0, color=TEXTO2, linewidth=0.8)
    a.set_ylabel("error lateral\n(cm, + = línea a\nla izquierda)", fontsize=8)

    a = ax["conf"]
    a.plot(t, col["confianza"], color=SERIE[0], linewidth=2)
    a.axhline(umbral, color=TEXTO2, linewidth=1, linestyle="--")
    a.text(t[-1], umbral, f" umbral {umbral:g}", fontsize=7, color=TEXTO2, va="bottom", ha="right")
    a.set_ylim(0, 1.05)
    a.set_ylabel("confianza", fontsize=8)

    a = ax["vx"]
    a.plot(t, col["vx"], color=SERIE[0], linewidth=2, label="vx")
    a.plot(t, col["vy"], color=SERIE[1], linewidth=2, label="vy")
    a.axhline(0, color=TEXTO2, linewidth=0.8)
    a.set_ylabel("orden\n(m/s)", fontsize=8)
    a.legend(fontsize=7, frameon=False, loc="upper right", ncol=2, labelcolor=TEXTO2)

    a = ax["vyaw"]
    a.plot(t, col["vyaw"], color=SERIE[0], linewidth=2)
    a.axhline(0, color=TEXTO2, linewidth=0.8)
    a.set_ylabel("vyaw\n(rad/s, + = izq.)", fontsize=8)

    a = ax["imu"]
    a.plot(t, col["roll_deg"], color=SERIE[0], linewidth=2, label="roll")
    a.plot(t, col["pitch_deg"], color=SERIE[1], linewidth=2, label="pitch")
    a.set_ylabel("IMU\n(grados)", fontsize=8)
    a.legend(fontsize=7, frameon=False, loc="upper right", ncol=2, labelcolor=TEXTO2)

    if hay_fin:
        a = ax["dfin"]
        a.plot(t, col["d_fin"], color=SERIE[0], linewidth=2)
        a.set_ylabel("barra de fin\n(m desde la pelvis)", fontsize=8)
        a.set_ylim(bottom=0)

    axs[-1].set_xlabel("tiempo (s)", fontsize=8, color=TEXTO2)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(ruta, dpi=130, facecolor=FONDO)
    plt.close(fig)


def figura_signo(datos, ruta):
    """Hito 3: punto de mira lateral frente al giro pedido, todas las tiradas juntas."""
    fig, a = plt.subplots(figsize=(5.5, 4.5))
    fig.patch.set_facecolor(FONDO)
    estilo(a)
    for i, (tipo, my, w) in enumerate(datos):
        a.scatter(my * 100, w, s=10, color=SERIE[i], alpha=0.5, linewidths=0, label=tipo)
    a.axhline(0, color=TEXTO2, linewidth=0.8)
    a.axvline(0, color=TEXTO2, linewidth=0.8)
    a.set_xlabel("punto de mira lateral (cm, + = izquierda)", fontsize=8, color=TEXTO2)
    a.set_ylabel("vyaw pedido (rad/s, + = izquierda)", fontsize=8)
    a.set_title("Signo del giro: los puntos deben caer en los cuadrantes\n"
                "inferior izquierdo y superior derecho", fontsize=9, color=TEXTO, loc="left")
    if len(datos) > 1:
        a.legend(fontsize=7, frameon=False, labelcolor=TEXTO2)
    fig.tight_layout()
    fig.savefig(ruta, dpi=130, facecolor=FONDO)
    plt.close(fig)


def fmt(v, n=1):
    return "—" if v is None or (isinstance(v, float) and math.isnan(v)) else (f"{v:.{n}f}" if isinstance(v, float) else str(v))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("carpeta")
    ap.add_argument("--salida", default=None, help="por defecto <carpeta>/metricas")
    ap.add_argument("--min-s", type=float, default=3.0, help="ignorar tiradas mas cortas (s)")
    args = ap.parse_args()
    salida = args.salida or os.path.join(args.carpeta, "metricas")
    os.makedirs(salida, exist_ok=True)

    filas, signo = [], {"simulacro": ([], []), "real": ([], [])}
    for js in sorted(glob.glob(os.path.join(args.carpeta, "seguidor_*.json"))):
        base = js[:-5]
        if not os.path.exists(base + ".csv") or os.path.getsize(base + ".csv") == 0:
            continue
        d = cargar(base)
        if d is None:
            continue
        col, res = d
        nombre = os.path.basename(base).replace("seguidor_", "")
        m = metricas(nombre, col, res)
        if m["duracion_s"] < args.min_s:
            continue
        filas.append(m)
        figura(nombre, col, m, os.path.join(salida, nombre + ".png"))
        sel = (col["estado"] != "ESPERA") & np.isfinite(col["mira_y"])
        signo[m["tipo"]][0].append(col["mira_y"][sel])
        signo[m["tipo"]][1].append(col["vyaw"][sel])

    datos = [(k, np.concatenate(v[0]), np.concatenate(v[1])) for k, v in signo.items() if v[0]]
    if datos:
        figura_signo(datos, os.path.join(salida, "signo_giro.png"))

    claves = list(filas[0].keys()) if filas else []
    with open(os.path.join(salida, "metricas.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=claves + ["parada_cinta_cm", "exito"])
        w.writeheader()
        for m in filas:
            w.writerow({**m, "parada_cinta_cm": "", "exito": ""})

    cab = ["Tirada", "Tipo", "Factor", "Final", "Duración (s)", "e_lat medio (cm)", "e_lat máx (cm)",
           "Conf. ≥ umbral (%)", "Roll máx (°)", "Pitch máx (°)", "Interv.", "Signo giro OK (%)",
           "Pérdida→PARADA (s)", "escala_fin", "Parada (cinta, cm)"]
    with open(os.path.join(salida, "metricas.md"), "w") as f:
        f.write("# Métricas de las tiradas (sección 9 del reto)\n\n")
        f.write("Error lateral medido por la percepción, solo con la línea visible (confianza ≥ umbral). "
                "La parada respecto de la barra se mide con cinta y se anota a mano.\n\n")
        f.write("| " + " | ".join(cab) + " |\n|" + "---|" * len(cab) + "\n")
        for m in filas:
            f.write("| " + " | ".join([
                m["tirada"], m["tipo"], fmt(m["factor"]), m["estado_final"] or "", fmt(m["duracion_s"]),
                fmt(m["e_lat_medio_cm"]), fmt(m["e_lat_max_cm"]), fmt(m["conf_sobre_umbral_pct"], 0),
                fmt(m["roll_max_deg"]), fmt(m["pitch_max_deg"]), str(m["intervenciones"]),
                fmt(m["signo_giro_ok_pct"], 0), fmt(m["perdida_a_parada_s"]), fmt(m["escala_fin"], 2), ""]) + " |\n")
        f.write("\nMotivos del final:\n\n")
        for m in filas:
            f.write(f"- `{m['tirada']}`: {m['estado_final']} — {m['motivo']}\n")
    print(f"{len(filas)} tiradas -> {salida}/ (metricas.md, metricas.csv, signo_giro.png y una figura por tirada)")
    for m in filas:
        print(f"  {m['tirada']:28s} {m['tipo']:9s} {m['estado_final'] or '':10s} {m['duracion_s']:6.1f} s  "
              f"e_lat {fmt(m['e_lat_medio_cm'])}/{fmt(m['e_lat_max_cm'])} cm  conf {fmt(m['conf_sobre_umbral_pct'], 0)} %  "
              f"signo {fmt(m['signo_giro_ok_pct'], 0)} %")


if __name__ == "__main__":
    main()
