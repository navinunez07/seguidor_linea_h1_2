"""Bloque de REGISTRO: una fila por ciclo (CSV) y un resumen por tirada (JSON), con lo
necesario para reconstruir la tirada y calcular las metricas de la seccion 9."""

import csv
import json
import math
import os
import time

import numpy as np

CAB = ["t", "estado", "ok", "confianza", "n_pts", "e_lat_med", "ang_med_deg", "kappa_med",
       "e_lat_est", "d_fin", "d_esq", "mira_x", "mira_y", "kappa_pp",
       "vx", "vy", "vyaw", "enviado", "roll_deg", "pitch_deg", "psi_deg", "X", "Y", "v_est",
       "t_proc_ms", "edad_lowstate", "fotograma", "polaridad", "n_mem", "n_linea", "x_linea_min", "x_linea_max", "x_traza_ini", "escala_fin"]


class Registro:
    def __init__(self, carpeta, nombre_extra=""):
        os.makedirs(carpeta, exist_ok=True)
        sello = time.strftime("%Y%m%d_%H%M%S")
        self.base = os.path.join(carpeta, f"seguidor_{sello}{nombre_extra}")
        self.f = open(self.base + ".csv", "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(CAB)
        self.t0 = None
        self.n = 0
        self.e = []
        self.conf = []
        self.roll_max = self.pitch_max = 0.0
        self.t_proc = []
        self.ordenes = []

    def fila(self, t, sup, med, info, salud, est, fotograma):
        if self.t0 is None:
            self.t0 = t
        m = info.get("mira")
        f = lambda v, n=4: "" if v is None else f"{v:.{n}f}"
        vx, vy, vyaw = sup.orden
        self.w.writerow([
            f"{t:.3f}", sup.estado, int(bool(med and med.ok)), f(med.confianza if med else 0, 3),
            len(med.pts) if med else 0, f(med.e_lat if med and med.ok else None),
            f(math.degrees(med.angulo) if med and med.ok else None, 2),
            f(med.curvatura if med and med.ok else None, 3), f(info.get("e_lat")),
            f(info.get("d_fin"), 3), f(info.get("d_esq"), 3),
            f(m[0] if m is not None else None, 3), f(m[1] if m is not None else None, 3),
            f(info.get("kappa"), 3), f(vx, 3), f(vy, 3), f(vyaw, 3), int(sup.enviado),
            f(math.degrees(salud["roll"]), 2), f(math.degrees(salud["pitch"]), 2),
            f(math.degrees(est.psi), 2), f(est.X, 3), f(est.Y, 3), f(est.v[0], 3),
            f(med.t_proc_ms if med else None, 1), f(salud["edad_lowstate"], 3), fotograma,
            (med.polaridad if med else ""), info.get("n_mem", ""), info.get("n_linea", ""),
            f(info["x_linea"][0], 2) if info.get("x_linea") else "",
            f(info["x_linea"][1], 2) if info.get("x_linea") else "",
            f(info.get("x_traza"), 2), f(info.get("escala_fin"), 3)])
        self.n += 1
        if sup.estado not in ("ESPERA",):
            if info.get("e_lat") is not None and med is not None and med.ok:
                self.e.append(abs(info["e_lat"]))
            self.conf.append(med.confianza if med else 0.0)
            self.roll_max = max(self.roll_max, abs(math.degrees(salud["roll"])))
            self.pitch_max = max(self.pitch_max, abs(math.degrees(salud["pitch"])))
            self.ordenes.append((vx, vy, vyaw))
        if med:
            self.t_proc.append(med.t_proc_ms)

    def cerrar(self, sup, extra):
        self.f.close()
        conf = np.array(self.conf) if self.conf else np.zeros(1)
        o = np.array(self.ordenes) if self.ordenes else np.zeros((1, 3))
        umbral = extra.get("confianza_min", 0.35)
        res = dict(
            estado_final=sup.estado, motivo=sup.motivo,
            duracion_s=round((extra.get("t_fin", self.t0 or 0) - (extra.get("t_inicio") or self.t0 or 0)), 2),
            error_lateral_medio_m=round(float(np.mean(self.e)), 4) if self.e else None,
            error_lateral_max_m=round(float(np.max(self.e)), 4) if self.e else None,
            tiempo_confianza_sobre_umbral_pct=round(100.0 * float((conf >= umbral).mean()), 1),
            roll_max_deg=round(self.roll_max, 2), pitch_max_deg=round(self.pitch_max, 2),
            percepcion_ms_media=round(float(np.mean(self.t_proc)), 2) if self.t_proc else None,
            suavidad_dvyaw_rms=round(float(np.sqrt(np.mean(np.diff(o[:, 2]) ** 2))) if len(o) > 2 else 0.0, 4),
            ordenes_move=sup.n_move, ciclos=self.n)
        res.update({k: v for k, v in extra.items() if k not in ("t_fin", "t_inicio")})
        with open(self.base + ".json", "w") as fj:
            json.dump(res, fj, indent=2, ensure_ascii=False, default=float)
        return res
