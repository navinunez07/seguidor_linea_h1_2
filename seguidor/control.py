"""Bloque de CONTROL: estado de la linea -> (vx, vy, vyaw) saturados.

Ley: seguimiento por punto de mira (pure pursuit) sobre la linea recordada, con:
  * prediccion de la pose del robot `latencia_s` hacia delante (camara + proceso + RPC +
    respuesta de la marcha): el punto de mira se calcula desde donde estara el robot
    cuando la orden haga efecto, no desde donde esta;
  * vyaw = vx * kappa_pp, con kappa_pp = 2 y / L^2 (arco que pasa por el punto de mira);
  * vy pequeno y proporcional al error lateral bajo los pies (corrige el desplazamiento
    sin girar; util en la salida desalineada y tras la deriva);
  * vx baja con la curvatura y con la confianza; rampa de aceleracion en la orden.
Por que pure pursuit y no un PD sobre desplazamiento/angulo: con ~0.3 s de retardo y la
zona ciega delante, lo que se mide bien es la linea a 0.6-2.5 m; el punto de mira usa
justo eso y su unico parametro (L) fija la suavidad.
"""

import math

import numpy as np


def _sat(v, m):
    return max(-m, min(m, v))


class Controlador:
    def __init__(self, cfg, ganancia_planta=(1.0, 1.0, 1.0), diagonal=0.0):
        self.c = cfg
        self.diagonal = diagonal if cfg.get("compensar_diagonal", False) else 0.0
        self.vx_ant = 0.0
        # la planta da ganancia * orden: se pide orden / ganancia para obtener lo deseado
        self.g = np.array(ganancia_planta, float)

    def limites(self):
        f = self.c["factor"]
        return self.c["vx_max"] * f, self.c["vy_max"] * f, self.c["vyaw_max"] * f

    def punto_mira(self, P, L):
        """Primer punto de la linea (ordenada) a distancia >= L y por delante."""
        if len(P) == 0:
            return None
        d = np.sqrt((P ** 2).sum(1))
        delante = P[:, 0] > 0.05
        k = np.nonzero(delante & (d >= L))[0]
        if len(k):
            return P[k[0]]
        k = np.nonzero(delante)[0]
        return P[k[-1]] if len(k) else None

    def seguir(self, P, e_lat, confianza, v_est, vyaw_ant, dt, vx_tope=None, deriva=0.0):
        """P: linea en el marco del robot (ordenada). Devuelve (vx, vy, vyaw, info)."""
        c = self.c
        vxm, vym, vyawm = self.limites()
        # pose predicha tras la latencia
        tau = c["latencia_s"]
        dpsi = vyaw_ant * tau
        dx, dy = v_est[0] * tau, v_est[1] * tau
        cs, sn = math.cos(dpsi), math.sin(dpsi)
        Pp = (P - np.array([dx, dy])) @ np.array([[cs, -sn], [sn, cs]])
        # punto de mira adaptativo: en curvas cerradas se acorta (si no, el pure pursuit
        # recorta la curva por dentro: ~10 cm con L = 0.85 m y R = 1.2 m)
        L = c["lookahead"]
        m = self.punto_mira(Pp, L)
        if m is None:
            return 0.0, 0.0, 0.0, dict(mira=None, kappa=0.0)
        kappa = 2.0 * m[1] / max(float(m @ m), 0.04)
        L = max(c["lookahead_min"], L / (1.0 + c["k_lookahead"] * abs(kappa)))
        m = self.punto_mira(Pp, L)
        Ld2 = max(float(m @ m), 0.04)
        kappa = 2.0 * m[1] / Ld2
        vx = min(c["vx_nominal"] * c["factor"] / (1.0 + c["k_curvatura"] * abs(kappa)), vxm)
        vx *= min(1.0, 0.4 + 0.6 * confianza)
        if vx_tope is not None:
            vx = min(vx, vx_tope)
        vx = max(vx, c["vx_min"] if (vx_tope is None or vx_tope > c["vx_min"]) else vx)
        # rampa
        dv = c["acel_vx"] * dt
        vx = max(self.vx_ant - 3 * dv, min(self.vx_ant + dv, vx))
        # pure pursuit + compensacion de la deriva estimada (sin ella queda un error
        # lateral permanente: el pure pursuit no tiene accion integral)
        # omega = v * kappa con la velocidad a la que va DE VERDAD el cuerpo (estimada): al
        # frenar antes de una curva la marcha tarda ~0.6 s en bajar, y con la v pedida el giro
        # se queda corto y el robot se abre por fuera (fallo de la S del nivel 3).
        v_giro = max(vx, float(v_est[0]))
        vyaw = _sat(v_giro * kappa - c["k_deriva"] * deriva, vyawm)
        # si la linea esta muy girada respecto del robot, girar aunque vx sea pequeno
        ang = math.atan2(m[1], m[0])
        if abs(ang) > math.radians(60):
            vyaw = _sat(1.2 * ang, vyawm)
        # vy solo en tramos casi rectos: en curvas cerradas la medida bajo los pies es peor
        # y la correccion lateral pelea con el pure pursuit (zigzag en la S del nivel 3)
        f_recta = max(0.0, 1.0 - abs(kappa) / c["kappa_vy_cero"])
        vy = 0.0 if e_lat is None else c["k_vy"] * e_lat * f_recta
        # el robot avanza en diagonal (vy real = diagonal * vx real): se pide lo contrario
        vy -= self.diagonal * self.g[0] * vx
        vy = _sat(vy / self.g[1], min(c["vy_max_uso"], vym))
        vyaw = _sat(vyaw / self.g[2], vyawm)
        self.vx_ant = vx
        return vx, vy, vyaw, dict(mira=m, kappa=kappa, L=L)

    def girar_a(self, psi, psi_obj, tol):
        """Giro sobre el eje hasta psi_obj (IMU). Devuelve (vyaw, terminado)."""
        err = math.atan2(math.sin(psi_obj - psi), math.cos(psi_obj - psi))
        if abs(err) < tol:
            return 0.0, True
        _, _, vyawm = self.limites()
        mag = max(0.15, min(self.c_giro, 1.5 * abs(err))) / self.g[2]
        return _sat(math.copysign(mag, err), vyawm), False

    c_giro = 0.45
