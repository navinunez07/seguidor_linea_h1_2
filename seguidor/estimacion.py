"""Bloque de ESTIMACION: medidas de percepcion + IMU -> estado de la linea respecto del robot.

No hay odometria en el H1-2 (el odometro del PC2 da 0, 0, 0), asi que:
  * el RUMBO sale de la IMU (yaw), que es lo fiable;
  * el AVANCE se estima con las ordenes enviadas pasadas por un modelo de la planta
    (retardo + primer orden + ganancia, medidos en 6.3). Deriva, pero solo hace falta
    durante tramos cortos: la zona ciega (~0.3-0.6 m) y la interrupcion de 40 cm.

Con eso se mantiene una MEMORIA de la linea en un marco fijo ("odom"): cada trazo
visto se pasa a odom con la pose del robot en el instante del fotograma y sustituye a lo
que habia en esa zona. Lo que ya ha entrado en la zona ciega sigue en memoria, y asi el
control sabe donde esta la linea bajo los pies, donde quedo la barra de fin o la esquina.

Barra de fin (como en el repo del equipo, h1_2_utec): su distancia NO se lleva con la odometria
desde el primer avistamiento. Se ancla en el ULTIMO avistamiento y solo el tramo desde entonces
(la zona ciega final, ~0.5 m) se cuenta con la odometria, escalada por la relacion avance real /
avance estimado que se mide con los propios avistamientos (la barra se acerca a la velocidad real).
Asi un error de la ganancia de vx (marcha a media velocidad, simulador mas lento que el tiempo
real...) ya no hace parar 1 m antes: el 09/10/2026 el nivel 1 paro 1.2 m pronto por eso.

Balanceo de la marcha (1.43 Hz): se compensa en la percepcion con el roll/pitch de la IMU
(no se filtra la medida, asi no se anade retardo). Cuando la confianza cae, la medida
no se integra y se sigue con la memoria.
"""

import collections
import math

import numpy as np


def _envolver(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Rasgo:
    """Barra de fin o esquina: media de las observaciones en odom."""

    def __init__(self, tolerancia=0.25):
        self.obs = []
        self.lado = 0
        self.x_primera = None
        self.tolerancia = tolerancia

    def anadir(self, p_odom, x_robot, lado=0):
        """True si la observacion se acepta."""
        # cerca del borde inferior de la imagen la medida es mala: no se acepta
        if x_robot < 0.6:
            return False
        if self.x_primera is None:
            self.x_primera = x_robot
        # se compara con las ULTIMAS observaciones, no con todas: la odometria deriva mientras
        # el robot se acerca y, contra la mediana de 25, las vistas buenas acababan descartadas
        if len(self.obs) >= 3 and np.linalg.norm(p_odom - self.pos(5)) > self.tolerancia:
            return False
        self.obs.append(p_odom)
        self.obs = self.obs[-25:]
        if lado:
            self.lado = lado
        return True

    def confirmado(self, n_min, x_min_primera):
        return len(self.obs) >= n_min and self.x_primera is not None and self.x_primera >= x_min_primera

    def pos(self, ultimas=None):
        obs = self.obs if ultimas is None else self.obs[-ultimas:]
        return np.median(np.array(obs), axis=0)


class Estimador:
    def __init__(self, cfg):
        self.c = cfg
        self.reiniciar()

    def reiniciar(self, yaw0=None):
        self.X = self.Y = 0.0
        self.psi = 0.0
        self.yaw0 = yaw0
        self.v = np.zeros(3)                                 # vx, vy, vyaw estimadas (modelo)
        self.deriva = 0.0                                    # rad/s: yaw medido - yaw ordenado
        self._psi_f = None
        self._w_med = 0.0
        self.ordenes = collections.deque(maxlen=400)
        self.poses = collections.deque(maxlen=400)          # (t, X, Y, psi, distancia)
        self.mem = np.zeros((0, 2))                          # puntos de la linea en odom
        self.mem_t = np.zeros(0)
        tol = self.c.get("tolerancia_rasgo_m", 0.25)
        self.fin = Rasgo(tol)
        self.esquina = Rasgo(tol)
        self.t = None
        self.distancia = 0.0                                 # m recorridos segun la odometria
        self.fin_vistas = collections.deque(maxlen=120)      # (t, x medida, distancia odometrica)
        self.escala_fin = 1.0                                # avance real / avance estimado

    # ------------------------------------------------------------------ odometria
    def orden(self, t, vx, vy, vyaw):
        self.ordenes.append((t, vx, vy, vyaw))

    def _orden_en(self, t):
        o = (0.0, 0.0, 0.0)
        for (to, vx, vy, w) in self.ordenes:
            if to <= t:
                o = (vx, vy, w)
            else:
                break
        return np.array(o)

    def actualizar(self, t, yaw_imu):
        if self.yaw0 is None:
            self.yaw0 = yaw_imu
        psi = _envolver(yaw_imu - self.yaw0)
        if self.t is None:
            self.t = t
            self.psi = psi
            self.poses.append((t, self.X, self.Y, self.psi, self.distancia))
            return
        dt = max(0.0, min(t - self.t, 0.1))
        self.t = t
        c = self.c
        u = self._orden_en(t - c["retardo_s"])
        obj = np.array(c["ganancia"], float) * u
        # andando, la marcha real no baja de v_minima (h1_2_utec: vx 0.116 -> 0.17-0.20 m/s)
        if u[0] > 0.02:
            obj[0] = max(obj[0], c.get("v_minima", 0.0))
        obj[1] += c.get("diagonal", 0.0) * obj[0]          # avance en diagonal del robot
        self.v += (obj - self.v) * np.minimum(dt / np.array(c["tau_s"], float), 1.0)
        # deriva de rumbo: velocidad de giro medida (IMU) menos la que explica el modelo.
        # Filtro lento (T_deriva) para que no la confunda con el balanceo de la marcha.
        if dt > 0:
            w = _envolver(psi - self.psi) / dt
            self._w_med += (w - self._w_med) * min(dt / 0.7, 1.0)
            if abs(self.v[0]) > 0.05:
                self.deriva += (self._w_med - self.v[2] - self.deriva) * min(dt / self.c["t_deriva_s"], 1.0)
        pm = 0.5 * (self.psi + psi) if abs(psi - self.psi) < math.pi else psi
        c, s = math.cos(pm), math.sin(pm)
        dx = (c * self.v[0] - s * self.v[1]) * dt
        dy = (s * self.v[0] + c * self.v[1]) * dt
        self.X += dx
        self.Y += dy
        self.distancia += math.hypot(dx, dy)
        self.psi = psi
        self.poses.append((t, self.X, self.Y, self.psi, self.distancia))

    def pose_en(self, t):
        if not self.poses:
            return self.X, self.Y, self.psi
        mejor = min(self.poses, key=lambda p: abs(p[0] - t))
        return mejor[1], mejor[2], mejor[3]

    def distancia_en(self, t):
        """Distancia odometrica acumulada en el instante t (el del fotograma)."""
        if not self.poses:
            return self.distancia
        return min(self.poses, key=lambda p: abs(p[0] - t))[4]

    # ------------------------------------------------------------------ conversiones
    @staticmethod
    def a_odom(P, pose):
        X, Y, psi = pose
        c, s = math.cos(psi), math.sin(psi)
        R = np.array([[c, -s], [s, c]])
        return P @ R.T + np.array([X, Y])

    def a_robot(self, P, pose=None):
        X, Y, psi = pose if pose is not None else (self.X, self.Y, self.psi)
        c, s = math.cos(psi), math.sin(psi)
        R = np.array([[c, s], [-s, c]])
        return (np.asarray(P) - np.array([X, Y])) @ R.T

    # ------------------------------------------------------------------ medidas
    def integrar(self, med, conf_min, cfg_fin, cfg_esq, yaw_frame=None):
        """yaw_frame: yaw de la IMU en el instante del fotograma. El rumbo con el que se
        coloca el trazo en el marco fijo es ese (y no el del ciclo): asi el giro de la marcha
        entre la captura y el proceso no tuerce la linea (medido en el robot: la oscilacion
        del angulo de la linea cae de ~1 grado a ~0.05)."""
        if not med.ok or med.confianza < conf_min or len(med.pts) < 4:
            return False
        X, Y, psi = self.pose_en(med.t)
        if yaw_frame is not None and self.yaw0 is not None:
            psi = _envolver(yaw_frame - self.yaw0)
        pose = (X, Y, psi)
        P = self.a_odom(med.pts, pose)
        # de la memoria solo se conserva lo que queda DETRAS del inicio del trazo (zona
        # ciega y lo ya pisado); lo de delante lo sustituye el trazo nuevo entero.
        if len(self.mem):
            Mr = self.a_robot(self.mem, pose)
            x_ini = float(med.pts[0, 0])
            # todo lo que quede por detras del inicio del trazo (aunque sea por 1 cm: el robot avanza
            # ~1 cm por fotograma; con un margen mayor los puntos se borraban antes de pasar detras)
            quedan = (Mr[:, 0] < x_ini - 0.005) & (np.abs(Mr[:, 1]) < 1.0) & (Mr[:, 0] > -1.5)
            self.mem, self.mem_t = self.mem[quedan], self.mem_t[quedan]
        self.mem = np.vstack([self.mem, P])
        self.mem_t = np.concatenate([self.mem_t, np.full(len(P), med.t)])
        viejo = self.mem_t < med.t - self.c["memoria_s"]
        if viejo.any():
            self.mem, self.mem_t = self.mem[~viejo], self.mem_t[~viejo]
        if med.fin is not None:
            if self.fin.anadir(self.a_odom(np.array([med.fin]), pose)[0], med.fin[0]):
                self.fin_vistas.append((med.t, float(med.fin[0]), self.distancia_en(med.t)))
                self._medir_escala_fin()
        if med.esquina is not None:
            self.esquina.anadir(self.a_odom(np.array([med.esquina[:2]]), pose)[0], med.esquina[0],
                                med.esquina[2])
        return True

    def _medir_escala_fin(self):
        """Relacion avance real / avance estimado con los avistamientos de la barra: la x medida
        baja a la velocidad real y la distancia odometrica sube a la estimada. Recta x(s) sobre los
        ultimos `ventana_escala_s`; hace falta que el robot haya avanzado lo bastante."""
        c = self.c
        if len(self.fin_vistas) < c.get("vistas_min_escala", 8):
            return
        a = np.array(self.fin_vistas)
        a = a[a[:, 0] >= a[-1, 0] - c.get("ventana_escala_s", 3.0)]
        if len(a) < c.get("vistas_min_escala", 8) or np.ptp(a[:, 2]) < c.get("avance_min_escala_m", 0.25):
            return
        k = -float(np.polyfit(a[:, 2], a[:, 1], 1)[0])
        # recortada, no descartada: fuera del intervalo se queda en el borde, que se parece mas a la
        # verdad que 1.0 (simulado con el modelo de vx un 60 % alto: 0.62 descartado -> 41 cm pronto)
        lo, hi = c.get("escala_limites", [0.5, 2.0])
        self.escala_fin = float(np.clip(k, lo, hi))

    def d_fin(self):
        """x (m, marco del robot) de la barra: ultimo avistamiento menos lo andado desde entonces
        (odometria x escala medida). None si nunca se ha visto."""
        if not self.fin_vistas:
            return None
        _, x_b, s_b = self.fin_vistas[-1]
        return x_b - self.escala_fin * (self.distancia - s_b)

    def olvidar_linea(self):
        self.mem = np.zeros((0, 2))
        self.mem_t = np.zeros(0)
        self.esquina = Rasgo()

    # ------------------------------------------------------------------ consultas
    def linea_robot(self):
        """Memoria de la linea en el marco actual del robot, ordenada a lo largo de ella."""
        if len(self.mem) == 0:
            return np.zeros((0, 2))
        P = self.a_robot(self.mem)
        return _ordenar(P)

    def error_lateral(self, P=None):
        """Distancia con signo de la linea al origen del robot (bajo los pies); + = linea a
        la izquierda. Recta ajustada (PCA) a los puntos a menos de 0.6 m."""
        P = self.linea_robot() if P is None else P
        if len(P) < 3:
            return None
        d = np.sqrt((P ** 2).sum(1))
        cerca = P[d < max(0.6, float(np.sort(d)[min(5, len(d) - 1)]) + 0.05)]
        if len(cerca) < 3:
            return None
        c = cerca.mean(axis=0)
        _, _, vt = np.linalg.svd(cerca - c, full_matrices=False)
        t = vt[0]
        if t[0] < 0:
            t = -t
        return float(-(t[0] * (0 - c[1]) - t[1] * (0 - c[0])))

    def a_rasgo(self, rasgo):
        """(x, y) del rasgo en el marco del robot."""
        return self.a_robot(rasgo.pos()[None, :])[0]


def _ordenar(P):
    """Ordena puntos de una linea abierta empezando por el mas cercano al robot y
    encadenando vecinos (sirve para curvas que vuelven hacia los lados)."""
    if len(P) < 3:
        return P
    # submuestreo a ~2 cm
    claves = np.round(P / 0.02).astype(int)
    _, idx = np.unique(claves, axis=0, return_index=True)
    P = P[np.sort(idx)]
    n = len(P)
    usado = np.zeros(n, bool)
    # empezar por el extremo mas "atras" (el de menor x en el robot)
    i = int(np.argmin(P[:, 0]))
    orden = [i]
    usado[i] = True
    for _ in range(n - 1):
        d = ((P - P[i]) ** 2).sum(1)
        d[usado] = np.inf
        j = int(np.argmin(d))
        # salto grande: lo que queda no esta unido. 1.2 m cubre la zona ciega (lo recordado
        # detras del robot y el trazo nuevo pueden quedar a ~0.6 m) mas el hueco de 40 cm
        if d[j] > 1.2 ** 2:
            break
        orden.append(j)
        usado[j] = True
        i = j
    return P[orden]
