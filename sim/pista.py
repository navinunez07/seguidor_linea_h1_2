"""Geometria de las pistas del reto (seccion 4 del enunciado R40-RT-H1_2-0001).

Cada nivel es una sucesion de tramos (recta, arco, esquina) que se muestrea cada
1 cm. De ahi salen dos cosas:
  * los trozos de cinta (cajas de 5 cm de ancho) que se meten en la escena MuJoCo;
  * la "verdad de terreno" para medir sin cinta metrica: error lateral de cada pie,
    distancia recorrida sobre la linea y distancia de parada respecto de la barra.

Coordenadas: mundo de MuJoCo, x hacia delante en la salida, y a la izquierda, metros.
"""

import math
import numpy as np

ANCHO_CINTA = 0.05      # m
LARGO_BARRA = 0.60      # barra de fin transversal
LADO_CUADRO = 0.60      # cuadro de salida
PASO_MUESTREO = 0.01    # m

# Tramos: ("recta", L) | ("arco", R, grados con signo, + = izquierda) | ("esquina", grados)
# huecos y sombras: intervalos (s0, s1) en metros sobre la linea.
NIVELES = {
    1: dict(nombre="Recta de 4 m desalineada 10 grados",
            tramos=[("recta", 4.0)],
            yaw_salida_deg=10.0, huecos=[], sombras=[]),
    2: dict(nombre="Recta 2 m + curva 90 grados R=2 m + recta 2 m",
            tramos=[("recta", 2.0), ("arco", 2.0, 90.0), ("recta", 2.0)],
            yaw_salida_deg=0.0, huecos=[], sombras=[]),
    3: dict(nombre="Curva en S R=1.2 m, hueco de 40 cm y 1 m de sombra",
            tramos=[("recta", 1.0), ("arco", 1.2, 90.0), ("arco", 1.2, -90.0), ("recta", 2.0)],
            yaw_salida_deg=0.0, huecos=[(3.90, 4.30)], sombras=[(2.40, 3.40)]),
    4: dict(nombre="Esquina de 90 grados + recta 2 m (merito)",
            tramos=[("recta", 2.0), ("esquina", 90.0), ("recta", 2.0)],
            yaw_salida_deg=0.0, huecos=[], sombras=[]),
    # Pista REAL del laboratorio (repo h1_2_utec, seguidor_linea/docs/RESULTADOS.md). Desde el
    # 05/10/2026: cinta NEGRA sobre moqueta (el suelo sale mas claro en el IR), recta con la barra de
    # fin a 4.00 m de la puntera (la puntera queda ~0.10 m por delante de la pelvis -> 4.10 m), sin
    # cuadro de salida ni marca de 1 m, con el portico a la izquierda, muebles, la X pintada y
    # reflejos de focos.
    5: dict(nombre="Laboratorio: recta real, cinta negra sobre moqueta",
            tramos=[("recta", 4.10)],
            yaw_salida_deg=0.0, huecos=[], sombras=[],
            estilo="laboratorio", cuadro=False),
}

# Cada nivel se dibuja en su propia zona del suelo para tenerlos todos en una escena.
SEPARACION_Y = 12.0


def origen_nivel(n):
    return np.array([0.0, (n - 1) * SEPARACION_Y])


class Pista:
    def __init__(self, nivel, origen=None):
        d = NIVELES[nivel]
        self.nivel = nivel
        self.nombre = d["nombre"]
        self.yaw_salida = math.radians(d["yaw_salida_deg"])
        self.huecos = list(d["huecos"])
        self.sombras = list(d["sombras"])
        self.origen = origen_nivel(nivel) if origen is None else np.asarray(origen, float)
        self.esquinas = []          # puntos donde el rumbo salta (nivel 4)
        self.estilo = d.get("estilo", "pdf")     # "pdf": cinta oscura sobre suelo claro
        self.cuadro = d.get("cuadro", True)
        self._muestrear(d["tramos"])

    # ------------------------------------------------------------------ geometria
    def _muestrear(self, tramos):
        p = self.origen.copy()
        th = 0.0
        pts, ss, ths = [p.copy()], [0.0], [th]
        s = 0.0
        for t in tramos:
            if t[0] == "recta":
                n = max(1, int(round(t[1] / PASO_MUESTREO)))
                ds = t[1] / n
                for _ in range(n):
                    p = p + ds * np.array([math.cos(th), math.sin(th)])
                    s += ds
                    pts.append(p.copy()); ss.append(s); ths.append(th)
            elif t[0] == "arco":
                R, ang = t[1], math.radians(t[2])
                L = R * abs(ang)
                n = max(1, int(round(L / PASO_MUESTREO)))
                dth = ang / n
                for _ in range(n):
                    # cuerda exacta del arco
                    c = 2 * R * math.sin(abs(dth) / 2)
                    p = p + c * np.array([math.cos(th + dth / 2), math.sin(th + dth / 2)])
                    th += dth
                    s += L / n
                    pts.append(p.copy()); ss.append(s); ths.append(th)
            elif t[0] == "esquina":
                self.esquinas.append((s, p.copy()))
                th += math.radians(t[1])
                ths[-1] = th
            else:
                raise ValueError(t)
        self.pts = np.array(pts)
        self.s = np.array(ss)
        self.th = np.array(ths)
        self.longitud = s
        self.fin = self.pts[-1].copy()
        self.dir_fin = np.array([math.cos(th), math.sin(th)])

    def en_hueco(self, s):
        return any(a <= s <= b for a, b in self.huecos)

    def pose_salida(self):
        """(x, y, yaw) del robot al empezar: sobre el inicio de la linea, desalineado."""
        return float(self.origen[0]), float(self.origen[1]), self.yaw_salida

    # ------------------------------------------------------------ cinta para MuJoCo
    def trozos_cinta(self, largo_max=0.05):
        """Lista de (cx, cy, yaw, largo, ancho) de las cajas de cinta."""
        out = []
        n = len(self.pts)
        i = 0
        while i < n - 1:
            # avanzar hasta largo_max o hasta un salto de rumbo
            j = i + 1
            while (j < n - 1 and self.s[j + 1] - self.s[i] <= largo_max + 1e-9
                   and abs(self.th[j] - self.th[i]) < 0.2):
                j += 1
            a, b = self.pts[i], self.pts[j]
            sm = 0.5 * (self.s[i] + self.s[j])
            if not (self.en_hueco(self.s[i]) and self.en_hueco(self.s[j])):
                if not self.en_hueco(sm):
                    c = 0.5 * (a + b)
                    v = b - a
                    L = float(np.linalg.norm(v))
                    out.append((c[0], c[1], math.atan2(v[1], v[0]), L + 0.004, ANCHO_CINTA))
            i = j
        # parche cuadrado en cada esquina para que no quede la muesca exterior
        for _, p in self.esquinas:
            out.append((p[0], p[1], 0.0, ANCHO_CINTA, ANCHO_CINTA))
        # barra de fin, centrada en el final y perpendicular a la linea
        yaw_fin = math.atan2(self.dir_fin[1], self.dir_fin[0])
        out.append((self.fin[0], self.fin[1], yaw_fin + math.pi / 2, LARGO_BARRA, ANCHO_CINTA))
        if self.estilo == "laboratorio":
            # barra transversal de salida, junto a los pies (0.28 m por delante de la pelvis)
            k = int(np.searchsorted(self.s, 0.28))
            q, th = self.pts[k], self.th[k]
            out.append((q[0], q[1], th + math.pi / 2, LARGO_BARRA, ANCHO_CINTA))
        if not self.cuadro:
            return out
        # cuadro de salida (contorno), centrado en el inicio y alineado con la linea
        o = self.origen
        h = LADO_CUADRO / 2
        out.append((o[0] + h, o[1], math.pi / 2, LADO_CUADRO + ANCHO_CINTA, ANCHO_CINTA))
        out.append((o[0] - h, o[1], math.pi / 2, LADO_CUADRO + ANCHO_CINTA, ANCHO_CINTA))
        out.append((o[0], o[1] + h, 0.0, LADO_CUADRO + ANCHO_CINTA, ANCHO_CINTA))
        out.append((o[0], o[1] - h, 0.0, LADO_CUADRO + ANCHO_CINTA, ANCHO_CINTA))
        return out

    def decorado_laboratorio(self):
        """Distractores del laboratorio en coordenadas del mundo (solo estilo "laboratorio").

        Devuelve dict con: moqueta (cx, cy, mitad_x, mitad_y), x_pintada [(cx, cy, yaw, L, W)],
        reflejos [(cx, cy, rx, ry, brillo)], muebles [(cx, cy, cz, sx, sy, sz)]."""
        o = self.origen
        return dict(
            moqueta=(o[0] + 3.0, o[1], 6.0, 4.0),
            x_pintada=[(o[0] + 3.05, o[1] + 0.90, math.radians(40), 0.45, 0.04),
                       (o[0] + 3.05, o[1] + 0.90, math.radians(-40), 0.45, 0.04)],
            # focos del techo reflejados en el suelo brillante, en dos filas a los lados de la
            # cinta (como en la captura real del 06/10)
            reflejos=[(o[0] + 1.0, o[1] + 0.55, 0.45, 0.22, 0.7), (o[0] + 1.0, o[1] - 0.60, 0.45, 0.22, 0.7),
                      (o[0] + 2.4, o[1] + 0.55, 0.60, 0.26, 0.7), (o[0] + 2.4, o[1] - 0.60, 0.60, 0.26, 0.7),
                      (o[0] + 3.8, o[1] + 0.55, 0.75, 0.30, 0.7), (o[0] + 3.8, o[1] - 0.60, 0.75, 0.30, 0.7),
                      (o[0] + 5.2, o[1] + 0.55, 0.90, 0.35, 0.7), (o[0] + 5.2, o[1] - 0.60, 0.90, 0.35, 0.7)],
            muebles=[(o[0] + 0.8, o[1] + 1.60, 1.0, 0.04, 0.04, 1.0),     # portico: dos postes
                     (o[0] + 1.8, o[1] + 1.60, 1.0, 0.04, 0.04, 1.0),
                     (o[0] + 1.3, o[1] + 1.60, 2.0, 0.54, 0.04, 0.04),    # y travesano
                     (o[0] + 4.6, o[1] - 1.90, 0.40, 0.30, 0.40, 0.40),   # mueble a la derecha
                     (o[0] + 5.8, o[1] + 1.80, 0.50, 0.50, 0.25, 0.50)])  # mueble al fondo

    def cajas_sombra(self, margen_lateral=0.9):
        """(cx, cy, yaw, largo, ancho) de la zona que debe quedar en sombra."""
        out = []
        for a, b in self.sombras:
            m = (self.s >= a) & (self.s <= b)
            P = self.pts[m]
            c = P.mean(axis=0)
            v = P[-1] - P[0]
            yaw = math.atan2(v[1], v[0])
            R = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
            loc = (P - c) @ R.T
            largo = np.ptp(loc[:, 0]) + 0.1
            ancho = np.ptp(loc[:, 1]) + 2 * margen_lateral
            c = c + R.T @ np.array([loc[:, 0].min() + np.ptp(loc[:, 0]) / 2,
                                     loc[:, 1].min() + np.ptp(loc[:, 1]) / 2])
            out.append((c[0], c[1], yaw, largo, ancho))
        return out

    # --------------------------------------------------------------- verdad de terreno
    def proyectar(self, q):
        """Punto mas cercano de la linea a q (x, y).

        Devuelve (dist, lateral_con_signo, s): lateral > 0 si q queda a la IZQUIERDA
        de la linea segun su sentido de avance.
        """
        q = np.asarray(q, float)[:2]
        A, B = self.pts[:-1], self.pts[1:]
        AB = B - A
        L2 = np.maximum((AB ** 2).sum(1), 1e-12)
        t = np.clip(((q - A) * AB).sum(1) / L2, 0, 1)
        P = A + AB * t[:, None]
        d2 = ((P - q) ** 2).sum(1)
        k = int(np.argmin(d2))
        v = AB[k] / math.sqrt(L2[k])
        w = q - P[k]
        lat = v[0] * w[1] - v[1] * w[0]
        s = self.s[k] + t[k] * (self.s[k + 1] - self.s[k])
        return math.sqrt(d2[k]), lat, s

    def pasado_de_barra(self, q):
        """Distancia con signo de q a la barra de fin a lo largo de la linea (+ = pasado)."""
        q = np.asarray(q, float)[:2]
        return float(np.dot(q - self.fin, self.dir_fin))


if __name__ == "__main__":
    for n in NIVELES:
        p = Pista(n)
        print(f"nivel {n}: {p.nombre}  longitud {p.longitud:.2f} m  "
              f"{len(p.trozos_cinta())} trozos de cinta  fin {p.fin.round(2)}")
