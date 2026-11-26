"""Bloque de PERCEPCION: fotograma -> linea en coordenadas del suelo (no en pixeles).

Entrada : imagen en gris (IR1 o color), su marca de tiempo y la inclinacion del cuerpo
          (roll, pitch de la IMU) en ese instante.
Salida  : Medida con el trazo de la linea en el marco del robot (x delante, y izquierda,
          origen en el suelo bajo la pelvis), desplazamiento lateral (m), angulo (rad),
          curvatura (1/m), barra de fin / esquina si se ven, confianza 0..1 y tiempos.

Funciona igual con la camara en vivo que con imagenes grabadas: no sabe de donde vienen.

Metodo:
  1. Mediana 5x5 (quita los puntos del emisor IR).
  2. Vista de pajaro (IPM): homografia suelo -> imagen a partir de K, la altura y la
     inclinacion de la camara; la inclinacion se corrige en cada fotograma con el
     roll/pitch de la IMU (balanceo de la marcha).
  3. Oscuro = gris < (1 - contraste) * fondo local (umbral adaptativo: sobrevive a la
     sombra porque compara con el entorno, no con un valor fijo).
  4. Recorrido del trazo: desde la cinta mas cercana se avanza a pasos de 4 cm buscando
     el centro de la cinta en perpendicular al rumbo local. Asi sigue curvas cerradas
     (no depende de filas de la imagen), cruza huecos de hasta 55 cm en linea recta y,
     si la cinta perpendicular es muy ancha, distingue:
        barra de fin = ancha a los DOS lados del trazo (T)
        esquina      = ancha a UN solo lado (L) -> lado del giro
"""

import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np


# ============================================================================ geometria
def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


class GeometriaCamara:
    """Pose de la camara en el marco del robot y homografia suelo -> imagen.

    M: columnas = ejes opticos (x derecha, y abajo, z delante) expresados en el robot.
    C: centro optico en el robot.
    """

    def __init__(self, K, x, y, altura, pitch, roll=0.0, yaw=0.0):
        """pitch: inclinacion del eje optico bajo la horizontal; roll: inclinacion de la
        horizontal de la imagen (+ = el lado derecho de la imagen mas alto); yaw: giro del eje
        optico respecto del cuerpo (+ = a la izquierda)."""
        self.K = np.asarray(K, float)
        self.C = np.array([x, y, altura], float)
        z = np.array([math.cos(pitch), 0.0, -math.sin(pitch)])
        xo = np.array([0.0, -1.0, 0.0])
        yo = np.cross(z, xo)
        M = np.column_stack([xo, yo, z])
        # roll de la camara alrededor de su eje optico
        cr, sr = math.cos(roll), math.sin(roll)
        Rz = np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]])
        cy_, sy_ = math.cos(yaw), math.sin(yaw)
        Ryaw = np.array([[cy_, -sy_, 0], [sy_, cy_, 0], [0, 0, 1]])
        self.M = Ryaw @ M @ Rz
        self.ref_roll = 0.0
        self.ref_pitch = 0.0

    @classmethod
    def desde_plano(cls, K, x, y, normal_cam, dist):
        """A partir del plano del suelo medido en el marco optico: n . P = -dist con n
        apuntando hacia la camara (arriba)."""
        g = cls(K, x, y, dist, 0.8)
        u = normal_cam / np.linalg.norm(normal_cam)          # "arriba" en el marco optico
        zc = np.array([0.0, 0.0, 1.0])
        f = zc - np.dot(zc, u) * u                            # delante, proyectado al suelo
        f /= np.linalg.norm(f)
        l = np.cross(u, f)                                    # izquierda
        Mt = np.vstack([f, l, u])                             # filas: ejes del robot en optico
        g.M = Mt                                              # v_robot = Mt @ v_optico
        g.C = np.array([x, y, dist])
        return g

    def pitch_roll(self):
        z = self.M[:, 2]
        pitch = math.asin(-z[2])
        # roll: angulo del eje x optico respecto a la horizontal
        xo = self.M[:, 0]
        roll = math.atan2(-xo[2], -xo[1]) if abs(xo[1]) > 1e-6 else 0.0
        return pitch, roll

    def homografia(self, d_roll=0.0, d_pitch=0.0):
        """Suelo (x, y, 1) del robot -> pixel (u, v, 1), con el cuerpo inclinado d_roll,
        d_pitch respecto de cuando se calibro."""
        R = _rot_y(d_pitch) @ _rot_x(d_roll)
        M = R @ self.M
        C = self.C
        Mt = M.T
        return self.K @ np.column_stack([Mt[:, 0], Mt[:, 1], -Mt @ C])


def _plano(d, escala, K, fila_min, rng):
    """Plano del suelo en un fotograma de profundidad: (normal hacia la camara, distancia, rms)."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    H, W = d.shape
    v0 = int(H * fila_min)
    vv, uu = np.mgrid[v0:H:4, 0:W:4]
    z = d[v0:H:4, 0:W:4].astype(np.float64) * escala
    k = (z > 0.3) & (z < 4.0)
    Z = z[k]
    P = np.column_stack([(uu[k] - cx) / fx * Z, (vv[k] - cy) / fy * Z, Z])
    if len(P) < 300:
        return None
    mejor, mejor_n = None, -1
    for _ in range(60):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        nin = int((np.abs((P - a) @ n) < 0.015).sum())
        if nin > mejor_n:
            mejor_n, mejor = nin, (n, a)
    n, a = mejor
    inl = P[np.abs((P - a) @ n) < 0.015]
    c0 = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - c0, full_matrices=False)
    n = vt[2]
    dist = -float(n @ c0)
    if dist < 0:
        n, dist = -n, -dist
    return n, dist, float(np.sqrt(np.mean(((inl @ n) + dist) ** 2))), len(inl), len(P)


def calibrar_con_profundidad(muestras, escala, K_ir, x, y, fila_min=0.35):
    """Altura, pitch y roll de la camara con el plano del suelo.

    muestras: lista de (imagen z16, roll_imu, pitch_imu) en el instante de cada fotograma.
    Cada fotograma da la orientacion de la camara con el cuerpo inclinado por la marcha;
    se le quita esa inclinacion (IMU) y se promedia: el resultado es la camara con el
    cuerpo a roll = pitch = 0 de la IMU, que es la referencia que usa la homografia.
    Conviene cubrir al menos un ciclo de marcha (2 pasos = 1.4 s).
    """
    rng = np.random.default_rng(0)
    suma = np.zeros((3, 3))
    alturas, rmss = [], []
    n_in = n_tot = 0
    for d, roll, pitch in muestras:
        r = _plano(d, escala, K_ir, fila_min, rng)
        if r is None:
            continue
        n, dist, rms, ni, nt = r
        g = GeometriaCamara.desde_plano(K_ir, x, y, n, dist)
        R = _rot_y(pitch) @ _rot_x(roll)
        suma += R.T @ g.M
        alturas.append(dist)
        rmss.append(rms)
        n_in += ni
        n_tot += nt
    if not alturas:
        raise RuntimeError("calibracion: muy pocos puntos de profundidad validos")
    U, _, Vt = np.linalg.svd(suma)
    g = GeometriaCamara(K_ir, x, y, float(np.mean(alturas)), 0.8)
    g.M = U @ Vt
    g.ref_roll = g.ref_pitch = 0.0
    pitch, roll = g.pitch_roll()
    return g, dict(altura_m=float(np.mean(alturas)), altura_std_m=float(np.std(alturas)),
                   pitch_deg=math.degrees(pitch), roll_deg=math.degrees(roll),
                   fotogramas=len(alturas), inliers=n_in, puntos=n_tot, rms_m=float(np.mean(rmss)))


def _otra(p):
    return "clara" if p == "oscura" else "oscura"


# ============================================================================ medida
@dataclass
class Medida:
    t: float                      # marca de tiempo del fotograma (s, reloj del sistema)
    ok: bool = False
    confianza: float = 0.0
    pts: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))   # trazo (marco robot)
    e_lat: float = 0.0            # y de la linea en x = 0 (m, + = linea a la izquierda)
    angulo: float = 0.0           # rad, + = la linea gira a la izquierda
    curvatura: float = 0.0        # 1/m
    fin: tuple = None             # (x, y) de la barra de fin
    esquina: tuple = None         # (x, y, lado) lado +1 izquierda, -1 derecha
    e_lat_fiable: bool = False   # el trazo empieza cerca de los pies
    quiebre: float = 0.0         # m: mediana de la segunda diferencia del trazo (suavidad)
    polaridad: str = ""          # "oscura" o "clara": con la que se encontro la linea
    t_proc_ms: float = 0.0
    bev: np.ndarray = None        # vista de pajaro (para depurar)
    oscuro: np.ndarray = None


# ============================================================================ percepcion
class Percepcion:
    def __init__(self, geom, cfg):
        self.g = geom
        c = cfg
        self.c = c
        self.res = c["resolucion"]
        self.x_min, self.x_max, self.y_max = c["x_min"], c["x_max"], c["y_max"]
        self.nv = int(round((self.x_max - self.x_min) / self.res))
        self.nu = int(round(2 * self.y_max / self.res))
        r = self.res
        self.A = np.array([[0, -r, self.x_max], [-r, 0, self.y_max], [0, 0, 1.0]])
        self.ultimo = None          # trazo anterior (para la semilla)
        self.pol_ultima = "oscura" if self.c.get("polaridad", "auto") != "clara" else "clara"
        self.pol_fija = None
        self.pol_cand = None
        self.racha = 0

    # ------------------------------------------------------------------ IPM
    def vista_pajaro(self, gris, d_roll=0.0, d_pitch=0.0):
        H = self.g.homografia(d_roll, d_pitch) @ self.A
        bev = cv2.warpPerspective(gris, H, (self.nu, self.nv),
                                  flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        uno = np.full(gris.shape, 255, np.uint8)
        valido = cv2.warpPerspective(uno, H, (self.nu, self.nv),
                                     flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
                                     borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        valido = cv2.erode(valido, np.ones((5, 5), np.uint8)) > 0
        return bev, valido

    def _mascara(self, bev, valido, polaridad):
        """Pixeles de cinta: mas OSCUROS que su entorno (cinta oscura) o mas CLAROS (cinta clara)."""
        f = bev.astype(np.float32) * valido
        w = self.c["ventana_fondo"]
        fondo = cv2.blur(f, (w, w)) / np.maximum(cv2.blur(valido.astype(np.float32), (w, w)), 1e-3)
        if polaridad == "clara":
            osc = (f > (1.0 + self.c.get("contraste_clara", 0.22)) * fondo) & valido
        else:
            osc = (f < (1.0 - self.c["contraste"]) * fondo) & valido
        osc = cv2.morphologyEx(osc.astype(np.uint8), cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
        return osc > 0

    # ------------------------------------------------------------------ muestreo
    def _px(self, x, y):
        u = np.round((self.y_max - y) / self.res).astype(int)
        v = np.round((self.x_max - x) / self.res).astype(int)
        return u, v

    def _muestrear(self, osc, valido, P):
        """P (N,2) puntos del suelo -> (oscuro bool, valido bool)."""
        u, v = self._px(P[:, 0], P[:, 1])
        dentro = (u >= 0) & (u < self.nu) & (v >= 0) & (v < self.nv)
        o = np.zeros(len(P), bool)
        va = np.zeros(len(P), bool)
        o[dentro] = osc[v[dentro], u[dentro]]
        va[dentro] = valido[v[dentro], u[dentro]]
        return o, va

    @staticmethod
    def _rachas(b):
        """Rachas de True en b: lista de (inicio, fin) inclusivos."""
        d = np.diff(np.concatenate([[0], b.astype(np.int8), [0]]))
        ini = np.nonzero(d == 1)[0]
        fin = np.nonzero(d == -1)[0] - 1
        return list(zip(ini, fin))

    # ------------------------------------------------------------------ semilla
    def _semilla(self, osc, valido, y_prev):
        c = self.c
        a_min, a_max = c["ancho_cinta"]
        for x in np.arange(self.x_min + 0.04, self.x_min + 0.9, 0.02):
            v = int(round((self.x_max - x) / self.res))
            if v < 0 or v >= self.nv:
                continue
            fila = osc[v] & valido[v]
            cand = []
            for i0, i1 in self._rachas(fila):
                ancho = (i1 - i0 + 1) * self.res
                if a_min <= ancho <= a_max:
                    y = self.y_max - 0.5 * (i0 + i1) * self.res
                    cand.append(y)
            if cand:
                ref = y_prev(x) if y_prev is not None else 0.0
                y = min(cand, key=lambda q: abs(q - ref))
                if y_prev is not None and abs(y - ref) > 0.35:
                    continue
                if y_prev is None and abs(y) > self.c.get("semilla_y_max", 0.6):
                    continue          # sin memoria, solo lineas que empiecen delante del robot
                return np.array([x, y])
        return None

    # ------------------------------------------------------------------ trazo
    def _recorrer(self, osc, valido, p0, d0):
        c = self.c
        paso = c["paso"]
        S = c["semi_busqueda"]
        SB = c["semi_barra"]
        a_min, a_max = c["ancho_cinta"]
        giro_max = math.radians(c["giro_max_paso_deg"])
        offs = np.arange(-S, S + 1e-9, self.res)
        offs_b = np.arange(-SB, SB + 1e-9, self.res)
        p, d = p0.copy(), d0 / np.linalg.norm(d0)
        pts = [p.copy()]
        hueco = 0.0
        n_pasos = n_vistos = 0
        transversales = []
        giro_ult = 0.0                 # giro medio por paso (curvatura del tramo visto)
        s_rec = 0.0                    # distancia recorrida por el trazo
        s_det = []                     # donde se vio cinta normal (para saber si la linea sigue)
        for _ in range(int((self.x_max - self.x_min + 2 * self.y_max) / paso)):
            q = p + paso * d
            n = np.array([-d[1], d[0]])               # normal izquierda
            P = q[None, :] + offs[:, None] * n[None, :]
            o, va = self._muestrear(osc, valido, P)
            if va.mean() < 0.5:
                break                                  # se sale del campo de vision
            n_pasos += 1
            mejor = None
            for i0, i1 in self._rachas(o):
                centro = 0.5 * (offs[i0] + offs[i1])
                if mejor is None or abs(centro) < abs(mejor[0]):
                    mejor = (centro, (i1 - i0 + 1) * self.res, i0, i1)
            if mejor is not None and mejor[2] > 0 and mejor[3] < len(offs) - 1 and a_min <= mejor[1] <= a_max:
                # cinta normal: recentrar y actualizar rumbo
                nuevo = q + mejor[0] * n
                hueco = 0.0
                n_vistos += 1
                s_det.append(s_rec)
            elif mejor is not None and (mejor[2] == 0 or mejor[3] == len(offs) - 1 or mejor[1] > a_max):
                # cinta transversal: medir su extension a cada lado en varios puntos
                # seguidos (si se llega en oblicuo, el primero solo corta un lado)
                izq = der = 0.0
                for k in range(5):
                    qk = q + (0.02 * k) * d
                    Pb = qk[None, :] + offs_b[:, None] * n[None, :]
                    ob, _ = self._muestrear(osc, valido, Pb)
                    k0 = len(offs_b) // 2 + int(round(mejor[0] / self.res))
                    k0 = min(max(k0, 0), len(offs_b) - 1)
                    if not ob[k0]:
                        continue
                    i0 = k0
                    while i0 > 0 and ob[i0 - 1]:
                        i0 -= 1
                    i1 = k0
                    while i1 < len(ob) - 1 and ob[i1 + 1]:
                        i1 += 1
                    izq = max(izq, offs_b[i1])          # extension hacia la izquierda (+)
                    der = max(der, -offs_b[i0])         # extension hacia la derecha
                if izq + der > c["ancho_transversal"]:
                    transversales.append((q.copy(), izq, der, s_rec))
                nuevo = q                      # seguir recto a traves de ella
                n_vistos += 1
                hueco = 0.0
            else:
                # hueco: seguir con la curvatura que traia la linea (no en recta)
                nuevo = q
                hueco += paso
                if hueco > c["hueco_max"]:
                    break
                ca, sa = math.cos(giro_ult), math.sin(giro_ult)
                d = np.array([ca * d[0] - sa * d[1], sa * d[0] + ca * d[1]])
            if hueco == 0.0:
                dn = nuevo - p
                dn /= max(np.linalg.norm(dn), 1e-9)
                ang = math.atan2(d[0] * dn[1] - d[1] * dn[0], float(d @ dn))
                ang = max(-giro_max, min(giro_max, 0.6 * ang))
                giro_ult += 0.25 * (ang - giro_ult)
                ca, sa = math.cos(ang), math.sin(ang)
                d = np.array([ca * d[0] - sa * d[1], sa * d[0] + ca * d[1]])
                pts.append(nuevo.copy())
            p = nuevo
            s_rec += paso
        # Una cinta transversal solo es barra de fin o esquina si la linea NO sigue de frente
        # despues (en la barra y en la esquina no hay nada; una marca intermedia, un cruce o un
        # reflejo si tienen linea detras). Visto con datos reales del 05/10: la marca de 1 m.
        s_det = np.array(s_det)
        trans = []
        for q, izq, der, st in transversales:
            sigue = int(((s_det > st + 0.10) & (s_det < st + 0.45)).sum())
            if sigue < 4:
                trans.append((q, izq, der))
        return np.array(pts), n_pasos, n_vistos, trans

    # ------------------------------------------------------------------ principal
    def procesar(self, gris, t, d_roll=0.0, d_pitch=0.0, y_prev=None, depurar=False):
        """y_prev: funcion x -> y donde se espera la linea (de la estimacion) o None.

        Polaridad: la cinta puede ser OSCURA sobre suelo claro (pista del PDF) o CLARA sobre
        suelo oscuro (pista real del laboratorio). Con `polaridad: auto` se prueba primero la
        ultima que funciono y, si no da una linea con confianza, la otra."""
        t0 = time.perf_counter()
        g = cv2.medianBlur(gris, self.c["mediana"]) if self.c["mediana"] > 1 else gris
        bev, valido = self.vista_pajaro(g, d_roll, d_pitch)
        pol = self.c.get("polaridad", "auto")
        if pol in ("oscura", "clara"):
            orden = [pol]
        elif self.pol_fija is not None:
            orden = [self.pol_fija]       # ya confirmada: no se vuelve a probar la otra
        else:
            orden = [self.pol_ultima, _otra(self.pol_ultima)]
        mejor = None
        for p in orden:
            m = Medida(t=t)
            mask = self._mascara(bev, valido, p)
            if depurar:
                m.bev, m.oscuro = bev, mask
            m = self._analizar(mask, valido, y_prev, m)
            m.polaridad = p
            if mejor is None or m.confianza > mejor.confianza:
                mejor = m
            if m.ok and m.confianza >= 0.5:
                break
        if mejor.ok:
            self.pol_ultima = mejor.polaridad
            # con datos reales, la polaridad contraria se engancha a reflejos y ventanas cuando la
            # buena falla un momento: tras N fotogramas seguros seguidos con una, queda fija
            if mejor.confianza >= 0.8:
                self.racha = self.racha + 1 if mejor.polaridad == self.pol_cand else 1
                self.pol_cand = mejor.polaridad
                if self.pol_fija is None and self.racha >= self.c.get("fijar_polaridad_tras", 15):
                    self.pol_fija = self.pol_cand
        mejor.t_proc_ms = (time.perf_counter() - t0) * 1000
        return mejor

    def _analizar(self, osc, valido, y_prev, m):
        semilla = self._semilla(osc, valido, y_prev)
        if semilla is None and y_prev is not None:
            # la memoria puede estar mal (tras un giro, una perdida...): buscar sin ella
            semilla = self._semilla(osc, valido, None)
            y_prev = None
        if semilla is None:
            return m
        # rumbo inicial: el de la linea esperada o hacia delante
        d0 = np.array([1.0, 0.0])
        if y_prev is not None:
            y1 = y_prev(semilla[0] + 0.2)
            d0 = np.array([0.2, y1 - y_prev(semilla[0])])
        pts, n_pasos, n_vistos, trans = self._recorrer(osc, valido, semilla, d0)
        if len(pts) < 4:
            return m
        m.ok = True
        m.pts = pts
        L = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
        c1 = min(1.0, L / self.c["largo_esperado"])
        c2 = n_vistos / max(n_pasos, 1)
        # suavidad: la cinta es una curva suave (R >= ~1 m: segunda diferencia de ~1 mm cada 4 cm);
        # los trazos falsos sobre muebles o juntas de estanterias salen quebrados (datos reales)
        if len(pts) >= 5:
            quiebre = float(np.median(np.linalg.norm(pts[2:] - 2 * pts[1:-1] + pts[:-2], axis=1)))
        else:
            quiebre = 0.0
        c3 = math.exp(-(quiebre / self.c.get("quiebre_max", 0.008)) ** 2)
        m.quiebre = quiebre
        m.confianza = c1 * (0.4 + 0.6 * c2) * c3
        # parabola y = a + b x + c x^2 en el tramo cercano (0.8 m) -> desplazamiento lateral
        # en x = 0 (bajo los pies) y angulo; la parabola no se sesga en las curvas como
        # una recta extrapolada. Solo es fiable si el trazo empieza cerca (zona ciega IR ~0.25 m).
        cerca = pts[pts[:, 0] < pts[0, 0] + 0.8]
        if len(cerca) >= 8 and np.ptp(cerca[:, 0]) > 0.35:
            c2, b, a = np.polyfit(cerca[:, 0], cerca[:, 1], 2)
        elif len(cerca) >= 3 and np.ptp(cerca[:, 0]) > 0.1:
            b, a = np.polyfit(cerca[:, 0], cerca[:, 1], 1)
        else:
            dd = pts[min(3, len(pts) - 1)] - pts[0]
            b = dd[1] / max(dd[0], 1e-3)
            a = pts[0, 1] - b * pts[0, 0]
        m.e_lat = float(a)
        m.angulo = float(math.atan(b))
        m.e_lat_fiable = bool(pts[0, 0] < 0.45 and abs(pts[0, 1]) < 0.4)
        # curvatura por tres puntos del trazo
        if len(pts) >= 9:
            p1, p2, p3 = pts[0], pts[len(pts) // 2], pts[-1]
            a_, b_, c_ = np.linalg.norm(p2 - p1), np.linalg.norm(p3 - p2), np.linalg.norm(p3 - p1)
            area2 = (p2[0] - p1[0]) * (p3[1] - p1[1]) - (p2[1] - p1[1]) * (p3[0] - p1[0])
            m.curvatura = float(2 * area2 / max(a_ * b_ * c_, 1e-6))
        # transversales: la primera clara decide
        # barra de fin (60 cm, centrada): ~0.3 m a cada lado. Esquina: un solo lado y mas
        # larga que media barra (la linea sigue 2 m hacia ese lado).
        sb = self.c["semi_barra"]
        for q, izq, der in trans:
            if izq > 0.15 and der > 0.15:
                m.fin = (float(q[0]), float(q[1]))
            elif max(izq, der) >= sb - 0.02 and min(izq, der) < 0.10:
                m.esquina = (float(q[0]), float(q[1]), 1 if izq > der else -1)
            else:
                continue
            break
        self.ultimo = pts
        return m
