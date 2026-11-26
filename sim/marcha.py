"""Planta cinematica que sustituye al control de marcha de Unitree (FSM 201).

El equipo NO escribe el control de las piernas: manda Move(vx, vy, vyaw) y lo que le
importa es como responde el cuerpo (retardo, constante de tiempo, deriva, balanceo).
Esto es lo que se modela aqui, con los parametros de config_sim.yaml > marcha:

    orden RPC --(retardo)--> objetivo = ganancia * orden, saturado
    v_real    = primer orden hacia el objetivo (tau, aceleracion maxima) + ruido
    rumbo     += deriva (signo aleatorio por tirada) mientras anda
    cuerpo    = bote (1.43 Hz), vaiven lateral, roll, pitch y yaw de la marcha

La base se mueve cinematicamente (no hay caidas: un error de control se ve en el
registro, no tirando el robot). Las piernas siguen PISADAS de verdad: el pie de apoyo
queda fijo en el suelo y el de vuelo va de donde despego a donde toca aterrizar (medio
paso por delante de donde estara el cuerpo, a la anchura de cadera); los angulos salen
de cinematica inversa (Piernas). Asi los pies no patinan.
"""

import collections
import math
import random

import mujoco
import numpy as np

PIERNA_IZQ = ["left_hip_yaw_joint", "left_hip_pitch_joint", "left_hip_roll_joint",
              "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint"]
PIERNA_DER = [n.replace("left", "right") for n in PIERNA_IZQ]

# Postura de pie (rad). Brazos colgando, algo separados, para no tapar nada.
# Rodillas flexionadas (como anda el H1-2): la pierna alcanza ~0.29 m hacia delante sin
# llegar a estirarse, que es donde la cinematica inversa se vuelve singular.
POSTURA = {
    "hip_pitch_joint": -0.42, "knee_joint": 0.88, "ankle_pitch_joint": -0.46,
    "left_shoulder_pitch_joint": 0.25, "right_shoulder_pitch_joint": 0.25,
    "left_shoulder_roll_joint": 0.15, "right_shoulder_roll_joint": -0.15,
    "left_elbow_joint": 0.45, "right_elbow_joint": 0.45,
}


def _qadr(m, nombre):
    return m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, nombre)]


class Piernas:
    """Cinematica inversa de las dos piernas (6 GDL cada una) por minimos cuadrados
    amortiguados con los jacobianos de MuJoCo: lleva el tobillo (ankle_roll_link) a la
    pisada, con el pie plano y orientado segun su yaw."""

    def __init__(self, model, q_pie, altura):
        self.m = model
        self.d = mujoco.MjData(model)
        self.cuerpos, self.qadr, self.dadr, self.rangos = [], [], [], []
        for pierna, nombre in ((PIERNA_IZQ, "left_ankle_roll_link"), (PIERNA_DER, "right_ankle_roll_link")):
            jid = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in pierna]
            self.qadr.append(np.array([model.jnt_qposadr[j] for j in jid]))
            self.dadr.append(np.array([model.jnt_dofadr[j] for j in jid]))
            # rangos de MARCHA (mucho mas estrechos que los mecanicos): evitan que la
            # cinematica inversa salte a soluciones absurdas (pierna plegada, cadera girada)
            self.rangos.append(np.array([[-0.35, 0.35], [-1.3, 0.6], [-0.35, 0.35],
                                         [0.10, 1.9], [-0.85, 0.45], [-0.25, 0.25]]))
            self.cuerpos.append(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, nombre))
        # pisada nominal: tobillos con el robot de pie, en el marco de la pelvis
        d = self.d
        d.qpos[:] = q_pie
        adr = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "floating_base_joint")]
        self.adr_base = adr
        d.qpos[adr:adr + 3] = [0, 0, altura]
        d.qpos[adr + 3:adr + 7] = [1, 0, 0, 0]
        mujoco.mj_kinematics(model, d)
        self.offset = [d.xpos[b][:2].copy() for b in self.cuerpos]
        self.z0 = float(np.mean([d.xpos[b][2] for b in self.cuerpos]))
        self.q0 = [q_pie[a].copy() for a in self.qadr]
        self.reiniciar()
        self.jp = np.zeros((3, model.nv))
        self.jr = np.zeros((3, model.nv))
        self._J = np.zeros((6, 6))
        self._e = np.zeros(6)
        self._I6 = np.eye(6)

    def reiniciar(self):
        self.q_ant = [self.q0[i].copy() for i in (0, 1)]
        self.q_ult = [q.copy() for q in self.q_ant]
        self.t_ult = -1e9

    def resolver(self, qpos, pies, alto, t, iteraciones=1):
        """Una iteracion por paso de simulacion, partiendo de la solucion anterior: el
        objetivo se mueve poco entre pasos y asi la pierna lo sigue sin coste extra."""
        m, d = self.m, self.d
        d.qpos[:] = qpos
        for a, q in zip(self.qadr, self.q_ant):
            d.qpos[a] = q
        I6 = self._I6
        for it in range(iteraciones + 2):
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)          # mj_jac necesita cdof
            err_max = 0.0
            for i in (0, 1):
                b = self.cuerpos[i]
                x, y, yaw = pies[i]
                e = self._e
                e[0] = x - d.xpos[b][0]
                e[1] = y - d.xpos[b][1]
                e[2] = self.z0 + alto[i] - d.xpos[b][2]
                R = d.xmat[b].reshape(3, 3)
                c, s = math.cos(yaw), math.sin(yaw)
                Rt = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])   # filas = columnas de Rz(yaw)
                e[3:] = 0.5 * np.cross(R.T, Rt).sum(axis=0)
                err_max = max(err_max, abs(e).max())
                mujoco.mj_jacBody(m, d, self.jp, self.jr, b)
                J = self._J
                J[:3] = self.jp[:, self.dadr[i]]
                J[3:] = self.jr[:, self.dadr[i]]
                dq = J.T @ np.linalg.solve(J @ J.T + 2e-3 * I6, e)
                a = self.qadr[i]
                dq += 0.02 * (self.q0[i] - d.qpos[a])     # leve atraccion a la postura de pie
                n = np.linalg.norm(dq)
                if n > 0.15:                     # paso acotado: nada de saltos
                    dq *= 0.15 / n
                d.qpos[a] = np.clip(d.qpos[a] + dq, self.rangos[i][:, 0], self.rangos[i][:, 1])
            if it + 1 >= iteraciones and err_max < 0.01:
                break
        for i in (0, 1):
            a = self.qadr[i]
            self.q_ant[i] = d.qpos[a].copy()
            qpos[a] = self.q_ant[i]


class Orden:
    __slots__ = ("t", "v", "duracion")

    def __init__(self, t, v, duracion):
        self.t, self.v, self.duracion = t, v, duracion


class Marcha:
    def __init__(self, model, cfg, semilla=None):
        self.m = model
        c = cfg["marcha"]
        self.c = c
        self.rng = random.Random(semilla)
        self.retardo = float(c["retardo_s"])
        self.tau = np.array(c["tau_s"], float)
        self.acel = np.array(c["acel_max"], float)
        self.vmax = np.array(c["v_max"], float)
        self.gan = np.array(c["ganancia"], float)
        self.sig_ruido = np.array(c["ruido_vel"], float)
        self.f_paso = float(c["cadencia_hz"])

        self.adr_libre = _qadr(model, "floating_base_joint")
        self.adr = {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j): model.jnt_qposadr[j]
                    for j in range(model.njnt)}
        self.q_pie = np.zeros(model.nq)
        self._postura_base()
        self.altura = self._altura_de_pie()

        self.piernas = Piernas(model, self.q_pie, self.altura)
        self.ordenes = collections.deque(maxlen=200)
        self.reiniciar(0.0, 0.0, 0.0, 0.0)

    # ------------------------------------------------------------------ montaje
    def _postura_base(self):
        q = self.q_pie
        q[self.adr_libre + 3] = 1.0
        for nombre, val in POSTURA.items():
            for lado in ("", "left_", "right_"):
                if lado + nombre in self.adr:
                    q[self.adr[lado + nombre]] = val

    def _altura_de_pie(self):
        """Altura de la pelvis que deja las suelas de los pies a ras de suelo."""
        d = mujoco.MjData(self.m)
        d.qpos[:] = self.q_pie
        d.qpos[self.adr_libre + 2] = 1.0
        mujoco.mj_kinematics(self.m, d)
        zmin = 10.0
        for b in ("left_ankle_roll_link", "right_ankle_roll_link"):
            bid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, b)
            for g in range(self.m.ngeom):
                if self.m.geom_bodyid[g] != bid or self.m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                    continue
                mid = self.m.geom_dataid[g]
                a, n = self.m.mesh_vertadr[mid], self.m.mesh_vertnum[mid]
                v = self.m.mesh_vert[a:a + n]
                R = d.geom_xmat[g].reshape(3, 3)
                zmin = min(zmin, float((v @ R.T + d.geom_xpos[g])[:, 2].min()))
        return 1.0 - zmin

    # ------------------------------------------------------------------ estado
    def reiniciar(self, t, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw
        self.v = np.zeros(3)          # velocidad real en el marco del robot
        self.ruido = np.zeros(3)
        self.fase = 0.0               # fase del ciclo de marcha (2 pasos)
        self.amp = 1.0 if self.c["marcha_en_sitio"] else 0.0
        self.signo_deriva = self.rng.choice([-1.0, 1.0])
        self.ordenes.clear()
        self.t = t
        self.parado_emergencia = False
        # pisadas: [x, y, yaw] de cada pie (0 izquierdo, 1 derecho) en el mundo
        self.pies = [self._pie_nominal(i, x, y, yaw) for i in (0, 1)]
        self.pie_ini = [p.copy() for p in self.pies]
        self.pie_obj = [p.copy() for p in self.pies]
        self.paso_idx = None
        self.vuelo = [0.0, 0.0]
        self.piernas.reiniciar()          # progreso del vuelo de cada pie (0..1, 0 = apoyo)

    def _pie_nominal(self, i, x, y, yaw):
        ox, oy = self.piernas.offset[i]
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([x + c * ox - s * oy, y + s * ox + c * oy, yaw])

    def _pisadas(self, dt):
        """Maquina de pisadas: que pie vuela, desde donde y hasta donde."""
        if self.amp < 0.05:
            self.vuelo = [0.0, 0.0]
            return
        T = 1.0 / self.f_paso                      # duracion de un paso
        idx = int(self.fase // math.pi)            # 0: vuela el izquierdo, 1: el derecho
        u = (self.fase % math.pi) / math.pi        # progreso del paso
        i = idx
        if idx != self.paso_idx:                   # empieza un paso: despega el pie i
            self.paso_idx = idx
            self.pie_ini[i] = self.pies[i].copy()
        sw = min(max((u - 0.1) / 0.8, 0.0), 1.0)
        if sw >= 1.0:                               # ya aterrizo: el pie queda donde esta
            self.pies[i] = self.pie_obj[i].copy()
            self.vuelo = [0.0, 0.0]
            return
        # destino: medio paso por delante de donde estara el cuerpo al aterrizar
        t_rest = max(0.0, 0.9 - u) * T
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vw = np.array([c * self.v[0] - s * self.v[1], s * self.v[0] + c * self.v[1]])
        yaw_l = self.yaw + self.v[2] * t_rest
        xb, yb = np.array([self.x, self.y]) + vw * (t_rest + 0.5 * T)
        obj = self._pie_nominal(i, xb, yb, yaw_l)
        # alcance de la pierna: el destino a menos de 0.30 m de su posicion nominal
        # bajo la cadera (cada pie avanza DOS pasos por ciclo: 2 v T)
        nom = self._pie_nominal(i, self.x, self.y, self.yaw)
        d = obj[:2] - nom[:2]
        n = np.linalg.norm(d)
        if n > 0.30:
            obj[:2] = nom[:2] + d * 0.30 / n
        self.pie_obj[i] = obj
        k = sw * sw * (3 - 2 * sw)
        self.pies[i] = self.pie_ini[i] + k * (obj - self.pie_ini[i])
        self.pies[i][2] = self.pie_ini[i][2] + k * math.atan2(math.sin(obj[2] - self.pie_ini[i][2]),
                                                              math.cos(obj[2] - self.pie_ini[i][2]))
        self.vuelo = [0.0, 0.0]
        self.vuelo[i] = sw if 0.0 < sw < 1.0 else 0.0

    def recibir(self, t, vx, vy, vyaw, duracion):
        """Lo llama el servidor RPC al recibir SetVelocity."""
        self.ordenes.append(Orden(t, np.array([vx, vy, vyaw], float), float(duracion)))

    def parada_emergencia(self):
        self.parado_emergencia = True
        self.ordenes.clear()

    def objetivo(self, t):
        """Orden en vigor en t, vista a traves del retardo."""
        efectiva = None
        for o in self.ordenes:
            if o.t + self.retardo <= t:
                efectiva = o
            else:
                break
        if efectiva is None:
            return np.zeros(3)
        if t - (efectiva.t + self.retardo) > efectiva.duracion:
            return np.zeros(3)          # Move(duration=1): sin ordenes nuevas, para solo
        # tira las ordenes ya superadas
        while len(self.ordenes) > 1 and self.ordenes[1].t + self.retardo <= t:
            self.ordenes.popleft()
        return np.clip(self.gan * efectiva.v, -self.vmax, self.vmax)

    def paso(self, t, dt):
        self.t = t
        obj = np.zeros(3) if self.parado_emergencia else self.objetivo(t)
        dv = (obj - self.v) * np.minimum(dt / self.tau, 1.0)
        dv = np.clip(dv, -self.acel * dt, self.acel * dt)
        self.v += dv
        if self.parado_emergencia:
            self.v[:] = 0.0

        andando = np.abs(obj).max() > 1e-3 or np.abs(self.v).max() > 0.02
        # ruido de velocidad (paseo filtrado, tau 0.5 s), solo andando
        a = dt / 0.5
        self.ruido += -a * self.ruido + self.sig_ruido * math.sqrt(2 * a) * np.array(
            [self.rng.gauss(0, 1) for _ in range(3)])
        v = self.v + (self.ruido if andando else 0.0)
        wz = v[2]
        if andando:
            wz += self.signo_deriva * math.radians(self.c["deriva_deg_s"]) * min(
                1.0, (abs(self.v[0]) + abs(self.v[1])) / 0.2)

        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * v[0] - s * v[1]) * dt
        self.y += (s * v[0] + c * v[1]) * dt
        self.yaw = (self.yaw + wz * dt + math.pi) % (2 * math.pi) - math.pi

        # amplitud de la marcha: en sitio siempre, si no solo andando
        objetivo_amp = 1.0 if (self.c["marcha_en_sitio"] and not self.parado_emergencia) or andando else 0.0
        self.amp += (objetivo_amp - self.amp) * min(dt / 0.3, 1.0)
        if self.amp > 1e-3:
            self.fase = (self.fase + 2 * math.pi * (self.f_paso / 2.0) * dt) % (2 * math.pi)
        self._pisadas(dt)
        self.v_aplicada = v

    # ------------------------------------------------------------------ pose
    def qpos(self, out):
        c = self.c
        A = self.amp
        f = self.fase
        out[:] = self.q_pie
        # cuerpo
        # el cuerpo se carga sobre el pie de apoyo: vuela el izquierdo (f en 0..pi) -> a la derecha
        vaiven = -A * c["vaiven_y_m"] * math.sin(f)
        bote = A * c["bote_z_m"] * math.cos(2 * f)
        roll = A * math.radians(c["roll_deg"]) * math.sin(f)
        pitch = (A * math.radians(c["pitch_deg"]) * math.sin(2 * f)
                 + math.radians(c["inclinacion_por_vx_deg"]) * self.v[0])
        yaw = self.yaw + A * math.radians(c["yaw_deg"]) * math.sin(f)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        a = self.adr_libre
        out[a + 0] = self.x - sy * vaiven
        out[a + 1] = self.y + cy * vaiven
        out[a + 2] = self.altura + bote
        q = np.zeros(4)
        # "zyx" en minuscula = ejes moviles: R = Rz(yaw) Ry(pitch) Rx(roll)
        mujoco.mju_euler2Quat(q, np.array([yaw, pitch, roll]), "zyx")
        out[a + 3:a + 7] = q
        # piernas por cinematica inversa hacia las pisadas
        alto = [0.08 * math.sin(math.pi * v) * A for v in self.vuelo]
        self.piernas.resolver(out, self.pies, alto, self.t)
        # brazos: balanceo opuesto a las piernas
        for lado, off in (("left", math.pi), ("right", 0.0)):
            out[self.adr[f"{lado}_shoulder_pitch_joint"]] += 0.15 * A * math.cos(f + off) * (0.3 + abs(self.v[0]))
        return out
