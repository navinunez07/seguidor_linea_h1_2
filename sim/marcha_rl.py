"""Marcha con FISICA: la politica de aprendizaje por refuerzo del H1-2 de unitree_rl_gym.

Sustituye a la planta cinematica (marcha.py). El robot camina de verdad en MuJoCo:
los pies empujan el suelo, el cuerpo se balancea por la dinamica y PUEDE CAERSE.

Politica: deploy/pre_train/h1_2/motion.pt de unitree_rl_gym (BSD-3, Unitree). Es un
LSTM entrenado con PPO que controla las 12 juntas de las piernas (torso y brazos fijos).
NO es el controlador del firmware del robot (FSM 201, cerrado): es el ejemplo publico de
Unitree, que hace lo mismo: recibe (vx, vy, vyaw) y mueve las piernas.

Cada 20 ms (50 Hz) la red recibe 47 numeros:
    [0:3]   velocidad angular del cuerpo * 0.25
    [3:6]   gravedad proyectada en el cuerpo (inclinacion)
    [6:9]   orden (vx, vy, vyaw) * (2, 2, 0.25)
    [9:21]  angulos de las juntas - postura nominal
    [21:33] velocidades de las juntas * 0.05
    [33:45] accion anterior
    [45:47] sin y cos de la fase de marcha (ciclo de 0.8 s)
y devuelve 12 acciones: angulo objetivo = 0.25 * accion + postura nominal. Un PD a 500 Hz
convierte el objetivo en par: tau = kp (q_obj - q) - kd dq.
"""

import collections
import math
import os

import mujoco
import numpy as np
import torch
import yaml

PIERNAS = ["left_hip_yaw_joint", "left_hip_pitch_joint", "left_hip_roll_joint",
           "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
           "right_hip_yaw_joint", "right_hip_pitch_joint", "right_hip_roll_joint",
           "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint"]


def _gravedad(q):
    w, x, y, z = q
    return np.array([2 * (-z * x + w * y), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)])


class Orden:
    __slots__ = ("t", "v", "duracion")

    def __init__(self, t, v, duracion):
        self.t, self.v, self.duracion = t, v, duracion


class MarchaRL:
    """Misma interfaz que marcha.Marcha (recibir, objetivo, reiniciar, parada_emergencia,
    x, y, yaw, v...), pero el estado es el de la simulacion fisica en `data`."""

    fisica = True

    def __init__(self, model, data, cfg, raiz):
        self.m, self.d = model, data
        c = cfg["marcha_rl"]
        self.c = c
        base = os.path.normpath(os.path.join(raiz, c["repositorio"]))
        with open(os.path.join(base, "deploy/deploy_mujoco/configs/h1_2.yaml")) as f:
            p = yaml.safe_load(f)
        self.politica = torch.jit.load(os.path.join(base, "deploy/pre_train/h1_2/motion.pt"))
        self.politica.eval()
        self.kp = np.array(p["kps"], float)
        self.kd = np.array(p["kds"], float)
        self.q0 = np.array(p["default_angles"], float)
        self.esc_w = p["ang_vel_scale"]
        self.esc_q = p["dof_pos_scale"]
        self.esc_dq = p["dof_vel_scale"]
        self.esc_a = p["action_scale"]
        self.esc_cmd = np.array(p["cmd_scale"], float)
        self.decim = int(p["control_decimation"])
        self.periodo = float(c["periodo_marcha_s"])          # 0.8 s en el entrenamiento
        model.opt.timestep = float(p["simulation_dt"])        # 0.002 s
        self.dt = model.opt.timestep

        jid = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in PIERNAS]
        self.qadr = np.array([model.jnt_qposadr[j] for j in jid])
        self.dadr = np.array([model.jnt_dofadr[j] for j in jid])
        self.act = np.array([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in PIERNAS])
        self.retardo = float(c["retardo_s"])
        # Acondicionamiento de la orden para que la respuesta se parezca a la del H1-2 REAL
        # (escalones medidos el 03/10/2026, RESULTADOS.md del repo h1_2_utec): la politica sola
        # responde en ~0.1 s y gira el 77 %; el robot tarda ~0.5 s y gira el 95 %.
        self.tau_f = np.array(c.get("tau_filtro_s", [0.0, 0.0, 0.0]), float)
        self.g_extra = np.array(c.get("ganancia_extra", [1.0, 1.0, 1.0]), float)
        self.deriva_extra = float(c.get("deriva_extra_rad_s", 0.0))
        self.diagonal = float(c.get("diagonal_por_vx", 0.0))
        self.vmax = np.array(c["v_max"], float)
        self.altura0 = float(c["altura_inicial"])
        self.ordenes = collections.deque(maxlen=200)
        self.obs = np.zeros(47, np.float32)
        self.reinicios = 0
        self.reiniciar(0.0, 0.0, 0.0, 0.0)

    # ------------------------------------------------------------------ ordenes
    def recibir(self, t, vx, vy, vyaw, duracion):
        self.ordenes.append(Orden(t, np.array([vx, vy, vyaw], float), float(duracion)))

    def parada_emergencia(self):
        # L2+B: aqui el robot se queda de pie quieto (en el real pasaria a amortiguar)
        self.parado_emergencia = True
        self.ordenes.clear()

    def objetivo(self, t):
        efectiva = None
        for o in self.ordenes:
            if o.t + self.retardo <= t:
                efectiva = o
            else:
                break
        if efectiva is None or self.parado_emergencia:
            return self._ancla()
        if t - (efectiva.t + self.retardo) > efectiva.duracion:
            return self._ancla()        # Move(duration=1): sin ordenes nuevas, para solo
        while len(self.ordenes) > 1 and self.ordenes[1].t + self.retardo <= t:
            self.ordenes.popleft()
        self.ancla = None
        v = np.clip(efectiva.v, -self.vmax, self.vmax)
        # como el robot real: andando no baja de una velocidad minima (h1_2_utec: vx 0.116 -> 0.17-0.20)
        vmin = float(self.c.get("vx_minima_orden", 0.0))
        if 0.02 < v[0] < vmin:
            v = v.copy()
            v[0] = vmin
        return v

    def _ancla(self):
        """Sin orden: mantener la pose. La politica de unitree_rl_gym, con orden cero, se
        va girando (~3.6 grados/s) y desplazando; el control de marcha del robot real se
        queda quieto. Esta correccion (solo del simulador) lo imita. Desactivable con
        marcha_rl.anclar_en_reposo: false."""
        if not self.c.get("anclar_en_reposo", True):
            return np.zeros(3)
        if self.ancla is None:
            self.ancla = (self.x, self.y, self.yaw)
        x0, y0, yaw0 = self.ancla
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ex, ey = x0 - self.x, y0 - self.y
        e = np.array([c * ex + s * ey, -s * ex + c * ey,
                      math.atan2(math.sin(yaw0 - self.yaw), math.cos(yaw0 - self.yaw))])
        u = np.array([1.0, 1.0, 1.5]) * e
        u[2] -= 0.063                  # su giro propio en reposo (medido)
        return np.clip(u, [-0.15, -0.15, -0.4], [0.15, 0.15, 0.4])

    # ------------------------------------------------------------------ estado
    def reiniciar(self, t, x, y, yaw):
        d = self.d
        mujoco.mj_resetData(self.m, d)
        d.qpos[0:3] = [x, y, self.altura0]
        d.qpos[3:7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        d.qpos[self.qadr] = self.q0
        d.qvel[:] = 0
        mujoco.mj_forward(self.m, d)
        self.accion = np.zeros(12, np.float32)
        self.q_obj = self.q0.copy()
        self.politica.hidden_state.zero_()
        self.politica.cell_state.zero_()
        self.n = 0
        self.ordenes.clear()
        self.parado_emergencia = False
        self.caido = False
        self.signo_deriva = 0.0          # la deriva sale de la propia dinamica
        self.cmd = np.zeros(3)
        self.cmd_f = np.zeros(3)
        self.ancla = None
        self.reinicios = getattr(self, "reinicios", 0) + 1

    @property
    def x(self):
        return float(self.d.qpos[0])

    @property
    def y(self):
        return float(self.d.qpos[1])

    @property
    def yaw(self):
        w, x, y, z = self.d.qpos[3:7]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    @property
    def v(self):
        """(vx, vy, vyaw) en el marco del robot (horizontal)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vw = self.d.qvel[0:2]
        return np.array([c * vw[0] + s * vw[1], -s * vw[0] + c * vw[1], float(self.d.qvel[5])])

    # ------------------------------------------------------------------ fisica
    def _caida(self):
        g = _gravedad(self.d.qpos[3:7])
        # de pie la gravedad proyectada es (0, 0, -1): inclinado mas de 60 grados si gz > -0.5
        return self.d.qpos[2] < 0.55 or g[2] > -0.5

    def pasos(self, n, t):
        """Avanza n pasos de fisica (dt = 2 ms); la politica corre cada `decim` pasos."""
        m, d = self.m, self.d
        for _ in range(n):
            if self.caido:
                d.ctrl[self.act] = -2.0 * d.qvel[self.dadr]      # sin politica: amortiguar
                mujoco.mj_step(m, d)
                continue
            d.ctrl[self.act] = self.kp * (self.q_obj - d.qpos[self.qadr]) - self.kd * d.qvel[self.dadr]
            mujoco.mj_step(m, d)
            self.n += 1
            if self.n % self.decim == 0:
                self._politica(t)
                if self._caida():
                    self.caido = True

    def _politica(self, t):
        d, o = self.d, self.obs
        u = self.objetivo(t)
        dtp = self.dt * self.decim
        k = np.where(self.tau_f > 0, np.minimum(dtp / np.maximum(self.tau_f, 1e-6), 1.0), 1.0)
        self.cmd_f += k * (u - self.cmd_f)
        self.cmd = self.cmd_f * self.g_extra
        if self.ancla is None and np.abs(u[:2]).max() > 1e-3:
            self.cmd[2] += self.deriva_extra          # solo andando, como la deriva real
            # avance en diagonal del robot real (vy de la politica ~0.7 de lo pedido)
            self.cmd[1] += self.diagonal * self.cmd[0] / 0.7
        fase = (self.n * self.dt) % self.periodo / self.periodo
        o[0:3] = d.qvel[3:6] * self.esc_w
        o[3:6] = _gravedad(d.qpos[3:7])
        o[6:9] = self.cmd * self.esc_cmd
        o[9:21] = (d.qpos[self.qadr] - self.q0) * self.esc_q
        o[21:33] = d.qvel[self.dadr] * self.esc_dq
        o[33:45] = self.accion
        o[45] = math.sin(2 * math.pi * fase)
        o[46] = math.cos(2 * math.pi * fase)
        with torch.no_grad():
            self.accion = self.politica(torch.from_numpy(o).unsqueeze(0)).numpy().squeeze().astype(np.float32)
        self.q_obj = self.accion * self.esc_a + self.q0

    # compatibilidad con la marcha cinematica
    def paso(self, t, dt):
        pass

    def qpos(self, out):
        return out
