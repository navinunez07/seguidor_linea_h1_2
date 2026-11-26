#!/usr/bin/env python3
"""Puente MuJoCo <-> SDK de Unitree para el reto del seguidor de linea del H1-2.

Hace de "robot" para que el codigo del equipo corra SIN CAMBIOS (salvo --iface lo):

  * Servicio RPC "loco" (el de LocoClient): SetVelocity / Move / StopMove, GetFsmId...
    Move con duration=1 s: si dejan de llegar ordenes, el robot para solo.
  * rt/lowstate (unitree_hg LowState_) a 500 Hz: IMU (cuaternion, rpy, giroscopo,
    acelerometro) y las 27 juntas, motorstate = 0, mode_machine.
  * D435i: color 640x480 bgr8, profundidad z16, IR1 e IR2 y8 a 30 fps, con los
    intrinsecos medidos, en memoria compartida. El paquete pyrealsense2 de
    ../pyrealsense2_sim la lee con la misma API que el pyrealsense2 real.
  * Verdad de terreno (lo que en el robot se mide con cinta): error lateral de cada
    pie, distancia de parada respecto de la barra, roll/pitch maximos -> CSV + JSON
    por tirada en registros_sim/.

Mando simulado (teclear en este terminal + ENTER):
    1..5  ir a la salida del nivel N (5 = pista real del laboratorio)
    r     volver a la salida del nivel actual
    b     L2+B: parada de emergencia (FSM 1, el robot se queda quieto)
    u     L2+UP: FSM 201 (lista para andar)  s  estado   q  salir

Uso:
    python3 puente_sim.py [--nivel 1] [--sin-visor] [--aleatorio]
"""

import argparse
import csv
import json
import math
import os
import signal
import struct
import sys
import threading
import time

import cv2
import numpy as np
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
SDK = os.path.normpath(os.path.join(RAIZ, "..", "unitree_sdk2_python"))
if SDK not in sys.path:
    sys.path.insert(0, SDK)

import mujoco  # noqa: E402

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher  # noqa: E402
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_  # noqa: E402
from unitree_sdk2py.rpc.server import Server  # noqa: E402

import camara_shm  # noqa: E402
import escena  # noqa: E402
from estado_shm import EstadoCompartido  # noqa: E402
from marcha import Marcha  # noqa: E402
from marcha_rl import MarchaRL  # noqa: E402
from pista import NIVELES  # noqa: E402

FSM_ANDAR = (201, 204)
G = 9.81


def envolver(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def log(*a):
    print("[puente]", *a, flush=True)


# ============================================================================ RPC
class ServidorLoco(Server):
    """El servicio 'loco' del H1-2 (unitree_sdk2py.h1.loco.h1_loco_api)."""

    def __init__(self, puente):
        super().__init__("loco")
        self.p = puente

    def Init(self):
        self._SetApiVersion("2.0.0.0")
        for api, h in ((8001, self._get_fsm_id), (8002, self._get_fsm_mode),
                       (8003, self._get_cero), (8004, self._get_cero), (8005, self._get_cero),
                       (8006, self._get_cero),
                       (8101, self._set_fsm_id), (8102, self._ok), (8103, self._ok),
                       (8104, self._ok), (8105, self._set_velocity)):
            self._RegistHandler(api, h, False)

    def _get_fsm_id(self, _):
        return 0, json.dumps({"data": self.p.fsm})

    def _get_fsm_mode(self, _):
        return 0, json.dumps({"data": 0 if self.p.fsm in FSM_ANDAR else 1})

    def _get_cero(self, _):
        return 0, json.dumps({"data": 0})

    def _ok(self, _):
        return 0, ""

    def _set_fsm_id(self, param):
        # En el H1-2 de la capacitacion el SDK NO cambia la FSM: solo el mando.
        try:
            pedido = json.loads(param).get("data")
        except Exception:
            pedido = None
        log(f"SetFsmId({pedido}) ignorado: la FSM solo se cambia con el mando ('u' / 'b').")
        return 0, ""

    def _set_velocity(self, param):
        try:
            p = json.loads(param)
            vx, vy, wz = (float(v) for v in p["velocity"])
            dur = float(p.get("duration", 1.0))
        except Exception:
            return 3102, ""
        self.p.orden_recibida(vx, vy, wz, dur)
        return 0, ""


# ============================================================================ puente
class Puente:
    def __init__(self, cfg, nivel, visor=True, aleatorio=False):
        self.cfg = cfg
        self.aleatorio = aleatorio
        self.model, self.pistas = escena.construir(cfg)
        self.model.opt.timestep = 0.002
        self.data = mujoco.MjData(self.model)
        self.id_acc = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "sim_acc")
        self.id_gyro = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "sim_gyro")
        self.fisica = cfg.get("tipo_marcha", "rl") == "rl"
        if self.fisica:
            self.marcha = MarchaRL(self.model, self.data, cfg, RAIZ)
        else:
            self.marcha = Marcha(self.model, cfg)
        self.lock = threading.Lock()
        self.vivo = True
        self.visor = visor
        self.fsm = int(cfg["robot"]["fsm_inicial"])
        self.nivel = nivel
        self.t0 = time.time()
        self.n_ordenes = 0
        self.ultima_orden = (0.0, 0.0, 0.0, 0.0)
        self.intervenciones = 0

        m = self.model
        self.id_imu = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self.adr_mot = [m.jnt_qposadr[m.actuator_trnid[i, 0]] for i in range(m.nu)]
        self.dadr_mot = [m.jnt_dofadr[m.actuator_trnid[i, 0]] for i in range(m.nu)]
        self.pies = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b)
                     for b in ("left_ankle_roll_link", "right_ankle_roll_link")]
        self.vert_pie = self._vertices_pie()

        # estado de la IMU (lo escribe el lazo de simulacion, lo lee el publicador)
        self.imu = dict(quat=[1.0, 0, 0, 0], rpy=[0.0] * 3, gyro=[0.0] * 3, acc=[0, 0, G])
        self._prev = None
        self.nombre_estado = cfg["camara"]["shm"] + "_estado"
        self.estado = EstadoCompartido(self.nombre_estado, m.nq, m.nu, crear=True)

        # con otro dominio DDS (simuladores en paralelo) los registros van a su propia carpeta
        carpeta = cfg["registro"]["carpeta"]
        if cfg["dds"]["dominio"] != 0:
            carpeta = os.path.join(carpeta, f"dominio_{cfg['dds']['dominio']}")
        self.registro = RegistroVerdad(self, os.path.join(RAIZ, carpeta))
        self.ir_a_nivel(nivel)

    # ------------------------------------------------------------------ utilidades
    def _vertices_pie(self):
        m = self.model
        out = []
        for bid in self.pies:
            vs = []
            for g in range(m.ngeom):
                if m.geom_bodyid[g] == bid and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                    mid = m.geom_dataid[g]
                    a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
                    v = m.mesh_vert[a:a + n][::7]
                    # al marco del cuerpo: geom_pos/geom_quat
                    R = np.zeros(9)
                    mujoco.mju_quat2Mat(R, m.geom_quat[g])
                    vs.append(v @ R.reshape(3, 3).T + m.geom_pos[g])
            out.append(np.vstack(vs))
        return out

    def puntos_pie(self, i):
        bid = self.pies[i]
        R = self.data.xmat[bid].reshape(3, 3)
        return self.vert_pie[i] @ R.T + self.data.xpos[bid]

    def ahora(self):
        return time.time() - self.t0

    # ------------------------------------------------------------------ mando
    def ir_a_nivel(self, n):
        self.registro.cerrar("cambio de nivel / reinicio")
        self.nivel = n
        x, y, yaw = self.pistas[n].pose_salida()
        if self.aleatorio:
            import random
            x += random.uniform(-0.05, 0.05)
            y += random.uniform(-0.05, 0.05)
            yaw += math.radians(random.uniform(-3, 3))
        with self.lock:
            self.marcha.reiniciar(self.ahora(), x, y, yaw)
            self.marcha.qpos(self.data.qpos)
            if not self.fisica:
                self._cinematica()
            self.estado.qpos[:] = self.data.qpos
            self._prev = None
        log(f"nivel {n}: {NIVELES[n]['nombre']}  ·  salida ({x:.2f}, {y:.2f}) "
            f"yaw {math.degrees(yaw):+.1f} grados  ·  "
            + ("marcha RL con fisica (unitree_rl_gym)" if self.fisica else
               f"marcha cinematica, deriva {'+' if self.marcha.signo_deriva > 0 else '-'}"
               f"{self.cfg['marcha']['deriva_deg_s']} grados/s") + f"  ·  FSM {self.fsm}")

    def emergencia(self):
        self.fsm = 1
        self.intervenciones += 1
        self.marcha.parada_emergencia()
        self.registro.evento("L2+B")
        log("L2+B: PARADA DE EMERGENCIA (FSM 1). 'u' para volver a FSM 201.")

    def fsm_andar(self):
        self.fsm = 201
        self.marcha.parado_emergencia = False
        log("L2+UP: FSM 201.")

    def orden_recibida(self, vx, vy, wz, dur):
        self.n_ordenes += 1
        self.ultima_orden = (vx, vy, wz, dur)
        if self.fsm not in FSM_ANDAR:
            return          # como en el robot: Move no hace nada fuera de FSM 201
        self.marcha.recibir(self.ahora(), vx, vy, wz, dur)

    # ------------------------------------------------------------------ simulacion
    def _cinematica(self):
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        mujoco.mj_camlight(self.model, self.data)

    def _imu_fisica(self):
        d, m = self.data, self.model
        R = d.site_xmat[self.id_imu].reshape(3, 3)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, R.flatten())
        a0, g0 = m.sensor_adr[self.id_acc], m.sensor_adr[self.id_gyro]
        f = d.sensordata[a0:a0 + 3] + np.random.normal(0, 0.03, 3)
        gyro = d.sensordata[g0:g0 + 3] + np.random.normal(0, 0.004, 3)
        w, x, y, z = q
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.imu = dict(quat=q, rpy=[roll, pitch, yaw], gyro=gyro, acc=f)
        e = self.estado
        e.quat[:] = q
        e.rpy[:] = (roll, pitch, yaw)
        e.gyro[:] = gyro
        e.acc[:] = f

    def _imu(self, dt):
        d = self.data
        pos = d.site_xpos[self.id_imu].copy()
        R = d.site_xmat[self.id_imu].reshape(3, 3).copy()
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, R.flatten())
        if self._prev is None or dt <= 0:
            self._prev = (pos, pos, q, dt or 0.002)
            self._gyro_f = np.zeros(3)
            self._acc_f = np.zeros(3)
        else:
            p1, p0, q_prev, dt0 = self._prev
            # velocidad angular en el marco del cuerpo: q_prev^-1 * q
            dq = np.zeros(3)
            mujoco.mju_subQuat(dq, q, q_prev)
            # segunda derivada con paso no uniforme (el hilo no va a dt exacto)
            acc = 2.0 * ((pos - p1) / dt - (p1 - p0) / dt0) / (dt + dt0)
            a = min(1.0, dt / 0.01)            # filtro de 10 ms, como el de la IMU
            self._gyro_f += a * (dq / dt - self._gyro_f)
            self._acc_f += a * (acc - self._acc_f)
            self._prev = (pos, p1, q, dt)
        gyro = self._gyro_f
        f = R.T @ (self._acc_f + np.array([0, 0, G]))    # fuerza especifica, marco IMU
        gyro = gyro + np.random.normal(0, 0.004, 3)
        f = f + np.random.normal(0, 0.03, 3)
        w, x, y, z = q
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.imu = dict(quat=q, rpy=[roll, pitch, yaw], gyro=gyro, acc=f)
        e = self.estado
        e.quat[:] = q
        e.rpy[:] = (roll, pitch, yaw)
        e.gyro[:] = gyro
        e.acc[:] = f

    def bucle_sim(self):
        if self.fisica:
            return self._bucle_fisica()
        dt_obj = self.model.opt.timestep
        t_ant = self.ahora()
        q_ant = self.data.qpos.copy()
        n = 0
        while self.vivo:
            t = self.ahora()
            dt = min(t - t_ant, 0.02)
            t_ant = t
            with self.lock:
                self.marcha.paso(t, dt)
                self.marcha.qpos(self.data.qpos)
                self._cinematica()
                e = self.estado
                e.qpos[:] = self.data.qpos
                e.q[:] = self.data.qpos[self.adr_mot]
                if dt > 0:
                    e.dq[:] = (self.data.qpos[self.adr_mot] - q_ant[self.adr_mot]) / dt
                q_ant[:] = self.data.qpos
                self._imu(dt)
            n += 1
            if n % max(1, int(1.0 / (dt_obj * self.cfg["registro"]["hz"]))) == 0:
                self.registro.muestra(t)
            resto = dt_obj - (self.ahora() - t)
            if resto > 0:
                time.sleep(resto)

    def _bucle_fisica(self):
        """Fisica a 500 Hz en tiempo real: en cada vuelta se dan los pasos que pida el reloj."""
        d, m = self.data, self.model
        dt = m.opt.timestep
        cada_reg = 1.0 / self.cfg["registro"]["hz"]
        t_reg = 0.0
        t0_sim = d.time
        t0_real = self.ahora()
        retraso_avisado = False
        caido_avisado = False
        reinicios = self.marcha.reinicios
        while self.vivo:
            t = self.ahora()
            if self.marcha.reinicios != reinicios:      # 'r' o cambio de nivel: reloj nuevo
                reinicios = self.marcha.reinicios
                t0_sim, t0_real = d.time, t
            pendientes = int((t - t0_real) / dt) - int(round((d.time - t0_sim) / dt))
            if pendientes > 50:          # el PC no da abasto: se ralentiza en vez de saltar
                if not retraso_avisado:
                    log("aviso: la fisica no llega a tiempo real; va mas lenta")
                    retraso_avisado = True
                t0_real += (pendientes - 50) * dt
                pendientes = 50
            if pendientes > 0:
                with self.lock:
                    self.marcha.pasos(pendientes, t)
                    mujoco.mj_camlight(m, d)
                    e = self.estado
                    e.qpos[:] = d.qpos
                    e.q[:] = d.qpos[self.adr_mot]
                    e.dq[:] = d.qvel[self.dadr_mot]
                    self._imu_fisica()
            if self.marcha.caido and not caido_avisado:
                caido_avisado = True
                self.registro.evento("CAIDA", intervencion=False)
                self.registro.caida()
                log("EL ROBOT SE HA CAIDO. 'r' para volver a la salida.")
            if not self.marcha.caido:
                caido_avisado = False
            if t - t_reg >= cada_reg:
                t_reg = t
                self.registro.muestra(t)
            time.sleep(0.001)

    def cerrar(self):
        self.vivo = False
        self.estado.parar()


# ============================================================================ lowstate
def proceso_lowstate(cfg, nombre_estado, nq, nu):
    """rt/lowstate a 500 Hz en su propio proceso (cada Write cuesta ~0.7 ms de Python)."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    ChannelFactoryInitialize(cfg["dds"]["dominio"], cfg["dds"]["interfaz"])
    e = EstadoCompartido(nombre_estado, nq, nu)
    pub = ChannelPublisher("rt/lowstate", LowState_)
    pub.Init()
    msg = unitree_hg_msg_dds__LowState_()
    msg.mode_machine = int(cfg["robot"]["mode_machine"])
    msg.mode_pr = 0
    for ms in msg.motor_state:
        ms.temperature = [36, 36]
        ms.motorstate = 0
    for ms in msg.motor_state[:nu]:
        ms.mode = 1
    periodo = 1.0 / float(cfg["robot"]["lowstate_hz"])
    remoto = bytearray(40)                    # mando: unitree_joystick.hpp (lx en los bytes 4-7)
    tick = 0
    t_sig = time.perf_counter()
    padre = os.getppid()
    while e.vivo and os.getppid() == padre:     # si el puente muere, este proceso tambien
        msg.tick = tick
        msg.imu_state.quaternion = e.quat.tolist()
        msg.imu_state.rpy = e.rpy.tolist()
        msg.imu_state.gyroscope = e.gyro.tolist()
        msg.imu_state.accelerometer = e.acc.tolist()
        msg.imu_state.temperature = 40
        struct.pack_into("<f", remoto, 4, float(e.mando[0]))
        msg.wireless_remote = list(remoto)
        q, dq = e.q.tolist(), e.dq.tolist()
        for i in range(nu):
            ms = msg.motor_state[i]
            ms.q = q[i]
            ms.dq = dq[i]
        try:
            pub.Write(msg)
        except Exception as ex:
            print("[lowstate] error publicando:", ex, flush=True)
        tick += max(1, int(round(periodo * 1000)))
        t_sig += periodo
        resto = t_sig - time.perf_counter()
        if resto > 0:
            time.sleep(resto)
        else:
            t_sig = time.perf_counter()
    e.cerrar()


def proceso_camara(cfg, nombre_estado):
    """Render de la D435i en su propio proceso: no compite por el GIL con la simulacion."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    model, _ = escena.construir(cfg)
    e = EstadoCompartido(nombre_estado, model.nq, model.nu)
    try:
        CamaraSim(cfg, model, e, padre=os.getppid()).correr()
    finally:
        e.cerrar()


# ============================================================================ camara
class CamaraSim:
    """Renderiza la D435i y la deja en memoria compartida."""

    def __init__(self, cfg, model, estado, padre=None):
        self.e = estado
        self.padre = padre
        c = cfg["camara"]
        self.c = c
        self.W, self.H = c["ancho"], c["alto"]
        m = model
        # las camaras no pintan el robot (no se ve a si misma y ahorra mucho render)
        rob = [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0]
        m.geom_group[rob] = 5
        self.m = m
        self.d = mujoco.MjData(m)
        self.id_sol = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_LIGHT, "sol")
        self.opt_color = mujoco.MjvOption()
        self.opt_color.geomgroup[:] = 0
        self.opt_color.geomgroup[0] = 1
        self.opt_color.geomgroup[3] = 1          # penumbra del nivel 3
        self.opt_ir = mujoco.MjvOption()
        self.opt_ir.geomgroup[:] = 0
        self.opt_ir.geomgroup[0] = 1
        rng = np.random.default_rng(7)
        self.puntos = np.stack([rng.integers(1, self.W - 2, 9000),
                                rng.integers(1, self.H - 2, 9000)], 1)
        self.rng = np.random.default_rng()
        # bancos de ruido precalculados: generar ruido gaussiano 640x480 cada fotograma
        # cuesta mas que el propio render
        self.ruido_rgb = [rng.normal(0, c["ruido_color"], (self.H, self.W, 3)).astype(np.int16)
                          for _ in range(6)]
        self.ruido_gris = [rng.normal(0, 1.5, (self.H, self.W)).astype(np.int16) for _ in range(6)]
        self.ruido_n = [rng.standard_normal((self.H, self.W)).astype(np.float32) for _ in range(6)]
        self.huecos = [rng.random((self.H, self.W)) for _ in range(6)]
        self.t_etapas = {}
        # vineteado del IR (medido en la camara real)
        tabla = np.array(c.get("vineteado_ir", [[0.0, 1.0], [2.0, 1.0]]), float)
        yy, xx = np.mgrid[0:self.H, 0:self.W]
        rr = np.sqrt(((xx - self.W / 2) / (self.W / 2)) ** 2 + ((yy - self.H / 2) / (self.H / 2)) ** 2)
        v = np.interp(rr, tabla[:, 0], tabla[:, 1]).astype(np.float32)
        self.vin = v / v.max()
        self.g_ir = 1.0
        self.g_col = 1.0
        self.emisor = bool(c["emisor_inicial"])
        self.fx_ir = c["ir"]["fx"]

        info = dict(
            ancho=self.W, alto=self.H, fps=c["fps"],
            color=c["color"], ir=c["ir"], escala_profundidad=c["escala_profundidad"],
            offset_color_y=c["offset_color_y"], base_estereo=c["base_estereo"],
            serie="SIM-D435I-0001", nombre="Intel RealSense D435I (MuJoCo)")
        self.shm = camara_shm.Escritor(c["shm"], self.W, self.H, info)

    def _render_color(self, r):
        m = self.m
        m.light_active[self.id_sol] = 1
        m.vis.headlight.ambient[:] = 0
        m.vis.headlight.diffuse[:] = 0
        r.update_scene(self.d, camera="d435i_color", scene_option=self.opt_color)
        img = r.render().astype(np.float32)
        if self.c.get("exposicion_auto", False):
            # exposicion automatica: la mediana va hacia mediana_color (lenta, como la camara)
            med = float(np.median(img[::8, ::8]))
            self.g_col += 0.3 * (self.c["mediana_color"] / max(med, 1.0) - self.g_col)
            img *= self.g_col
        img += self.ruido_rgb[self.rng.integers(6)]
        return np.clip(img, 0, 255).astype(np.uint8)

    def _render_ir(self, r, cam):
        m = self.m
        m.light_active[self.id_sol] = 0
        m.vis.headlight.ambient[:] = 0.18
        m.vis.headlight.diffuse[:] = 0.62
        r.update_scene(self.d, camera=cam, scene_option=self.opt_ir)
        img = cv2.cvtColor(r.render(), cv2.COLOR_RGB2GRAY).astype(np.float32) * self.vin
        if self.c.get("exposicion_auto", False):
            med = float(np.median(img[::8, ::8]))
            if cam == "d435i_ir1":
                self.g_ir += 0.3 * (self.c["mediana_ir"] / max(med, 1.0) - self.g_ir)
            img *= self.g_ir
        m.light_active[self.id_sol] = 1
        m.vis.headlight.ambient[:] = 0
        m.vis.headlight.diffuse[:] = 0
        return img

    def _render_depth(self, r):
        r.enable_depth_rendering()
        r.update_scene(self.d, camera="d435i_ir1", scene_option=self.opt_ir)
        z = r.render().copy()
        r.disable_depth_rendering()
        return z

    def _puntos_emisor(self, ir1, ir2, z):
        u, v = self.puntos[:, 0], self.puntos[:, 1]
        zz = z[v, u]
        ok = zz > 0.1
        u, v, zz = u[ok], v[ok], zz[ok]
        brillo = np.clip(30.0 / (zz * zz), 0, 40)      # en la captura real los puntos son tenues
        for du, dv in ((0, 0), (1, 0), (0, 1), (1, 1)):
            np.add.at(ir1, (v + dv, u + du), brillo)
        if ir2 is not None:
            u2 = np.round(u - self.fx_ir * self.c["base_estereo"] / zz).astype(int)
            k = (u2 >= 0) & (u2 < self.W - 1)
            for du, dv in ((0, 0), (1, 0), (0, 1), (1, 1)):
                np.add.at(ir2, (v[k] + dv, u2[k] + du), brillo[k])

    def _profundidad(self, z, ir_sin_puntos):
        c = self.c
        k = self.rng.integers(6)
        z = z + c.get("sesgo_profundidad_k2", 0.0) * z * z          # sesgo medido en el robot
        if self.emisor:
            sigma = c["ruido_profundidad_k"] * z * z
        else:
            a, b = c.get("ruido_sin_emisor", [0.0, 0.0])
            sigma = c["ruido_profundidad_k"] * z * z + a + b * np.maximum(z - 0.5, 0.0)
        z = z + self.ruido_n[k] * sigma
        azar = self.huecos[k]
        malo = (z < c["profundidad_min_m"]) | (z > c["profundidad_max_m"])
        malo |= azar < 0.004
        if not self.emisor and ir_sin_puntos is not None:
            # sin patron proyectado el estereo no encuentra correspondencias en zonas lisas
            gx = cv2.Sobel(ir_sin_puntos, cv2.CV_32F, 1, 0, ksize=3)
            textura = cv2.blur(np.abs(gx), (15, 15))
            liso = textura < 6.0
            malo |= liso & (azar < 0.85)
        zu = np.round(z / c["escala_profundidad"])
        zu[malo] = 0
        return np.clip(zu, 0, 65535).astype(np.uint16)

    def correr(self):
        r = mujoco.Renderer(self.m, self.H, self.W)
        periodo = 1.0 / self.c["fps"]
        lat = float(self.c["latencia_s"])
        nfot = 0
        t_sig = time.time()
        while self.e.vivo and (self.padre is None or os.getppid() == self.padre):
            pedido, mascara = self.shm.peticiones()
            if pedido in (0, 1):
                self.emisor = bool(pedido)
                self.shm.limpiar_peticion_emisor()
                log(f"emisor de la D435i {'ENCENDIDO' if self.emisor else 'APAGADO'}")
            if mascara == 0:
                mascara = camara_shm.FLUJO_COLOR | camara_shm.FLUJO_DEPTH | camara_shm.FLUJO_IR1
            t_cap = time.time()
            self.d.qpos[:] = self.e.qpos
            mujoco.mj_kinematics(self.m, self.d)
            mujoco.mj_camlight(self.m, self.d)

            color = depth = ir1 = ir2 = None
            if mascara & camara_shm.FLUJO_COLOR:
                color = self._render_color(r)
            necesita_z = mascara & (camara_shm.FLUJO_DEPTH | camara_shm.FLUJO_IR1 | camara_shm.FLUJO_IR2)
            z = self._render_depth(r) if necesita_z else None
            ir1f = ir2f = None
            if mascara & (camara_shm.FLUJO_IR1 | camara_shm.FLUJO_DEPTH):
                ir1f = self._render_ir(r, "d435i_ir1")
            if mascara & camara_shm.FLUJO_IR2:
                ir2f = self._render_ir(r, "d435i_ir2")
            if mascara & camara_shm.FLUJO_DEPTH:
                depth = self._profundidad(z, ir1f)
            if self.emisor and z is not None and ir1f is not None:
                self._puntos_emisor(ir1f, ir2f, z)
            ruido = lambda a: np.clip(a + self.ruido_gris[self.rng.integers(6)], 0, 255).astype(np.uint8)
            if ir1f is not None and mascara & camara_shm.FLUJO_IR1:
                ir1 = ruido(ir1f)
            if ir2f is not None:
                ir2 = ruido(ir2f)

            self.e.a[2] = nfot
            self.e.a[3] = (time.time() - t_cap) * 1000.0
            espera = t_cap + lat - time.time()
            if espera > 0:
                time.sleep(espera)
            nfot += 1
            self.shm.escribir(nfot, t_cap * 1000.0, int(self.emisor), color, depth, ir1, ir2)

            t_sig += periodo
            resto = t_sig - time.time()
            if resto > 0:
                time.sleep(resto)
            else:
                t_sig = time.time()
        r.close()
        self.shm.cerrar()


# ============================================================================ verdad
class RegistroVerdad:
    """Lo que en el robot se mediria con cinta: una fila a 50 Hz y un resumen por tirada."""

    CAB = ["t", "nivel", "fsm", "x", "y", "yaw_deg", "vx_real", "vy_real", "vyaw_real",
           "vx_cmd", "vy_cmd", "vyaw_cmd", "lat_base", "s_base", "lat_pie_izq", "lat_pie_der",
           "pasado_barra", "roll_deg", "pitch_deg", "evento"]

    def __init__(self, puente, carpeta):
        self.p = puente
        self.carpeta = carpeta
        os.makedirs(carpeta, exist_ok=True)
        self.f = None
        self.t_quieto = None
        self._evento = ""
        self.lock = threading.Lock()      # lo usan el lazo de simulacion y el hilo del mando

    def evento(self, txt, intervencion=True):
        self._evento = txt
        if self.f is not None and intervencion:
            self.res["intervenciones"] += 1

    def caida(self):
        if self.f is not None:
            self.res["caidas"] = self.res.get("caidas", 0) + 1

    def _abrir(self, t):
        sello = time.strftime("%Y%m%d_%H%M%S")
        self.base = os.path.join(self.carpeta, f"verdad_n{self.p.nivel}_{sello}")
        self.f = open(self.base + ".csv", "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(self.CAB)
        self.t_ini = t
        self.res = dict(nivel=self.p.nivel, pista=NIVELES[self.p.nivel]["nombre"],
                        inicio=time.strftime("%d/%m/%Y %H:%M:%S"),
                        deriva_signo=self.p.marcha.signo_deriva,
                        marcha="rl (unitree_rl_gym)" if self.p.fisica else "cinematica",
                        lat_pie_max_m=0.0, lat_base_max_m=0.0, lat_base_suma=0.0, n=0,
                        roll_max_deg=0.0, pitch_max_deg=0.0, intervenciones=0, s_max_m=0.0)
        log(f"tirada empezada -> {os.path.basename(self.base)}.csv")

    def muestra(self, t):
        with self.lock:
            self._muestra(t)

    def _muestra(self, t):
        p = self.p
        mr = p.marcha
        umbral = 0.06 if p.fisica else 0.01
        moviendo = np.abs(mr.v[:2]).max() > umbral or np.abs(mr.objetivo(t)).max() > 1e-3
        if self.f is None:
            if not moviendo:
                return
            self._abrir(t)
        pista = p.pistas[p.nivel]
        with p.lock:
            x, y, yaw = mr.x, mr.y, mr.yaw
            pies = [p.puntos_pie(0), p.puntos_pie(1)]
            centros = [pp.mean(axis=0) for pp in pies]
            roll, pitch = (math.degrees(a) for a in p.imu["rpy"][:2])
        _, lat_b, s_b = pista.proyectar((x, y))
        lat_p = [pista.proyectar(c)[1] for c in centros]
        # punto mas adelantado de los pies respecto de la barra de fin
        pasado = max(float(np.max((pp[:, :2] - pista.fin) @ pista.dir_fin)) for pp in pies)
        vx, vy, wz, _ = p.ultima_orden
        self.w.writerow([f"{t:.3f}", p.nivel, p.fsm, f"{x:.4f}", f"{y:.4f}", f"{math.degrees(yaw):.2f}",
                         f"{mr.v[0]:.3f}", f"{mr.v[1]:.3f}", f"{mr.v[2]:.3f}",
                         f"{vx:.3f}", f"{vy:.3f}", f"{wz:.3f}", f"{lat_b:.4f}", f"{s_b:.3f}",
                         f"{lat_p[0]:.4f}", f"{lat_p[1]:.4f}", f"{pasado:.4f}",
                         f"{roll:.2f}", f"{pitch:.2f}", self._evento])
        self._evento = ""
        r = self.res
        r["lat_pie_max_m"] = max(r["lat_pie_max_m"], max(abs(v) for v in lat_p))
        r["lat_base_max_m"] = max(r["lat_base_max_m"], abs(lat_b))
        r["lat_base_suma"] += abs(lat_b)
        r["n"] += 1
        r["roll_max_deg"] = max(r["roll_max_deg"], abs(roll))
        r["pitch_max_deg"] = max(r["pitch_max_deg"], abs(pitch))
        r["s_max_m"] = max(r["s_max_m"], s_b)
        r["pasado_barra_m"] = pasado
        r["t_fin"] = t
        # tirada terminada: 2 s quieto
        if moviendo:
            self.t_quieto = None
        else:
            self.t_quieto = self.t_quieto or t
            if t - self.t_quieto > 2.0:
                self._cerrar("robot parado 2 s")

    def cerrar(self, motivo):
        with self.lock:
            self._cerrar(motivo)

    def _cerrar(self, motivo):
        if self.f is None:
            return
        self.f.close()
        self.f = None
        r = self.res
        n = max(r.pop("n"), 1)
        r["lat_base_media_m"] = r.pop("lat_base_suma") / n
        r["duracion_s"] = round(r.get("t_fin", self.t_ini) - self.t_ini, 2)
        pas = float(r.get("pasado_barra_m", -99.0))
        r["llego_a_barra"] = pas > -0.10                 # puntera a menos de 10 cm antes de la barra
        r["se_paso_mas_de_30cm"] = pas > 0.30
        r["pie_fuera_mas_de_30cm"] = r["lat_pie_max_m"] > 0.30
        r["caidas"] = r.get("caidas", 0)
        r["exito"] = (r["llego_a_barra"] and not r["se_paso_mas_de_30cm"]
                      and not r["pie_fuera_mas_de_30cm"] and r["intervenciones"] == 0
                      and r["caidas"] == 0)
        r["motivo_cierre"] = motivo
        for k, v in list(r.items()):
            if isinstance(v, (bool, np.bool_)):
                r[k] = bool(v)
            elif isinstance(v, (float, np.floating)):
                r[k] = round(float(v), 4)
        with open(self.base + ".json", "w") as f:
            json.dump(r, f, indent=2, ensure_ascii=False)
        log(f"tirada cerrada ({motivo}): {r['duracion_s']} s · pie max {100 * r['lat_pie_max_m']:.1f} cm · "
            f"barra {100 * pas:+.1f} cm ({'pasado' if pas > 0 else 'antes'}) · "
            f"{'EXITO' if r['exito'] else 'no superada'}  -> {os.path.basename(self.base)}.json")


# ============================================================================ main
def otro_robot_en_dds(espera_s=1.0):
    """True si alguien publica ya rt/lowstate en este dominio (otro puente o el robot)."""
    from unitree_sdk2py.core.channel import ChannelSubscriber
    n = [0]
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(lambda _m: n.__setitem__(0, n[0] + 1), 10)
    t0 = time.time()
    while time.time() - t0 < espera_s and n[0] == 0:
        time.sleep(0.05)
    try:
        sub.Close()
    except Exception:
        pass
    return n[0] > 0


def otro_puente_vivo(nombre):
    """True si ya hay un puente escribiendo esa camara (latido de menos de 2 s)."""
    try:
        l = camara_shm.Lector(nombre)
    except FileNotFoundError:
        return False
    except Exception:
        return False
    try:
        return time.time() * 1000.0 - l.cabecera()["vivo_ms"] < 2000.0
    finally:
        l.cerrar()


def leer_mando(puente):
    while puente.vivo:
        try:
            linea = sys.stdin.readline()
        except Exception:
            return
        if not linea:
            return
        c = linea.strip().lower()
        if c.isdigit() and int(c) in NIVELES:
            puente.ir_a_nivel(int(c))
        elif c == "r":
            puente.ir_a_nivel(puente.nivel)
        elif c == "b":
            puente.emergencia()
        elif c == "u":
            puente.fsm_andar()
        elif c == "j":
            # el operador toca el joystick izquierdo 1.5 s (prueba de la parada por intervencion)
            puente.estado.mando[0] = 0.5
            threading.Timer(1.5, lambda: puente.estado.mando.__setitem__(0, 0.0)).start()
            log("mando: joystick izquierdo lx = 0.5 durante 1.5 s")
        elif c == "s":
            mr = puente.marcha
            log(f"t={puente.ahora():.1f}s FSM {puente.fsm} nivel {puente.nivel} · pos ({mr.x:.2f}, {mr.y:.2f}) "
                f"yaw {math.degrees(mr.yaw):+.1f} · v {np.round(mr.v, 2)} · ordenes {puente.n_ordenes} "
                f"ultima {np.round(puente.ultima_orden, 2)} · camara: fotograma {int(puente.estado.a[2])}, "
                f"{puente.estado.a[3]:.0f} ms de render")
        elif c == "q":
            puente.cerrar()
        elif c:
            log("ordenes: 1-5 nivel · r reiniciar · b L2+B · u L2+UP (FSM 201) · j joystick · s estado · q salir")


def main():
    ap = argparse.ArgumentParser(description="Puente MuJoCo del H1-2 para el seguidor de linea")
    ap.add_argument("--config", default=os.path.join(RAIZ, "config_sim.yaml"))
    ap.add_argument("--nivel", type=int, choices=sorted(NIVELES), default=None)
    ap.add_argument("--sin-visor", action="store_true", help="sin ventana de MuJoCo")
    ap.add_argument("--aleatorio", action="store_true", help="salida con +-5 cm y +-3 grados al azar")
    ap.add_argument("--dominio", type=int, default=None,
                    help="dominio DDS (para correr varios simuladores a la vez; por defecto el de la config)")
    ap.add_argument("--shm", default=os.environ.get("D435I_SIM_SHM"),
                    help="nombre de la memoria de la camara (D435I_SIM_SHM)")
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    nivel = args.nivel or cfg["escena"]["nivel_inicial"]
    if args.dominio is not None:
        cfg["dds"]["dominio"] = args.dominio
    if args.shm:
        cfg["camara"]["shm"] = args.shm
    if otro_puente_vivo(cfg["camara"]["shm"]):
        sys.exit(f"Ya hay un simulador corriendo con la camara '{cfg['camara']['shm']}' (¿otro "
                 "./lanzar_sim.sh abierto?). Cerradlo con 'q', o usad --dominio N --shm otro_nombre.")

    ChannelFactoryInitialize(cfg["dds"]["dominio"], cfg["dds"]["interfaz"])
    if otro_robot_en_dds():
        sys.exit(f"Ya hay un robot (u otro simulador) publicando rt/lowstate en el dominio DDS "
                 f"{cfg['dds']['dominio']}. Dos a la vez mezclan IMU y ordenes. Cerrad el otro "
                 "('q' en su terminal o kill <pid>; ps aux | grep puente_sim) o usad --dominio N.")
    p = Puente(cfg, nivel, visor=not args.sin_visor, aleatorio=args.aleatorio)

    srv = ServidorLoco(p)
    srv.Init()
    srv.Start(False)

    import multiprocessing as mp
    ctx = mp.get_context("spawn")
    procesos = [ctx.Process(target=proceso_lowstate, name="lowstate",
                            args=(cfg, p.nombre_estado, p.model.nq, p.model.nu)),
                ctx.Process(target=proceso_camara, name="camara", args=(cfg, p.nombre_estado))]
    for pr in procesos:
        pr.start()
    hilos = [threading.Thread(target=p.bucle_sim, daemon=True, name="sim"),
             threading.Thread(target=leer_mando, args=(p,), daemon=True, name="mando")]
    for h in hilos:
        h.start()

    def salir(*_):
        p.cerrar()
    signal.signal(signal.SIGINT, salir)
    signal.signal(signal.SIGTERM, salir)

    log(f"DDS dominio {cfg['dds']['dominio']} en '{cfg['dds']['interfaz']}' · servicio RPC 'loco' · "
        f"rt/lowstate {cfg['robot']['lowstate_hz']} Hz · D435i en /dev/shm/{cfg['camara']['shm']}")
    log("mando: 1-5 nivel · r reiniciar · b L2+B · u L2+UP · s estado · q salir")

    if p.visor:
        import mujoco.viewer
        pelvis = mujoco.mj_name2id(p.model, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
        with mujoco.viewer.launch_passive(p.model, p.data, show_left_ui=False,
                                          show_right_ui=False) as v:
            v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            v.cam.trackbodyid = pelvis
            v.cam.distance = 4.5
            v.cam.elevation = -25
            v.cam.azimuth = -150
            v.opt.geomgroup[3] = 1
            while v.is_running() and p.vivo:
                with p.lock:
                    v.sync()
                time.sleep(1 / 50)
    else:
        while p.vivo:
            time.sleep(0.2)
    p.cerrar()
    p.registro.cerrar("fin del puente")
    for pr in procesos:
        pr.join(timeout=3)
        if pr.is_alive():
            pr.terminate()
    p.estado.cerrar()
    log("puente cerrado")


if __name__ == "__main__":
    main()
