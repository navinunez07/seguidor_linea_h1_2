#!/usr/bin/env python3
"""Seguidor de linea del H1-2 con la D435i (reto R40-RT-H1_2-0001).

Mismo codigo para el robot y para el simulador:
    robot (PC2):  sudo PYTHONNOUSERSITE=1 <python de teleop_venv> seguidor.py --iface eth0
    simulador:    ../con_sim.sh seguidor/seguidor.py --iface lo      (o ../bringup.sh)

Bloques (seccion 5): percepcion.py -> estimacion.py -> control.py -> supervisor.py
(el unico que llama a Move/StopMove) y registro.py. Ganancias y limites en
config_seguidor.yaml.

Opciones utiles:
    --simulacro        calcula y registra las ordenes pero NO las manda (hito 3)
    --ver              ventana con la vista de pajaro, el trazo y el punto de mira
    --factor 0.5       velocidades a la mitad (primeras tiradas de cada nivel)
"""

import argparse
import collections
import struct
import json
import math
import os
import signal
import sys
import threading
import time

import cv2
import numpy as np
import yaml

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)

import pyrealsense2 as rs  # noqa: E402
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_  # noqa: E402

from control import Controlador  # noqa: E402
from estimacion import Estimador  # noqa: E402
from percepcion import GeometriaCamara, Percepcion, calibrar_con_profundidad  # noqa: E402
from registro import Registro  # noqa: E402
from supervisor import EMERGENCIA, ESPERA, TERMINALES, Supervisor  # noqa: E402
from teclado import TeclaParada  # noqa: E402


class Imu:
    """rt/lowstate: ultimo mensaje y un historial (t, roll, pitch, yaw) para buscar la
    inclinacion en el instante de cada fotograma."""

    def __init__(self, t_lento=1.5):
        self.hist = collections.deque(maxlen=1500)
        self.t_ult = 0.0
        self.fallos = []
        self.n = 0
        self.t_lento = t_lento        # filtro de la POSTURA del torso (no del balanceo de cada paso)
        self.lento = None             # (roll, pitch) filtrados
        self.ejes = (0.0, 0.0, 0.0, 0.0)   # joysticks del mando (lx, rx, ry, ly)

    def al_recibir(self, msg):
        t = time.time()
        r, p, y = msg.imu_state.rpy
        if self.lento is None:
            self.lento = [r, p]
        elif self.t_lento > 0:
            a = min(1.0, (t - self.t_ult) / self.t_lento)
            self.lento[0] += a * (r - self.lento[0])
            self.lento[1] += a * (p - self.lento[1])
        self.hist.append((t, r, p, y))
        self.t_ult = t
        self.n += 1
        if self.n % 50 == 0:
            self.fallos = [i for i, m in enumerate(msg.motor_state[:27]) if m.motorstate != 0]
        if self.n % 10 == 0:
            self.ejes = ejes_mando(msg.wireless_remote)

    def en(self, t):
        if not self.hist:
            return 0.0, 0.0, 0.0
        h = self.hist
        # busqueda hacia atras (los fotogramas son recientes)
        for i in range(len(h) - 1, -1, -1):
            if h[i][0] <= t:
                return h[i][1], h[i][2], h[i][3]
        return h[0][1], h[0][2], h[0][3]

    def ultimo(self):
        return self.hist[-1][1:] if self.hist else (0.0, 0.0, 0.0)

    def media(self, segundos):
        if not self.hist:
            return 0.0, 0.0
        t1 = self.hist[-1][0]
        v = [(r, p) for (t, r, p, _) in self.hist if t >= t1 - segundos]
        return float(np.mean([a for a, _ in v])), float(np.mean([b for _, b in v]))


LEE_FSM = "/home/unitree/robotics40/lectores_h1_2/build/lee_fsm"


def ejes_mando(wireless_remote):
    """Joysticks de rt/lowstate.wireless_remote[40] (unitree_joystick.hpp, como mando.py de
    h1_2_utec): 2 bytes de cabecera, 2 de botones y float32 lx, rx, ry, L2, ly."""
    try:
        datos = bytes(bytearray(int(b) & 0xFF for b in wireless_remote))
        lx, rx, ry, _l2, ly = struct.unpack_from("<5f", datos, 4)
        return lx, rx, ry, ly
    except Exception:
        return 0.0, 0.0, 0.0, 0.0


def leer_fsm(cliente, iface):
    """FSM del robot. Primero por el RPC (GetFsmId, API 8001: es lo que usa el simulador); si no
    responde, con el binario lee_fsm del robot, como cuadrado.py."""
    try:
        code, data = cliente._Call(8001, "{}")
        if code == 0:
            return int(json.loads(data)["data"])
    except Exception:
        pass
    if os.path.exists(LEE_FSM):
        import re
        import subprocess
        try:
            out = subprocess.run([LEE_FSM, iface], capture_output=True, text=True, timeout=15).stdout
            m = re.search(r"GetFsmId\s*->\s*ret=(-?\d+)\s+valor=(-?\d+)", out)
            if m and int(m.group(1)) == 0:
                return int(m.group(2))
        except Exception:
            pass
    return None


def dibujar(per, med, est, info, sup, conf_min):
    if med is None or med.bev is None:
        return None
    vis = cv2.cvtColor(med.bev, cv2.COLOR_GRAY2BGR)
    vis[med.oscuro] = (vis[med.oscuro] * 0.4 + np.array([0, 0, 150])).astype(np.uint8)

    def px(p):
        return int((per.y_max - p[1]) / per.res), int((per.x_max - p[0]) / per.res)

    for p in est.linea_robot():
        u, v = px(p)
        if 0 <= u < vis.shape[1] and 0 <= v < vis.shape[0]:
            cv2.circle(vis, (u, v), 2, (255, 160, 0), -1)
    for p in med.pts:
        cv2.circle(vis, px(p), 2, (0, 255, 0), -1)
    if info.get("mira") is not None:
        cv2.circle(vis, px(info["mira"]), 7, (0, 255, 255), 2)
    vis = cv2.resize(vis, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    vx, vy, vyaw = sup.orden
    lineas = [f"{sup.estado}", f"conf {med.confianza:.2f}  vx {vx:+.2f} vy {vy:+.2f} w {vyaw:+.2f}"]
    if info.get("e_lat") is not None:
        lineas.append(f"e_lat {100 * info['e_lat']:+.1f} cm")
    if info.get("d_fin") is not None:
        lineas.append(f"barra a {info['d_fin']:.2f} m")
    if info.get("d_esq") is not None:
        lineas.append(f"esquina a {info['d_esq']:.2f} m")
    for i, l in enumerate(lineas):
        cv2.putText(vis, l, (8, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    return vis


def main():
    ap = argparse.ArgumentParser(description="Seguidor de linea del H1-2 (D435i + LocoClient)")
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--config", default=os.path.join(AQUI, "config_seguidor.yaml"))
    ap.add_argument("--simulacro", action="store_true", help="no manda ordenes de marcha")
    ap.add_argument("--ver", action="store_true", help="ventana de depuracion")
    ap.add_argument("--factor", type=float, default=None, help="escala de velocidades (0.5 = mitad)")
    ap.add_argument("--confirmar-auto", action="store_true",
                    help="no pedir la palabra de confirmacion (SOLO con --iface lo, simulacion)")
    ap.add_argument("--etiqueta", default="", help="texto para el nombre del registro")
    ap.add_argument("--dominio", type=int, default=0, help="dominio DDS (0 en el robot)")
    args = ap.parse_args()

    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    if args.factor is not None:
        cfg["control"]["factor"] = args.factor
    if args.confirmar_auto and args.iface != "lo":
        sys.exit("--confirmar-auto solo se permite en simulacion (--iface lo).")
    carpeta = cfg["registro"]["carpeta"]
    if not os.path.isabs(carpeta):
        carpeta = os.path.join(os.path.dirname(AQUI), carpeta)

    # ------------------------------------------------------------- robot
    ChannelFactoryInitialize(args.dominio, args.iface)
    imu = Imu(cfg["camara"].get("postura_lenta_s", 0.0))
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(imu.al_recibir, 10)
    t0 = time.time()
    while imu.n == 0 and time.time() - t0 < 3.0:
        time.sleep(0.05)
    if imu.n == 0:
        sys.exit(f"No llega rt/lowstate por {args.iface}.")
    if imu.fallos:
        sys.exit(f"Motores en fallo antes de empezar: {imu.fallos}")

    cliente = None
    from unitree_sdk2py.h1.loco.h1_loco_client import LocoClient
    loco = LocoClient()
    loco.SetTimeout(5.0)
    loco.Init()
    fsm = leer_fsm(loco, args.iface)
    print(f"rt/lowstate OK · FSM {fsm}")
    if not args.simulacro:
        if fsm not in (201, 204):
            sys.exit(f"El robot no esta en FSM 201 (lee {fsm}). L2+UP en el mando.")
        cliente = loco

    # ------------------------------------------------------------- camara
    fuente = cfg["camara"]["fuente"]
    pipe = rs.pipeline()
    rcfg = rs.config()
    if fuente == "color":
        rcfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    rcfg.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, 30)
    rcfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    perfil = pipe.start(rcfg)
    s_ir = perfil.get_stream(rs.stream.infrared, 1).as_video_stream_profile().get_intrinsics()
    K_ir = np.array([[s_ir.fx, 0, s_ir.ppx], [0, s_ir.fy, s_ir.ppy], [0, 0, 1]])
    if fuente == "color":
        s_c = perfil.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        K = np.array([[s_c.fx, 0, s_c.ppx], [0, s_c.fy, s_c.ppy], [0, 0, 1]])
        dx_color = perfil.get_stream(rs.stream.depth).get_extrinsics_to(
            perfil.get_stream(rs.stream.color)).translation[0]
    else:
        K, dx_color = K_ir, 0.0
    escala = perfil.get_device().first_depth_sensor().get_depth_scale()

    cc = cfg["camara"]
    info_calib = None
    if cc["calibrar_al_arrancar"]:
        print("Calibrando altura e inclinacion con el plano del suelo (profundidad)...")
        muestras = []
        t_fin_cal = time.time() + 1.5          # un ciclo de marcha largo
        while time.time() < t_fin_cal or len(muestras) < 10:
            fr = pipe.wait_for_frames(2000)
            r_, p_, _ = imu.en(fr.get_timestamp() / 1000.0)
            muestras.append((np.asanyarray(fr.get_depth_frame().get_data()).copy(), r_, p_))
        g_ir, info_calib = calibrar_con_profundidad(muestras[::2], escala, K_ir, cc["x"], cc["y"])
        print("  altura {altura_m:.3f} m · pitch {pitch_deg:.2f} grados · roll {roll_deg:.2f} grados · "
              "rms {rms_m:.4f} m".format(**info_calib))
        geom = g_ir
        if fuente == "color":     # misma orientacion, desplazada al modulo RGB
            geom = GeometriaCamara(K, cc["x"], cc["y"] + dx_color, info_calib["altura_m"], 0.8)
            geom.M = g_ir.M.copy()
    else:
        geom = GeometriaCamara(K, cc["x"], cc["y"] + dx_color, cc["altura"],
                               math.radians(cc["pitch_deg"]), math.radians(cc["roll_deg"]),
                               math.radians(cc.get("yaw_deg", 0.0)))
        print(f"Geometria de la camara (config): altura {cc['altura']} m · pitch {cc['pitch_deg']} · "
              f"roll {cc['roll_deg']} · yaw {cc.get('yaw_deg', 0.0)} grados")
    if not cc["calibrar_al_arrancar"]:
        # postura del torso en la que se midio la geometria
        geom.ref_roll, geom.ref_pitch = (math.radians(v) for v in cc.get("imu_ref_deg", [0.0, 0.0]))
    if not cc.get("emisor_andando", True):
        try:
            perfil.get_device().first_depth_sensor().set_option(rs.option.emitter_enabled, 0)
            print("Emisor IR apagado para andar")
        except Exception as ex:
            print("No se pudo apagar el emisor:", ex)

    def inclinacion(t_f):
        """(d_roll, d_pitch) del torso respecto de la calibracion para este fotograma."""
        if cc.get("postura_lenta_s", 0.0) > 0 and imu.lento is not None:
            return imu.lento[0] - geom.ref_roll, imu.lento[1] - geom.ref_pitch
        if cc["compensar_imu"]:
            rf, pf, _ = imu.en(t_f)
            return rf - geom.ref_roll, pf - geom.ref_pitch
        return 0.0, 0.0

    per = Percepcion(geom, cfg["percepcion"])
    est = Estimador(cfg["estimacion"])
    ctl = Controlador(cfg["control"], cfg["estimacion"]["ganancia"], cfg["estimacion"].get("diagonal", 0.0))
    reg = Registro(carpeta, ("_" + args.etiqueta) if args.etiqueta else ("_simulacro" if args.simulacro else ""))
    sup = Supervisor(cfg, ctl, est, cliente)
    sup.vigilante_solo_aviso = args.simulacro and args.ver
    conf_min = cfg["control"]["confianza_min"]

    def obtener(timeout_ms=600):
        f = pipe.wait_for_frames(timeout_ms)
        if fuente == "color":
            gris = cv2.cvtColor(np.asanyarray(f.get_color_frame().get_data()), cv2.COLOR_BGR2GRAY)
        else:
            gris = np.asanyarray(f.get_infrared_frame(1).get_data())
        return f, gris

    # ------------------------------------------------------------- comprobacion previa
    f, gris = obtener(2000)
    d_r, d_p = inclinacion(f.get_timestamp() / 1000.0)
    med = per.procesar(gris, f.get_timestamp() / 1000.0, d_r, d_p)
    print(f"Postura del torso respecto de la calibracion: roll {math.degrees(d_r):+.2f} · "
          f"pitch {math.degrees(d_p):+.2f} grados")
    print(f"Linea {'VISTA' if med.ok else 'NO vista'} · confianza {med.confianza:.2f} · "
          f"desplazamiento {100 * med.e_lat:+.1f} cm · angulo {math.degrees(med.angulo):+.1f} grados · "
          f"{med.t_proc_ms:.1f} ms")
    print(f"Limites: vx {ctl.limites()[0]:.2f} m/s · vy {ctl.limites()[1]:.2f} m/s · vyaw {ctl.limites()[2]:.2f} rad/s"
          f"{'   ** SIMULACRO: no se manda nada **' if args.simulacro else ''}")

    detener = {"si": False}

    def al_senal(*_):
        detener["si"] = True
    signal.signal(signal.SIGINT, al_senal)
    signal.signal(signal.SIGTERM, al_senal)

    if not args.confirmar_auto:
        print("\n  Robot en FSM 201, nadie en la franja de 1.5 m, operador con L2+B listo.")
        try:
            palabra = input(f"  Escribe {cfg['supervisor']['palabra']} para empezar: ").strip()
        except (EOFError, KeyboardInterrupt):
            palabra = ""
        if palabra != cfg["supervisor"]["palabra"]:
            print("No confirmado. Salgo sin mover.")
            pipe.stop()
            sup.cerrar()
            return

    # Arranque (como en h1_2_utec, 2026-10-07): mientras se tecleaba la palabra no se leia la camara.
    # Antes de empezar: un fotograma RECIENTE (si no, no se mueve nada) y una llamada RPC de
    # calentamiento (StopMove = velocidad 0 con el robot de pie), para que el primer Move no tarde.
    # Asi el vigilante (0.5 s) no salta en el primer ciclo, como en 8 de 42 tiradas (09-14/10/2026).
    fresco = None
    t_lim = time.time() + 2.0
    while time.time() < t_lim:
        try:
            f, _ = obtener(500)
        except RuntimeError:
            continue
        edad = time.time() - f.get_timestamp() / 1000.0
        if edad < 0.3:
            fresco = edad
            break
    if fresco is None:
        print("No llegan fotogramas recientes de la camara (2 s). Salgo sin mover.")
        pipe.stop()
        sup.cerrar()
        return
    if cliente is not None:
        t_rpc = time.time()
        try:
            cliente.StopMove()
        except Exception as e:
            print(f"El RPC de la marcha no responde ({e}). Salgo sin mover.")
            pipe.stop()
            sup.cerrar()
            return
        print(f"Camara al dia ({1000 * fresco:.0f} ms) · RPC de la marcha {1000 * (time.time() - t_rpc):.0f} ms")

    # FSM en segundo plano durante la tirada (como h1_2_utec): distinta de 201/204 -> parada.
    # Cliente RPC propio, para no compartir el del Move (una lectura lenta no frena las ordenes).
    def vigilar_fsm():
        lector = LocoClient()
        lector.SetTimeout(1.0)
        lector.Init()
        cada = cfg["supervisor"].get("fsm_cada_s", 2.0)
        while sup.vivo and sup.estado not in TERMINALES:
            time.sleep(cada)
            valor = leer_fsm(lector, args.iface)
            if valor is not None and valor not in (201, 204):
                if args.simulacro:
                    print(f"\n  (simulacro: FSM {valor})")
                else:
                    sup.aviso_externo = f"FSM {valor} (distinta de 201/204)"
    threading.Thread(target=vigilar_fsm, daemon=True).start()

    # ESPACIO = parada del operador (StopMove, de pie). Se abre tras teclear la palabra: input() necesita
    # el terminal en modo normal; el finally lo devuelve a como estaba.
    tecla = TeclaParada(lambda: sup.parada_operador("tecla ESPACIO (parada del operador)"))
    print("  ESPACIO = parar (el robot se queda de pie)" if tecla.activo
          else "  (sin terminal: la tecla ESPACIO no funciona; Ctrl+C si)")
    tecla.abrir()

    # referencia de rumbo en el ULTIMO momento (discrepancia de la seccion 7)
    est.reiniciar(yaw0=imu.ultimo()[2])
    t_inicio = time.time()
    sup.empezar()
    t_ant = time.time()
    n_fot = 0
    info = {}
    motivo_exc = None
    try:
        while not detener["si"] and sup.estado not in TERMINALES:
            try:
                sup.etapa = "esperando fotograma"
                f, gris = obtener()
                t_cam = time.time()
            except RuntimeError as e:
                sup.emergencia(f"camara sin fotogramas: {e}")
                break
            n_fot += 1
            t = time.time()
            dt = t - t_ant
            t_ant = t
            t_f = f.get_timestamp() / 1000.0
            roll, pitch, yaw = imu.ultimo()
            est.actualizar(t, yaw)
            d_roll, d_pitch = inclinacion(t_f)
            Pm = est.linea_robot()
            y_prev = None
            if len(Pm) > 3:
                def y_prev(x, P=Pm):
                    k = np.abs(P[:, 0] - x) < 0.12
                    return float(P[k, 1].mean()) if k.any() else float(P[np.argmin(np.abs(P[:, 0] - x)), 1])
            sup.etapa = "percepcion"
            med = per.procesar(gris, t_f, d_roll, d_pitch, y_prev, depurar=args.ver)
            sup.etapa = "estimacion / control"
            psi_f = None
            if cfg["camara"].get("compensar_yaw", True):
                psi_f = imu.en(t_f - cfg["camara"].get("desfase_imu_s", 0.0))[2]
            est.integrar(med, conf_min, cfg["fin"], cfg["esquina"], yaw_frame=psi_f)
            salud = dict(edad_lowstate=time.time() - imu.t_ult, edad_camara=time.time() - t_cam,
                         roll=roll, pitch=pitch, fallos_motor=imu.fallos, ejes=imu.ejes)
            info = sup.paso(t, med, salud, dt)
            sup.etapa = "registro / pantalla"
            reg.fila(t, sup, med, info, salud, est, f.get_frame_number())
            if args.ver:
                vis = dibujar(per, med, est, info, sup, conf_min)
                if vis is not None:
                    cv2.imshow("seguidor: vista de pajaro", vis)
                    if (cv2.waitKey(1) & 0xFF) == ord("q"):
                        sup.emergencia("q en la ventana")
            if n_fot % 15 == 0:
                vx, vy, vyaw = sup.orden
                el = info.get("e_lat")
                sys.stdout.write(f"\r{sup.estado:13s} conf {med.confianza:.2f}  "
                                 f"e_lat {('%+5.1f cm' % (100 * el)) if el is not None else '   --  '}  "
                                 f"vx {vx:+.2f} vy {vy:+.2f} vyaw {vyaw:+.2f}  "
                                 f"rumbo {math.degrees(est.psi):+6.1f}  {med.t_proc_ms:4.1f} ms   ")
                sys.stdout.flush()
    except Exception as e:
        motivo_exc = repr(e)
        sup.emergencia(f"excepcion: {e}")
        raise
    finally:
        tecla.cerrar()
        if detener["si"] and sup.estado not in TERMINALES:
            sup.emergencia("Ctrl+C")
        sup.parar()
        sup.cerrar()
        print()
        res = reg.cerrar(sup, dict(t_inicio=t_inicio, t_fin=time.time(), calibracion=info_calib,
                                   confianza_min=conf_min, fuente=fuente, simulacro=args.simulacro,
                                   factor=cfg["control"]["factor"], excepcion=motivo_exc,
                                   config=cfg))
        try:
            pipe.stop()
        except Exception:
            pass
        if args.ver:
            cv2.destroyAllWindows()
        print(f"Final: {res['estado_final']} ({res['motivo']}) · {res['duracion_s']} s · "
              f"error lateral medio {res['error_lateral_medio_m']} m, max {res['error_lateral_max_m']} m · "
              f"confianza > umbral {res['tiempo_confianza_sobre_umbral_pct']} % del tiempo")
        print(f"Registro: {reg.base}.csv / .json")


if __name__ == "__main__":
    main()
