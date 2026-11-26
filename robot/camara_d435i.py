#!/usr/bin/env python3
"""Servidor de la D435i REAL para el seguidor de linea, en el PC2 del H1-2.

Por que existe: en el PC2 la camara solo se abre con sudo y el DDS de Unitree NO arranca con
sudo (fs.protected_regular=2; hallazgo del 05/10/2026 en el repo h1_2_utec). Asi que la camara va
en este proceso (con sudo) y el seguidor (sin sudo, con el DDS) la lee de memoria compartida, la
MISMA que usa el simulador: el seguidor carga pyrealsense2_sim/ y no sabe si la camara es real.

    sudo PYTHONNOUSERSITE=1 /home/unitree/teleop_venv/bin/python robot/camara_d435i.py
    (o robot/seguidor_robot.sh camara)

Publica IR1 (y profundidad si se pide) a 640x480 y 30 fps en /dev/shm/h12_d435i_real con
permisos 0666. Atiende las peticiones del cliente: emisor encendido/apagado y flujos pedidos.
Ctrl+C para cerrar (borra la memoria).
"""

import argparse
import json
import os
import signal
import stat
import sys
import time

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), "sim"))
import camara_shm  # noqa: E402

import pyrealsense2 as rs  # noqa: E402   (el REAL: no poner pyrealsense2_sim en el PYTHONPATH)


def main():
    ap = argparse.ArgumentParser(description="D435i real -> memoria compartida del seguidor")
    ap.add_argument("--shm", default="h12_d435i_real")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--profundidad", action="store_true", help="publicar tambien la profundidad z16")
    ap.add_argument("--color", action="store_true", help="publicar tambien el color")
    ap.add_argument("--prueba-con-simulador", action="store_true",
                    help="(solo pruebas en el PC) aceptar el pyrealsense2 simulado como camara de origen")
    ap.add_argument("--emisor", type=int, default=0, choices=[0, 1],
                    help="emisor al arrancar (0: apagado para andar, como se decidio en el robot)")
    args = ap.parse_args()

    if getattr(rs, "SIMULADO", False) and not args.prueba_con_simulador:
        sys.exit("Se ha cargado el pyrealsense2 SIMULADO: quita pyrealsense2_sim del PYTHONPATH.")

    W, H = 640, 480
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.infrared, 1, W, H, rs.format.y8, args.fps)
    if args.profundidad:
        cfg.enable_stream(rs.stream.depth, W, H, rs.format.z16, args.fps)
    if args.color:
        cfg.enable_stream(rs.stream.color, W, H, rs.format.bgr8, args.fps)
    try:
        perfil = pipe.start(cfg)
    except RuntimeError as e:
        sys.exit(f"No se pudo abrir la D435i: {e}\n"
                 "  ¿sudo? ¿esta abierta por camara.py o el teleop XR? (camara.sh parar) "
                 "¿enumera a 5000 Mbps? (camara.sh usb). Si no llegan fotogramas: camara.sh reset")
    dev = perfil.get_device()
    sensor = dev.first_depth_sensor()
    escala = sensor.get_depth_scale()
    emisor = bool(args.emisor)
    try:
        sensor.set_option(rs.option.emitter_enabled, 1 if emisor else 0)
    except Exception as e:
        print("aviso: no se pudo fijar el emisor:", e)

    def intr(s, i=0):
        p = perfil.get_stream(s, i) if i else perfil.get_stream(s)
        k = p.as_video_stream_profile().get_intrinsics()
        return dict(fx=k.fx, fy=k.fy, cx=k.ppx, cy=k.ppy)

    i_ir = intr(rs.stream.infrared, 1)
    i_col = intr(rs.stream.color) if args.color else i_ir
    off_col = 0.015
    if args.color:   # IR1 es el origen de la profundidad
        off_col = perfil.get_stream(rs.stream.infrared, 1).get_extrinsics_to(
            perfil.get_stream(rs.stream.color)).translation[0]
    info = dict(ancho=W, alto=H, fps=args.fps, color=i_col, ir=i_ir, escala_profundidad=escala,
                offset_color_y=off_col, base_estereo=0.050,
                serie=dev.get_info(rs.camera_info.serial_number),
                nombre=dev.get_info(rs.camera_info.name) + " (real)")
    shm = camara_shm.Escritor(args.shm, W, H, info)
    os.chmod("/dev/shm/" + args.shm, stat.S_IRUSR | stat.S_IWUSR | stat.S_IRGRP | stat.S_IWGRP
             | stat.S_IROTH | stat.S_IWOTH)          # el seguidor corre sin sudo
    print(f"D435i {info['serie']} -> /dev/shm/{args.shm} · IR1 {W}x{H}@{args.fps}"
          f"{' + profundidad' if args.profundidad else ''}{' + color' if args.color else ''}"
          f" · emisor {'ON' if emisor else 'OFF'}")
    print("intrinsecos IR:", json.dumps(i_ir))

    vivo = {"si": True}
    signal.signal(signal.SIGINT, lambda *_: vivo.__setitem__("si", False))
    signal.signal(signal.SIGTERM, lambda *_: vivo.__setitem__("si", False))
    n = 0
    t0 = time.time()
    try:
        while vivo["si"]:
            pedido, _ = shm.peticiones()
            if pedido in (0, 1) and bool(pedido) != emisor:
                try:
                    sensor.set_option(rs.option.emitter_enabled, pedido)
                    emisor = bool(pedido)
                    print(f"emisor {'ON' if emisor else 'OFF'} (pedido por el seguidor)")
                except Exception as e:
                    print("aviso: emisor:", e)
                shm.limpiar_peticion_emisor()
            ok, f = pipe.try_wait_for_frames(1000)
            if not ok:
                print("aviso: 1 s sin fotogramas de la camara")
                shm.latido()
                continue
            t_ms = time.time() * 1000.0          # reloj del sistema, el mismo que la IMU del seguidor
            ir = np.asanyarray(f.get_infrared_frame(1).get_data())
            dep = np.asanyarray(f.get_depth_frame().get_data()) if args.profundidad else None
            col = None
            if args.color:
                col = np.asanyarray(f.get_color_frame().get_data())[:, :, ::-1]   # la memoria guarda RGB
            n += 1
            shm.escribir(n, t_ms, int(emisor), color=col, depth=dep, ir1=ir)
            if n % 300 == 0:
                print(f"{n} fotogramas · {n / (time.time() - t0):.1f} fps")
    finally:
        pipe.stop()
        shm.cerrar()
        print("camara cerrada")


if __name__ == "__main__":
    main()
