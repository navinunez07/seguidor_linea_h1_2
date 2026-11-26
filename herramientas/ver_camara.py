#!/usr/bin/env python3
"""Las cuatro imagenes de la D435i + IMU del robot, en una ventana de OpenCV.

Usa SOLO las interfaces del robot real (pyrealsense2 y rt/lowstate), asi que vale
igual contra el simulador (./con_sim.sh herramientas/ver_camara.py) que en el PC2
(con sudo y el python de teleop_venv, y con --iface eth0).

Teclas: e = encender/apagar el emisor IR · g = guardar PNG de los 4 flujos · q = salir
"""

import argparse
import math
import os
import time

import cv2
import numpy as np
import pyrealsense2 as rs

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="lo")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--sin-imu", action="store_true")
    ap.add_argument("--carpeta", default="capturas")
    args = ap.parse_args()

    ultimo = {}
    if not args.sin_imu:
        ChannelFactoryInitialize(0, args.iface)
        sub = ChannelSubscriber("rt/lowstate", LowState_)
        sub.Init(lambda m: ultimo.__setitem__("m", m), 10)

    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, args.fps)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, args.fps)
    cfg.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, args.fps)
    cfg.enable_stream(rs.stream.infrared, 2, 640, 480, rs.format.y8, args.fps)
    perfil = pipe.start(cfg)
    sensor = perfil.get_device().first_depth_sensor()
    emisor = True
    print("simulada:", getattr(rs, "SIMULADO", False), "· escala profundidad", sensor.get_depth_scale())
    print("color", perfil.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics())
    print("ir   ", perfil.get_stream(rs.stream.infrared, 1).as_video_stream_profile().get_intrinsics())

    t_ant, fps = time.time(), 0.0
    try:
        while True:
            f = pipe.wait_for_frames()
            ahora = time.time()
            fps = 0.9 * fps + 0.1 / max(ahora - t_ant, 1e-3)
            t_ant = ahora
            col = np.asanyarray(f.get_color_frame().get_data())
            dep = np.asanyarray(f.get_depth_frame().get_data())
            ir1 = np.asanyarray(f.get_infrared_frame(1).get_data())
            ir2 = np.asanyarray(f.get_infrared_frame(2).get_data())
            dc = cv2.applyColorMap(cv2.convertScaleAbs(dep, alpha=0.06), cv2.COLORMAP_JET)
            rejilla = np.vstack([np.hstack([col, dc]),
                                 np.hstack([cv2.cvtColor(ir1, cv2.COLOR_GRAY2BGR),
                                            cv2.cvtColor(ir2, cv2.COLOR_GRAY2BGR)])])
            lat = (time.time() * 1000.0 - f.get_timestamp())
            txt = f"#{f.get_frame_number()}  {fps:4.1f} fps  latencia {lat:4.0f} ms  emisor {'ON' if emisor else 'OFF'}"
            m = ultimo.get("m")
            if m is not None:
                r, p, y = (math.degrees(v) for v in m.imu_state.rpy)
                txt += f"   IMU roll {r:+5.1f} pitch {p:+5.1f} yaw {y:+6.1f}"
            cv2.putText(rejilla, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            cv2.imshow("D435i: color | profundidad / IR1 | IR2", cv2.resize(rejilla, (960, 720)))
            k = cv2.waitKey(1) & 0xFF
            if k == ord("q"):
                break
            if k == ord("e"):
                emisor = not emisor
                sensor.set_option(rs.option.emitter_enabled, 1 if emisor else 0)
            if k == ord("g"):
                os.makedirs(args.carpeta, exist_ok=True)
                sello = time.strftime("%Y%m%d_%H%M%S")
                for n, img in (("color", col), ("depth", dep), ("ir1", ir1), ("ir2", ir2)):
                    cv2.imwrite(os.path.join(args.carpeta, f"{sello}_{n}.png"), img)
                print("guardado", sello)
    finally:
        pipe.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
