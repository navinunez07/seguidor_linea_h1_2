#!/usr/bin/env python3
"""Saca capturas de los vídeos reales y les sube la calidad con Real-ESRGAN x4 (CPU).

Para cada instante elige el fotograma más nítido en una ventana de ±0.3 s
(varianza del laplaciano) y lo escala x4 con RealESRGAN_x4plus.
Uso: python3 herramientas/capturas_video.py <carpeta_videos> <pesos RealESRGAN_x4plus.pth> [captura.jpg ...]
"""

import os
import sys

import cv2
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

AQUI = os.path.dirname(os.path.abspath(__file__))
SALIDA = os.path.join(os.path.dirname(AQUI), "datos_reales", "videos", "imagenes_reales")

# (archivo de salida, vídeo, segundo)
CAPTURAS = [
    ("portada.jpg", "nivel3_S.mp4", 53.3),
    ("n1_a.jpg", "nivel1_recta.mp4", 30.0),
    ("n1_b.jpg", "nivel1_recta.mp4", 42.8),
    ("n2_a.jpg", "nivel2_curva_90.mp4", 22.3),
    ("n2_b.jpg", "nivel2_curva_90.mp4", 34.8),
    ("n3_a.jpg", "nivel3_S.mp4", 41.8),
    ("n3_b.jpg", "nivel3_S.mp4", 59.5),
    ("n4_a.jpg", "nivel4_esquina_90.mp4", 11.3),
    ("n4_b.jpg", "nivel4_esquina_90.mp4", 25.0),
    ("n4_1.jpg", "nivel4_esquina_90.mp4", 0.3),
    ("n4_2.jpg", "nivel4_esquina_90.mp4", 3.2),
    ("n4_3.jpg", "nivel4_esquina_90.mp4", 6.5),
    ("n4_4.jpg", "nivel4_esquina_90.mp4", 23.0),
    ("percepcion_real.jpg", "nivel3_S.mp4", 49.5),
]


# ---------------------------------------------------------------- RRDBNet (arquitectura de Real-ESRGAN)
class RDB(nn.Module):
    def __init__(self, nf=64, gc=32):
        super().__init__()
        self.conv1 = nn.Conv2d(nf, gc, 3, 1, 1)
        self.conv2 = nn.Conv2d(nf + gc, gc, 3, 1, 1)
        self.conv3 = nn.Conv2d(nf + 2 * gc, gc, 3, 1, 1)
        self.conv4 = nn.Conv2d(nf + 3 * gc, gc, 3, 1, 1)
        self.conv5 = nn.Conv2d(nf + 4 * gc, nf, 3, 1, 1)
        self.lrelu = nn.LeakyReLU(0.2, True)

    def forward(self, x):
        x1 = self.lrelu(self.conv1(x))
        x2 = self.lrelu(self.conv2(torch.cat((x, x1), 1)))
        x3 = self.lrelu(self.conv3(torch.cat((x, x1, x2), 1)))
        x4 = self.lrelu(self.conv4(torch.cat((x, x1, x2, x3), 1)))
        x5 = self.conv5(torch.cat((x, x1, x2, x3, x4), 1))
        return x5 * 0.2 + x


class RRDB(nn.Module):
    def __init__(self, nf=64, gc=32):
        super().__init__()
        self.rdb1, self.rdb2, self.rdb3 = RDB(nf, gc), RDB(nf, gc), RDB(nf, gc)

    def forward(self, x):
        return self.rdb3(self.rdb2(self.rdb1(x))) * 0.2 + x


class RRDBNet(nn.Module):
    def __init__(self, nf=64, nb=23, gc=32):
        super().__init__()
        self.conv_first = nn.Conv2d(3, nf, 3, 1, 1)
        self.body = nn.Sequential(*[RRDB(nf, gc) for _ in range(nb)])
        self.conv_body = nn.Conv2d(nf, nf, 3, 1, 1)
        self.conv_up1 = nn.Conv2d(nf, nf, 3, 1, 1)
        self.conv_up2 = nn.Conv2d(nf, nf, 3, 1, 1)
        self.conv_hr = nn.Conv2d(nf, nf, 3, 1, 1)
        self.conv_last = nn.Conv2d(nf, 3, 3, 1, 1)
        self.lrelu = nn.LeakyReLU(0.2, True)

    def forward(self, x):
        f = self.conv_first(x)
        f = f + self.conv_body(self.body(f))
        f = self.lrelu(self.conv_up1(F.interpolate(f, scale_factor=2, mode="nearest")))
        f = self.lrelu(self.conv_up2(F.interpolate(f, scale_factor=2, mode="nearest")))
        return self.conv_last(self.lrelu(self.conv_hr(f)))


def mejorar(modelo, img_bgr, tile=240, pad=12):
    """Superresolución x4 por teselas (para no agotar la RAM en CPU)."""
    x = torch.from_numpy(img_bgr[:, :, ::-1].copy()).permute(2, 0, 1).float().div(255).unsqueeze(0)
    _, _, h, w = x.shape
    out = torch.zeros(1, 3, h * 4, w * 4)
    for y0 in range(0, h, tile):
        for x0 in range(0, w, tile):
            y1, x1 = min(y0 + tile, h), min(x0 + tile, w)
            ya, xa = max(y0 - pad, 0), max(x0 - pad, 0)
            yb, xb = min(y1 + pad, h), min(x1 + pad, w)
            with torch.no_grad():
                r = modelo(x[:, :, ya:yb, xa:xb])
            out[:, :, y0 * 4:y1 * 4, x0 * 4:x1 * 4] = r[:, :, (y0 - ya) * 4:(y1 - ya) * 4, (x0 - xa) * 4:(x1 - xa) * 4]
    o = out.squeeze(0).clamp(0, 1).permute(1, 2, 0).numpy()[:, :, ::-1]
    return (o * 255).round().astype(np.uint8)


def mas_nitido(ruta, t, ventana=0.3):
    """Fotograma con mayor varianza del laplaciano en [t-ventana, t+ventana]."""
    cap = cv2.VideoCapture(ruta)
    fps = cap.get(cv2.CAP_PROP_FPS)
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    i0, i1 = max(int((t - ventana) * fps), 0), min(int((t + ventana) * fps), n - 2)
    cap.set(cv2.CAP_PROP_POS_FRAMES, i0)
    mejor, nota, im = None, -1.0, i0
    for i in range(i0, i1 + 1):
        ok, fr = cap.read()
        if not ok:
            break
        v = cv2.Laplacian(cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()
        if v > nota:
            mejor, nota, im = fr, v, i
    cap.release()
    return mejor, im / fps


def main():
    carpeta, pesos = sys.argv[1], sys.argv[2]
    os.makedirs(SALIDA, exist_ok=True)
    torch.set_num_threads(os.cpu_count())
    modelo = RRDBNet()
    sd = torch.load(pesos, map_location="cpu")
    modelo.load_state_dict(sd.get("params_ema", sd.get("params", sd)), strict=True)
    modelo.eval()
    solo = sys.argv[3:]  # opcional: rehacer solo estas capturas
    for nombre, video, t in CAPTURAS:
        if solo and nombre not in solo:
            continue
        fr, tr = mas_nitido(os.path.join(carpeta, video), t)
        hr = mejorar(modelo, fr)
        cv2.imwrite(os.path.join(SALIDA, nombre), hr, [cv2.IMWRITE_JPEG_QUALITY, 93])
        print(f"{nombre}: {video} t={tr:.2f} s  {fr.shape[1]}x{fr.shape[0]} -> {hr.shape[1]}x{hr.shape[0]}", flush=True)


if __name__ == "__main__":
    main()
