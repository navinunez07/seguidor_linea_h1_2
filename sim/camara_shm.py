"""Memoria compartida entre el puente (escribe) y el pyrealsense2 simulado (lee).

Disposicion en /dev/shm/<nombre>:
    cabecera (256 B)          contadores, marca de tiempo, peticiones del cliente
    json     (4096 B)         intrinsecos, extrinsecos, escala de profundidad
    color    H*W*3  uint8     RGB
    depth    H*W    uint16    z en unidades de escala_profundidad (0 = sin dato)
    ir1      H*W    uint8
    ir2      H*W    uint8

Se usa un "seqlock": el escritor pone seq impar mientras escribe y par al acabar; el
lector copia y repite si seq ha cambiado o era impar. Asi nunca se lee un fotograma a
medias y el escritor no espera nunca al lector.
"""

import json
import struct
import time
from multiprocessing import shared_memory

import numpy as np

CAB = 256
JSN = 4096
# seq, numero_fotograma, t_ms, emisor_estado, emisor_pedido, mascara_pedida, vivo_ms, W, H
_FMT = "<QQdiiidII"
_OFF_PEDIDO = struct.calcsize("<QQdi")          # emisor_pedido (int32)
_OFF_MASCARA = _OFF_PEDIDO + 4                   # mascara de flujos pedidos (int32)

FLUJO_COLOR, FLUJO_DEPTH, FLUJO_IR1, FLUJO_IR2 = 1, 2, 4, 8


def _tam(W, H):
    return CAB + JSN + H * W * 3 + H * W * 2 + H * W * 2


class _Vistas:
    def __init__(self, buf, W, H):
        o = CAB + JSN
        self.color = np.ndarray((H, W, 3), np.uint8, buf, o); o += H * W * 3
        self.depth = np.ndarray((H, W), np.uint16, buf, o); o += H * W * 2
        self.ir1 = np.ndarray((H, W), np.uint8, buf, o); o += H * W
        self.ir2 = np.ndarray((H, W), np.uint8, buf, o)


class Escritor:
    def __init__(self, nombre, W, H, info):
        try:
            viejo = shared_memory.SharedMemory(nombre)
            viejo.close(); viejo.unlink()
        except FileNotFoundError:
            pass
        self.shm = shared_memory.SharedMemory(nombre, create=True, size=_tam(W, H))
        self.buf = self.shm.buf
        self.W, self.H = W, H
        self.v = _Vistas(self.buf, W, H)
        self.seq = 0
        j = json.dumps(info).encode()
        assert len(j) < JSN
        self.buf[CAB:CAB + len(j)] = j
        self._cab(0, 0.0, 1, -1, 0)

    def _cab(self, nfot, t_ms, emisor, pedido, mascara):
        struct.pack_into(_FMT, self.buf, 0, self.seq, nfot, t_ms, emisor, pedido, mascara,
                         time.time() * 1000.0, self.W, self.H)

    def peticiones(self):
        """(emisor_pedido, mascara) que ha escrito el cliente. emisor -1 = sin peticion."""
        _, _, _, _, pedido, mascara, _, _, _ = struct.unpack_from(_FMT, self.buf, 0)
        return pedido, mascara

    def limpiar_peticion_emisor(self):
        struct.pack_into("<i", self.buf, _OFF_PEDIDO, -1)

    def escribir(self, nfot, t_ms, emisor, color=None, depth=None, ir1=None, ir2=None):
        pedido, mascara = self.peticiones()
        self.seq += 1
        struct.pack_into("<Q", self.buf, 0, self.seq)
        if color is not None: self.v.color[:] = color
        if depth is not None: self.v.depth[:] = depth
        if ir1 is not None: self.v.ir1[:] = ir1
        if ir2 is not None: self.v.ir2[:] = ir2
        self.seq += 1
        self._cab(nfot, t_ms, emisor, pedido, mascara)

    def latido(self):
        struct.pack_into("<d", self.buf, struct.calcsize("<QQdiiid") - 8, time.time() * 1000.0)

    def cerrar(self):
        try:
            self.v = None
            self.buf = None
            self.shm.close()
            self.shm.unlink()
        except Exception:
            pass


class Lector:
    def __init__(self, nombre):
        # track=False: que el resource_tracker no borre la memoria del puente al salir
        try:
            self.shm = shared_memory.SharedMemory(nombre, track=False)
        except TypeError:   # Python < 3.13 no tiene track
            self.shm = shared_memory.SharedMemory(nombre)
            try:
                from multiprocessing import resource_tracker
                resource_tracker.unregister(self.shm._name, "shared_memory")
            except Exception:
                pass
        self.buf = self.shm.buf
        c = self.cabecera()
        self.W, self.H = c["W"], c["H"]
        self.v = _Vistas(self.buf, self.W, self.H)
        raw = bytes(self.buf[CAB:CAB + JSN]).split(b"\0", 1)[0]
        self.info = json.loads(raw.decode())

    def cabecera(self):
        seq, nfot, t_ms, emisor, pedido, mascara, vivo, W, H = struct.unpack_from(_FMT, self.buf, 0)
        return dict(seq=seq, n=nfot, t_ms=t_ms, emisor=emisor, pedido=pedido,
                    mascara=mascara, vivo_ms=vivo, W=W, H=H)

    def pedir_emisor(self, on):
        struct.pack_into("<i", self.buf, _OFF_PEDIDO, 1 if on else 0)

    def pedir_flujos(self, mascara):
        struct.pack_into("<i", self.buf, _OFF_MASCARA, int(mascara))

    def leer(self, ultimo_n=None, timeout_s=5.0):
        """Espera un fotograma con numero distinto de ultimo_n y lo copia entero."""
        t0 = time.time()
        while True:
            c = self.cabecera()
            if c["seq"] % 2 == 0 and c["n"] > 0 and c["n"] != ultimo_n:
                out = (self.v.color.copy(), self.v.depth.copy(), self.v.ir1.copy(), self.v.ir2.copy())
                c2 = self.cabecera()
                if c2["seq"] == c["seq"]:
                    return c, out
                continue
            if time.time() - t0 > timeout_s:
                return None, None
            time.sleep(0.001)

    def cerrar(self):
        try:
            self.v = None
            self.buf = None
            self.shm.close()
        except Exception:
            pass
