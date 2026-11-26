"""Estado del robot simulado en memoria compartida, para los procesos hijos del puente.

El lazo de simulacion (proceso principal) escribe; el publicador de rt/lowstate y la
camara (procesos aparte, para no pelearse por el GIL de Python) leen.
Todo es float64: [vivo, seq, cam_n, cam_ms, qpos(nq), quat(4), rpy(3), gyro(3), acc(3),
q(nu), dq(nu), mando_lx].
"""

from multiprocessing import shared_memory

import numpy as np


class EstadoCompartido:
    def __init__(self, nombre, nq, nu, crear=False):
        self.nq, self.nu = nq, nu
        n = 4 + nq + 13 + 2 * nu + 1
        if crear:
            try:
                v = shared_memory.SharedMemory(nombre)
                v.close(); v.unlink()
            except FileNotFoundError:
                pass
            self.shm = shared_memory.SharedMemory(nombre, create=True, size=8 * n)
        else:
            # los hijos del puente (spawn) comparten su resource_tracker: no desregistrar
            self.shm = shared_memory.SharedMemory(nombre)
        self.crear = crear
        a = np.ndarray((n,), np.float64, self.shm.buf)
        if crear:
            a[:] = 0.0
            a[0] = 1.0
        self.a = a
        o = 4
        self.qpos = a[o:o + nq]; o += nq
        self.quat = a[o:o + 4]; o += 4
        self.rpy = a[o:o + 3]; o += 3
        self.gyro = a[o:o + 3]; o += 3
        self.acc = a[o:o + 3]; o += 3
        self.q = a[o:o + nu]; o += nu
        self.dq = a[o:o + nu]; o += nu
        self.mando = a[o:o + 1]            # lx del joystick izquierdo (tecla 'j' del puente)

    @property
    def vivo(self):
        return self.a[0] > 0.5

    def parar(self):
        self.a[0] = 0.0

    def cerrar(self):
        self.qpos = self.quat = self.rpy = self.gyro = self.acc = self.q = self.dq = self.mando = self.a = None
        try:
            self.shm.close()
            if self.crear:
                self.shm.unlink()
        except Exception:
            pass
