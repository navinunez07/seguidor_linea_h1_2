"""Parada del operador con la tecla ESPACIO en el terminal del seguidor (idea de h1_2_utec).

ESPACIO -> StopMove (velocidad 0): el robot se queda DE PIE. Es la parada normal del operador del PC;
L2+B del mando sigue siendo el ultimo recurso (en el robot real amortigua y, sin grua, se desploma).

El terminal pasa a modo cbreak (cada tecla llega sin Enter; Ctrl+C sigue funcionando) y un hilo lo
lee. Sin terminal (bringup con --confirmar-auto, sin ssh -t) no hay tecla y no se toca nada.
"""

import os
import select
import sys
import termios
import threading
import tty


class TeclaParada:
    def __init__(self, al_pulsar, tecla=b" "):
        self.al_pulsar = al_pulsar
        self.tecla = tecla
        self.fd = sys.stdin.fileno()
        self.activo = os.isatty(self.fd)
        self._viejo = None
        self._fin = threading.Event()
        self._hilo = None

    def abrir(self):
        if self.activo:
            self._viejo = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
            self._hilo = threading.Thread(target=self._leer, daemon=True)
            self._hilo.start()
        return self

    def _leer(self):
        while not self._fin.is_set():
            listo, _, _ = select.select([self.fd], [], [], 0.05)
            if not listo:
                continue
            try:
                datos = os.read(self.fd, 64)
            except OSError:
                return
            if not datos:
                return
            if self.tecla in datos:
                self.al_pulsar()
                return

    def cerrar(self):
        """Devuelve el terminal a su modo normal (llamar siempre, en el finally)."""
        self._fin.set()
        if self._hilo is not None:
            self._hilo.join(timeout=0.5)
        if self._viejo is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self._viejo)
            self._viejo = None
