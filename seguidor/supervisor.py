"""Bloque SUPERVISOR: estado + control + salud del robot -> orden final o parada.

Es el UNICO bloque que llama a Move y a StopMove. Estados:

    ESPERA ──(palabra)──▶ SEGUIMIENTO ──(barra confirmada)──▶ APROX_FIN ──▶ FIN
                            │   ▲   │
              (sin linea)   │   │   └─(esquina confirmada)─▶ APROX_ESQUINA ─▶ GIRO ─┐
                            ▼   │                                                   │
                       LINEA_PERDIDA ──(t > t_perdida_max)──▶ PARADA               │
                            ▲──────────────────────────────────────────────────────┘
    cualquier estado ──(roll/pitch > 20°, motor en fallo, sin lowstate, sin camara,
                        excepcion, Ctrl+C, vigilante)──▶ EMERGENCIA (StopMove)

El vigilante es un hilo aparte: si el lazo principal deja de latir 0.5 s (camara
colgada, proceso lento...) manda StopMove por su cuenta.
"""

import math
import threading
import time

import numpy as np

ESPERA, SEGUIMIENTO, LINEA_PERDIDA, APROX_FIN, APROX_ESQUINA, GIRO, FIN, PARADA, EMERGENCIA = (
    "ESPERA", "SEGUIMIENTO", "LINEA_PERDIDA", "APROX_FIN", "APROX_ESQUINA", "GIRO", "FIN",
    "PARADA", "EMERGENCIA")
TERMINALES = (FIN, PARADA, EMERGENCIA)


class Supervisor:
    def __init__(self, cfg, control, estimador, cliente=None, log=print):
        self.c = cfg
        self.ctl = control
        self.est = estimador
        self.cliente = cliente                # None = simulacro: se calcula pero no se manda
        self.log = log
        self.estado = ESPERA
        self.motivo = ""
        self.lock = threading.Lock()
        self.t_ultimo_move = 0.0
        self.orden = (0.0, 0.0, 0.0)
        self.enviado = False
        self.t_estado = time.time()
        self.t_sin_linea = None
        self.conf_f = 0.0
        self.latido = time.time()
        self.etapa = "inicio"                 # que hacia el lazo (para el mensaje del vigilante)
        self.aviso_externo = None             # lo pone el hilo de la FSM
        # solo en SIMULACRO con --ver: la ventana por SSH -X frena el lazo; como no se manda nada al
        # robot, el vigilante avisa en vez de parar. Con cliente (andar) se ignora: siempre para.
        self.vigilante_solo_aviso = False
        self.t_empezar = None
        self.psi_obj = None
        self.vivo = True
        self.n_move = 0
        self._vig = threading.Thread(target=self._vigilante, daemon=True)
        self._vig.start()

    # ------------------------------------------------------------------ ordenes
    def _move(self, vx, vy, vyaw, t):
        self.orden = (vx, vy, vyaw)
        self.est.orden(t, vx, vy, vyaw)
        periodo = 1.0 / self.c["supervisor"]["hz_move"]
        self.enviado = False
        if t - self.t_ultimo_move < periodo:
            return
        self.t_ultimo_move = t
        if self.cliente is not None:
            etapa, self.etapa = self.etapa, "Move (RPC)"
            with self.lock:
                self.cliente.Move(float(vx), float(vy), float(vyaw))   # duration = 1 s
            self.etapa = etapa
        self.enviado = True
        self.n_move += 1

    def parar(self, t=None):
        t = time.time() if t is None else t
        self.orden = (0.0, 0.0, 0.0)
        self.est.orden(t, 0.0, 0.0, 0.0)
        if self.cliente is not None:
            with self.lock:
                for _ in range(2):
                    try:
                        self.cliente.StopMove()
                        break
                    except Exception as e:
                        self.log(f"StopMove fallo: {e}")
        self.enviado = True

    def _cambiar(self, nuevo, motivo=""):
        if nuevo != self.estado:
            self.log(f"[{time.strftime('%H:%M:%S')}] {self.estado} -> {nuevo}" + (f"  ({motivo})" if motivo else ""))
            self.estado = nuevo
            self.t_estado = time.time()
            if motivo:
                self.motivo = motivo

    def parada_operador(self, motivo):
        """Parada pedida por el operador (tecla ESPACIO): StopMove YA, desde el hilo del teclado,
        sin esperar a la siguiente vuelta del lazo. El robot se queda de pie."""
        if self.estado not in TERMINALES:
            self._cambiar(PARADA, motivo)
        self.parar()

    def emergencia(self, motivo):
        if self.estado != EMERGENCIA:
            self._cambiar(EMERGENCIA, motivo)
        self.parar()

    # ------------------------------------------------------------------ vigilante
    def _vigilante(self):
        while self.vivo:
            time.sleep(0.05)
            if self.estado in (ESPERA,) + TERMINALES:
                continue
            if time.time() - self.latido > 0.5:
                if self.vigilante_solo_aviso and self.cliente is None:
                    lat = self.latido
                    self.log(f"\n  (simulacro --ver: el lazo no late desde hace 0.5 s, en: {self.etapa}; solo aviso)")
                    while self.vivo and self.latido == lat:     # un aviso por atasco
                        time.sleep(0.05)
                    continue
                self.emergencia(f"vigilante: el lazo principal no late desde hace 0.5 s (en: {self.etapa})")

    def cerrar(self):
        self.vivo = False

    # ------------------------------------------------------------------ salud
    def comprobar_salud(self, salud):
        s = self.c["supervisor"]
        if self.aviso_externo:
            return self.aviso_externo
        # joystick fuera de cero = el operador interviene (como h1_2_utec). En simulacro no
        # (cliente None): ahi el operador lleva el robot con el mando a proposito.
        ejes = salud.get("ejes")
        if self.cliente is not None and ejes and max(abs(e) for e in ejes) > s.get("umbral_joystick", 0.05):
            return "joystick del mando fuera de cero: intervencion del operador"
        if self.t_empezar is not None and time.time() - self.t_empezar > s.get("duracion_max_s", 1e9):
            return f"tirada mas larga que {s['duracion_max_s']:.0f} s"
        if salud["edad_lowstate"] > s["edad_max_lowstate"]:
            return f"sin rt/lowstate desde hace {salud['edad_lowstate']:.2f} s"
        if salud["edad_camara"] > s["edad_max_camara"]:
            return f"camara sin fotogramas desde hace {salud['edad_camara']:.2f} s"
        if max(abs(salud["roll"]), abs(salud["pitch"])) > math.radians(s["inclinacion_max_deg"]):
            return f"inclinacion excesiva: roll {math.degrees(salud['roll']):.1f}, pitch {math.degrees(salud['pitch']):.1f}"
        if salud["fallos_motor"]:
            return f"motores en fallo: {salud['fallos_motor']}"
        return None

    # ------------------------------------------------------------------ paso
    def empezar(self):
        self.t_empezar = time.time()
        self._cambiar(SEGUIMIENTO, "confirmado")
        self.latido = time.time()

    def paso(self, t, med, salud, dt):
        """Un ciclo. Devuelve dict con lo calculado (para el registro y la depuracion)."""
        self.latido = time.time()
        info = dict(mira=None, kappa=0.0, d_fin=None, d_esq=None, e_lat=None)
        if self.estado in TERMINALES or self.estado == ESPERA:
            return info
        fallo = self.comprobar_salud(salud)
        if fallo:
            self.emergencia(fallo)
            return info

        c = self.c
        est, ctl = self.est, self.ctl
        conf = med.confianza if med is not None and med.ok else 0.0
        self.conf_f += (conf - self.conf_f) * min(1.0, dt / 0.3)
        P = est.linea_robot()
        info["n_linea"] = len(P)
        info["x_linea"] = (float(P[:, 0].min()), float(P[:, 0].max())) if len(P) else None
        info["n_mem"] = len(est.mem)
        info["x_traza"] = float(med.pts[0, 0]) if med is not None and med.ok and len(med.pts) else None
        # error bajo los pies: de la percepcion si el trazo empieza cerca (no depende de la
        # odometria); si no, de la memoria (zona ciega, hueco, final)
        if med is not None and med.ok and med.e_lat_fiable and conf >= c["control"]["confianza_min"]:
            e_lat = med.e_lat
        else:
            e_lat = est.error_lateral(P)
        info["e_lat"] = e_lat
        tope = None

        # ---- rasgos confirmados
        cf, ce = c["fin"], c["esquina"]
        if est.fin.confirmado(cf["confirmaciones"], 0.8):
            d = est.d_fin()
            info["d_fin"] = float(est.a_rasgo(est.fin)[0]) if d is None else float(d)
            info["escala_fin"] = est.escala_fin
        if est.esquina.confirmado(ce["confirmaciones"], 0.8):
            info["d_esq"] = float(est.a_rasgo(est.esquina)[0])

        if self.estado in (SEGUIMIENTO, LINEA_PERDIDA) and info["d_fin"] is not None:
            self._cambiar(APROX_FIN, f"barra de fin a {info['d_fin']:.2f} m")
        if self.estado in (SEGUIMIENTO, LINEA_PERDIDA) and info["d_esq"] is not None and info["d_fin"] is None:
            self._cambiar(APROX_ESQUINA, f"esquina ({'izquierda' if est.esquina.lado > 0 else 'derecha'}) a {info['d_esq']:.2f} m")

        # lo que anda al frenar, con la velocidad real (escala medida con la barra; 1 sin ella)
        v_parada = est.escala_fin * est.v[0] * (c["estimacion"]["retardo_s"] + c["estimacion"]["tau_s"][0])

        # ---- giro sobre el eje en la esquina
        if self.estado == GIRO:
            vyaw, hecho = ctl.girar_a(est.psi, self.psi_obj, math.radians(ce["tolerancia_deg"]))
            if hecho:
                self._move(0.0, 0.0, 0.0, t)
                if time.time() - self.t_estado > 0.3 and abs(est.v[0]) < 0.02:
                    est.olvidar_linea()
                    self._cambiar(SEGUIMIENTO, "giro de esquina terminado")
            else:
                self.t_estado = time.time()
                self._move(0.0, 0.0, vyaw, t)
            return info

        if self.estado == APROX_ESQUINA:
            d = info["d_esq"] - ce["objetivo_pelvis"]
            tope = max(0.0, cf["frenada_k"] * d)
            if d <= v_parada + 0.01:
                self._move(0.0, 0.0, 0.0, t)
                if abs(est.v[0]) < 0.02:
                    # rumbo de la linea antes de la esquina = rumbo actual del robot
                    self.psi_obj = est.psi + est.esquina.lado * math.pi / 2
                    self._cambiar(GIRO, f"girar {'+' if est.esquina.lado > 0 else '-'}90 grados")
                return info

        if self.estado == APROX_FIN:
            d = info["d_fin"] - cf["objetivo_pelvis"]
            tope = max(0.0, cf["frenada_k"] * d)
            if d <= v_parada + 0.01:
                self.parar(t)
                self._cambiar(FIN, f"parado ante la barra (estimado {info['d_fin']:.2f} m de la pelvis)")
                return info

        # ---- seguimiento (tambien durante las aproximaciones)
        vx, vy, vyaw, ci = ctl.seguir(P, e_lat, self.conf_f, est.v, self.orden[2], dt, vx_tope=tope,
                                    deriva=est.deriva)
        info.update(ci)
        if ci["mira"] is None:
            if self.t_sin_linea is None:
                self.t_sin_linea = t
            if self.estado in (SEGUIMIENTO,):
                self._cambiar(LINEA_PERDIDA, "no hay linea por delante")
            if t - self.t_sin_linea > c["supervisor"]["t_perdida_max"]:
                self.parar(t)
                self._cambiar(PARADA, f"linea perdida mas de {c['supervisor']['t_perdida_max']} s")
                return info
            # mantener rumbo (IMU) y avanzar despacio un poco, por si es la interrupcion
            self._move(c["control"]["vx_min"] if tope is None else min(tope, c["control"]["vx_min"]), 0.0, 0.0, t)
            return info
        self.t_sin_linea = None
        if self.estado == LINEA_PERDIDA:
            self._cambiar(SEGUIMIENTO, "linea recuperada")
        self._move(vx, vy, vyaw, t)
        return info
