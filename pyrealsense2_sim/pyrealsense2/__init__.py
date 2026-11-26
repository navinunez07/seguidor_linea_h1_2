"""pyrealsense2 SIMULADO: la D435i del puente MuJoCo con la API del pyrealsense2 real.

Poniendo esta carpeta delante en PYTHONPATH (lo hace con_sim.sh), `import pyrealsense2
as rs` carga esto en vez de la libreria de Intel y el codigo del equipo no cambia:

    pipeline = rs.pipeline(); config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    config.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, 30)
    perfil = pipeline.start(config)
    frames = pipeline.wait_for_frames()
    color = np.asanyarray(frames.get_color_frame().get_data())

Implementado: pipeline, config, frames (color/depth/infrared 1 y 2), intrinsecos y
extrinsecos, depth_sensor (escala, emitter_enabled, laser_power), align, colorizer,
rs2_deproject_pixel_to_point / rs2_project_point_to_pixel / rs2_transform_point_to_point,
context().query_devices() y hardware_reset(). Los filtros de post-proceso (decimation,
spatial, temporal, hole_filling) existen pero devuelven el fotograma tal cual.
NO implementado: flujos accel/gyro de la D435i (usar la IMU del robot, rt/lowstate),
grabacion .bag y la mayoria de opciones del sensor.

Como en el robot, la camara solo la puede abrir UN proceso a la vez.
"""

import fcntl
import os
import sys
import time

import numpy as np

_AQUI = os.path.dirname(os.path.abspath(__file__))
_SIM = os.path.normpath(os.path.join(_AQUI, "..", "..", "sim"))
if _SIM not in sys.path:
    sys.path.insert(0, _SIM)
import camara_shm  # noqa: E402

SIMULADO = True
__version__ = "2.55.1-sim"
NOMBRE_SHM = os.environ.get("D435I_SIM_SHM", "h12_d435i_sim")


# =========================================================================== enums
class _Enum:
    def __init__(self, tipo, nombre, valor):
        self._tipo, self.name, self.value = tipo, nombre, valor

    def __repr__(self):
        return f"{self._tipo}.{self.name}"

    __str__ = __repr__

    def __eq__(self, o):
        return isinstance(o, _Enum) and o._tipo == self._tipo and o.value == self.value

    def __hash__(self):
        return hash((self._tipo, self.value))

    def __int__(self):
        return self.value


def _enum(tipo, nombres):
    clase = type(tipo, (), {})
    for i, n in enumerate(nombres):
        setattr(clase, n, _Enum(tipo, n, i))
    return clase


stream = _enum("stream", ["any", "depth", "color", "infrared", "fisheye", "gyro", "accel",
                          "gpio", "pose", "confidence"])
format = _enum("format", ["any", "z16", "disparity16", "xyz32f", "yuyv", "rgb8", "bgr8",
                          "rgba8", "bgra8", "y8", "y16", "raw10", "raw16", "raw8"])
option = _enum("option", ["backlight_compensation", "brightness", "contrast", "exposure", "gain",
                          "gamma", "hue", "saturation", "sharpness", "white_balance",
                          "enable_auto_exposure", "enable_auto_white_balance", "visual_preset",
                          "laser_power", "accuracy", "motion_range", "filter_option",
                          "confidence_threshold", "emitter_enabled", "frames_queue_size",
                          "total_frame_drops", "auto_exposure_mode", "power_line_frequency",
                          "asic_temperature", "error_polling_enabled", "projector_temperature",
                          "output_trigger_enabled", "motion_module_temperature", "depth_units",
                          "enable_motion_correction", "auto_exposure_priority"])
camera_info = _enum("camera_info", ["name", "serial_number", "firmware_version",
                                    "recommended_firmware_version", "physical_port",
                                    "debug_op_code", "advanced_mode", "product_id",
                                    "camera_locked", "usb_type_descriptor", "product_line",
                                    "asic_serial_number", "firmware_update_id"])
distortion = _enum("distortion", ["none", "modified_brown_conrady", "inverse_brown_conrady",
                                  "ftheta", "brown_conrady", "kannala_brandt4"])
timestamp_domain = _enum("timestamp_domain", ["hardware_clock", "system_time", "global_time"])


class error(RuntimeError):
    pass


# ================================================================== intrinsecos
class intrinsics:
    def __init__(self):
        self.width = self.height = 0
        self.ppx = self.ppy = self.fx = self.fy = 0.0
        self.model = distortion.brown_conrady
        self.coeffs = [0.0] * 5

    def __repr__(self):
        return (f"[ {self.width}x{self.height}  p[{self.ppx} {self.ppy}]  f[{self.fx} {self.fy}]  "
                f"{self.model.name}  {self.coeffs} ]")


class extrinsics:
    def __init__(self, rotation=None, translation=None):
        self.rotation = rotation or [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
        self.translation = translation or [0.0, 0.0, 0.0]

    def __repr__(self):
        return f"rotation: {self.rotation}\ntranslation: {self.translation}"


def rs2_deproject_pixel_to_point(intrin, pixel, depth):
    x = (pixel[0] - intrin.ppx) / intrin.fx
    y = (pixel[1] - intrin.ppy) / intrin.fy
    return [depth * x, depth * y, depth]


def rs2_project_point_to_pixel(intrin, point):
    x, y, z = point
    if z <= 0:
        return [0.0, 0.0]
    return [x / z * intrin.fx + intrin.ppx, y / z * intrin.fy + intrin.ppy]


def rs2_transform_point_to_point(extrin, point):
    R = np.array(extrin.rotation, float).reshape(3, 3, order="F")   # librealsense: columna mayor
    return list(R @ np.asarray(point, float) + np.asarray(extrin.translation, float))


# ===================================================================== perfiles
class stream_profile:
    def __init__(self, tipo, indice, fmt, fps, W, H, intr, pos_x):
        self._tipo, self._indice, self._fmt, self._fps = tipo, indice, fmt, fps
        self._W, self._H, self._intr, self._pos_x = W, H, intr, pos_x

    def stream_type(self): return self._tipo
    def stream_index(self): return self._indice
    def format(self): return self._fmt
    def fps(self): return self._fps
    def stream_name(self):
        return {stream.color: "Color", stream.depth: "Depth"}.get(self._tipo, f"Infrared {self._indice}")
    def unique_id(self): return hash((self._tipo, self._indice)) & 0xFFFF
    def is_video_stream_profile(self): return True
    def as_video_stream_profile(self): return self
    def as_stream_profile(self): return self
    def width(self): return self._W
    def height(self): return self._H
    def get_intrinsics(self): return self._intr

    def get_extrinsics_to(self, otro):
        # todos los sensores son paralelos: solo hay traslacion en x (marco optico)
        return extrinsics(translation=[self._pos_x - otro._pos_x, 0.0, 0.0])

    def __repr__(self):
        return f"<pyrealsense2.video_stream_profile: {self.stream_name()}({self._indice}) " \
               f"{self._W}x{self._H} @ {self._fps}fps {self._fmt.name}>"


video_stream_profile = stream_profile


# ====================================================================== frames
class frame:
    def __init__(self, datos, perfil, n, t_ms):
        self._d, self._p, self._n, self._t = datos, perfil, n, t_ms

    def get_data(self): return self._d
    @property
    def data(self): return self._d
    def get_profile(self): return self._p
    @property
    def profile(self): return self._p
    def get_frame_number(self): return self._n
    @property
    def frame_number(self): return self._n
    def get_timestamp(self): return self._t
    @property
    def timestamp(self): return self._t
    def get_frame_timestamp_domain(self): return timestamp_domain.global_time
    def get_width(self): return self._d.shape[1]
    def get_height(self): return self._d.shape[0]
    @property
    def width(self): return self._d.shape[1]
    @property
    def height(self): return self._d.shape[0]
    def get_bytes_per_pixel(self): return self._d.itemsize * (self._d.shape[2] if self._d.ndim == 3 else 1)
    def get_stride_in_bytes(self): return self.get_width() * self.get_bytes_per_pixel()
    def get_data_size(self): return self._d.nbytes
    def is_video_frame(self): return True
    def is_depth_frame(self): return self._p.stream_type() == stream.depth
    def is_frameset(self): return False
    def as_video_frame(self): return self
    def as_depth_frame(self):
        return depth_frame(self._d, self._p, self._n, self._t, _ESCALA[0]) if self.is_depth_frame() else None
    def keep(self): pass
    def __bool__(self): return True
    def __repr__(self): return f"<pyrealsense2.frame {self._p.stream_name()} #{self._n}>"


video_frame = frame


class depth_frame(frame):
    def __init__(self, datos, perfil, n, t_ms, escala):
        super().__init__(datos, perfil, n, t_ms)
        self._escala = escala

    def get_distance(self, x, y):
        return float(self._d[int(y), int(x)]) * self._escala

    def get_units(self):
        return self._escala

    def as_depth_frame(self):
        return self


_ESCALA = [0.001]


class composite_frame(frame):
    def __init__(self, lista, n, t_ms):
        self._l, self._n, self._t = lista, n, t_ms

    def is_frameset(self): return True
    def as_frameset(self): return self
    def size(self): return len(self._l)
    def __len__(self): return len(self._l)
    def __iter__(self): return iter(self._l)
    def __getitem__(self, i): return self._l[i]
    def __bool__(self): return len(self._l) > 0

    def first_or_default(self, s, f=None):
        for fr in self._l:
            if fr.get_profile().stream_type() == s:
                return fr
        return None

    def first(self, s, f=None):
        fr = self.first_or_default(s)
        if fr is None:
            raise error("Frame of requested stream type was not found!")
        return fr

    def get_color_frame(self): return self.first_or_default(stream.color)
    def get_depth_frame(self): return self.first_or_default(stream.depth)

    def get_infrared_frame(self, index=0):
        for fr in self._l:
            p = fr.get_profile()
            if p.stream_type() == stream.infrared and (index == 0 or p.stream_index() == index):
                return fr
        return None

    def get_data(self):
        raise error("composite_frame no tiene datos propios")


frameset = composite_frame


# ===================================================================== sensores
class sensor:
    def __init__(self, dispositivo, nombre):
        self._dev, self._nombre = dispositivo, nombre

    def get_info(self, info):
        if info == camera_info.name:
            return self._nombre
        return self._dev.get_info(info)

    def supports(self, o):
        return o in (option.emitter_enabled, option.laser_power, option.depth_units,
                     option.enable_auto_exposure, option.exposure, option.visual_preset)

    def get_option(self, o):
        return float(self._dev._opciones.get(o, 0.0))

    def set_option(self, o, v):
        if o == option.emitter_enabled:
            self._dev._pedir_emisor(bool(v))
        elif o == option.laser_power:
            self._dev._pedir_emisor(v > 0)
        self._dev._opciones[o] = float(v)

    def get_option_range(self, o):
        class _R:
            min, max, step, default = 0.0, 1.0, 1.0, 1.0
        return _R()

    def is_depth_sensor(self): return self._nombre == "Stereo Module"
    def as_depth_sensor(self): return self


class depth_sensor(sensor):
    def get_depth_scale(self):
        return _ESCALA[0]


class device:
    def __init__(self):
        self._lector = None
        self._opciones = {option.emitter_enabled: 1.0, option.laser_power: 150.0,
                          option.depth_units: _ESCALA[0], option.enable_auto_exposure: 1.0}
        self._sensores = [depth_sensor(self, "Stereo Module"), sensor(self, "RGB Camera")]

    def _info(self):
        try:
            l = camara_shm.Lector(NOMBRE_SHM)
            i = l.info
            l.cerrar()
            return i
        except FileNotFoundError:
            return {}

    def get_info(self, info):
        i = self._info()
        return {camera_info.name: i.get("nombre", "Intel RealSense D435I"),
                camera_info.serial_number: i.get("serie", "SIM"),
                camera_info.firmware_version: "5.16.0.1",
                camera_info.usb_type_descriptor: "3.2",
                camera_info.product_line: "D400",
                camera_info.product_id: "0B3A"}.get(info, "")

    def supports(self, info): return True
    def query_sensors(self): return list(self._sensores)
    @property
    def sensors(self): return list(self._sensores)
    def first_depth_sensor(self): return self._sensores[0]
    def first_color_sensor(self): return self._sensores[1]

    def _pedir_emisor(self, on):
        l = self._lector or camara_shm.Lector(NOMBRE_SHM)
        l.pedir_emisor(on)
        if l is not self._lector:
            l.cerrar()

    def hardware_reset(self):
        # en simulacion no hay nada bloqueado: solo se imita la espera
        time.sleep(0.5)

    def __repr__(self):
        return f"<pyrealsense2.device: {self.get_info(camera_info.name)} (S/N: {self.get_info(camera_info.serial_number)})>"


class context:
    def query_devices(self):
        return [device()] if os.path.exists("/dev/shm/" + NOMBRE_SHM) else []

    @property
    def devices(self):
        return self.query_devices()


# ====================================================================== config
_POR_DEFECTO = [(stream.depth, 0, format.z16), (stream.color, 0, format.rgb8)]


class config:
    def __init__(self):
        self._pedidos = []

    def enable_stream(self, s, *args, **kw):
        ints = [a for a in args if isinstance(a, (int, float)) and not isinstance(a, _Enum)]
        fmt = next((a for a in args if isinstance(a, _Enum) and a._tipo == "format"), kw.get("format"))
        idx, W, H, fps = -1, 0, 0, 0
        ints = [int(a) for a in ints]
        if fmt is not None:
            if len(ints) == 1: fps, = ints
            elif len(ints) == 2: idx, fps = ints
            elif len(ints) == 3: W, H, fps = ints
            elif len(ints) == 4: idx, W, H, fps = ints
        else:
            if len(ints) == 1: idx, = ints
            elif len(ints) == 2: W, H = ints
            elif len(ints) == 3: idx, W, H = ints
        idx = kw.get("stream_index", idx)
        W, H, fps = kw.get("width", W), kw.get("height", H), kw.get("framerate", fps)
        if s == stream.infrared and idx in (-1, 0):
            idx = 1
        if s in (stream.accel, stream.gyro):
            raise error("pyrealsense2 simulado: los flujos accel/gyro de la D435i no estan "
                        "simulados; usar la IMU del robot (rt/lowstate)")
        if fmt is None or fmt == format.any:
            fmt = {stream.color: format.rgb8, stream.depth: format.z16}.get(s, format.y8)
        self._pedidos.append((s, max(idx, 0), fmt, W, H, fps))

    def enable_all_streams(self):
        for s, i, f in ((stream.color, 0, format.bgr8), (stream.depth, 0, format.z16),
                        (stream.infrared, 1, format.y8), (stream.infrared, 2, format.y8)):
            self._pedidos.append((s, i, f, 0, 0, 0))

    def disable_stream(self, s, index=-1):
        self._pedidos = [p for p in self._pedidos if not (p[0] == s and (index < 0 or p[1] == index))]

    def disable_all_streams(self):
        self._pedidos = []

    def enable_device(self, serial): pass
    def enable_device_from_file(self, *a, **k):
        raise error("pyrealsense2 simulado: no reproduce ficheros .bag")
    def enable_record_to_file(self, *a, **k):
        raise error("pyrealsense2 simulado: no graba ficheros .bag")

    def can_resolve(self, p): return True


class pipeline_profile:
    def __init__(self, dev, perfiles):
        self._dev, self._perfiles = dev, perfiles

    def get_device(self): return self._dev
    def get_streams(self): return list(self._perfiles)

    def get_stream(self, s, index=-1):
        for p in self._perfiles:
            if p.stream_type() == s and (index < 0 or p.stream_index() == index):
                return p
        raise error("Profile does not contain the requested stream")


# ===================================================================== pipeline
class pipeline:
    def __init__(self, ctx=None):
        self._lector = None
        self._perfil = None
        self._ultimo = None
        self._bloqueo = None
        self._cada = 1

    def start(self, cfg=None, *a):
        if self._lector is not None:
            raise error("start() cannot be called before stop()")
        if not os.path.exists("/dev/shm/" + NOMBRE_SHM):
            raise error("No device connected  (pyrealsense2 simulado: ¿esta corriendo puente_sim.py?)")
        # una sola apertura a la vez, como la camara real
        self._bloqueo = open(f"/tmp/{NOMBRE_SHM}.lock", "w")
        try:
            fcntl.flock(self._bloqueo, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self._bloqueo.close()
            self._bloqueo = None
            raise error("xioctl(VIDIOC_S_FMT) failed, errno=16 Last Error: Device or resource busy")
        l = camara_shm.Lector(NOMBRE_SHM)
        info = l.info
        W, H = info["ancho"], info["alto"]
        _ESCALA[0] = float(info["escala_profundidad"])
        pedidos = (cfg._pedidos if cfg is not None and cfg._pedidos else
                   [(s, i, f, 0, 0, 0) for s, i, f in _POR_DEFECTO])
        perfiles = []
        mascara = 0
        fps_max = info["fps"]
        fps_pedido = fps_max
        for s, i, f, w, h, fps in pedidos:
            if (w and w != W) or (h and h != H):
                l.cerrar()
                self._soltar()
                raise error(f"Couldn't resolve requests (simulado: solo {W}x{H})")
            if fps:
                if fps > fps_max:
                    l.cerrar(); self._soltar()
                    raise error("Couldn't resolve requests")
                fps_pedido = min(fps_pedido, fps)
            if s == stream.color:
                intr = _intr(info["color"], W, H, distortion.inverse_brown_conrady)
                pos_x = -info["offset_color_y"]
                mascara |= camara_shm.FLUJO_COLOR
            elif s == stream.depth:
                intr = _intr(info["ir"], W, H, distortion.brown_conrady)
                pos_x = 0.0
                mascara |= camara_shm.FLUJO_DEPTH
            elif s == stream.infrared:
                intr = _intr(info["ir"], W, H, distortion.brown_conrady)
                pos_x = 0.0 if i == 1 else info["base_estereo"]
                mascara |= camara_shm.FLUJO_IR1 if i == 1 else camara_shm.FLUJO_IR2
            else:
                l.cerrar(); self._soltar()
                raise error(f"pyrealsense2 simulado: flujo {s} no disponible")
            perfiles.append(stream_profile(s, i, f, fps or fps_max, W, H, intr, pos_x))
        l.pedir_flujos(mascara)
        self._cada = max(1, int(round(fps_max / fps_pedido)))
        dev = device()
        dev._lector = l
        self._lector = l
        self._perfil = pipeline_profile(dev, perfiles)
        self._ultimo = None
        return self._perfil

    def _soltar(self):
        if self._bloqueo is not None:
            try:
                fcntl.flock(self._bloqueo, fcntl.LOCK_UN)
                self._bloqueo.close()
            except Exception:
                pass
            self._bloqueo = None

    def stop(self):
        if self._lector is None:
            raise error("stop() cannot be called before start()")
        self._lector.pedir_flujos(0)
        self._lector.cerrar()
        self._lector = None
        self._soltar()

    def get_active_profile(self):
        return self._perfil

    def _componer(self, cab, datos):
        color, depth, ir1, ir2 = datos
        n, t = cab["n"], cab["t_ms"]
        lista = []
        for p in self._perfil.get_streams():
            s, f = p.stream_type(), p.format()
            if s == stream.color:
                d = color[:, :, ::-1].copy() if f in (format.bgr8, format.bgra8) else color
                if f in (format.rgba8, format.bgra8):
                    d = np.dstack([d, np.full(d.shape[:2], 255, np.uint8)])
                lista.append(frame(d, p, n, t))
            elif s == stream.depth:
                lista.append(depth_frame(depth, p, n, t, _ESCALA[0]))
            else:
                lista.append(frame(ir1 if p.stream_index() == 1 else ir2, p, n, t))
        return composite_frame(lista, n, t)

    def _siguiente(self, timeout_s):
        while True:
            cab, datos = self._lector.leer(self._ultimo, timeout_s)
            if cab is None:
                return None
            self._ultimo = cab["n"]
            if cab["n"] % self._cada == 0:
                return self._componer(cab, datos)

    def wait_for_frames(self, timeout_ms=5000):
        if self._lector is None:
            raise error("wait_for_frames cannot be called before start()")
        fs = self._siguiente(timeout_ms / 1000.0)
        if fs is None:
            raise error(f"Frame didn't arrive within {int(timeout_ms)}")
        return fs

    def try_wait_for_frames(self, timeout_ms=5000):
        try:
            return True, self.wait_for_frames(timeout_ms)
        except error:
            return False, composite_frame([], 0, 0.0)

    def poll_for_frames(self):
        c = self._lector.cabecera()
        if c["n"] == self._ultimo or c["seq"] % 2:
            return composite_frame([], 0, 0.0)
        fs = self._siguiente(0.05)
        return fs if fs is not None else composite_frame([], 0, 0.0)

    def __del__(self):
        self._soltar()


def _intr(d, W, H, modelo):
    i = intrinsics()
    i.width, i.height = W, H
    i.fx, i.fy, i.ppx, i.ppy = float(d["fx"]), float(d["fy"]), float(d["cx"]), float(d["cy"])
    i.model = modelo
    i.coeffs = [0.0] * 5
    return i


# ===================================================================== proceso
class align:
    """Reproyecta profundidad <-> color usando intrinsecos y extrinsecos (sin distorsion)."""

    def __init__(self, align_to):
        self._a = align_to

    def process(self, fs):
        d, c = fs.get_depth_frame(), fs.get_color_frame()
        if d is None or c is None:
            return fs
        pd, pc = d.get_profile(), c.get_profile()
        Kd, Kc = pd.get_intrinsics(), pc.get_intrinsics()
        tx = pd.get_extrinsics_to(pc).translation[0]
        z = d.get_data().astype(np.float32) * d.get_units()
        H, W = z.shape
        if self._a == stream.color:
            v, u = np.nonzero(z > 0)
            zz = z[v, u]
            # como librealsense: cada pixel de profundidad pinta el rectangulo de color
            # que cubren sus dos esquinas (si no, al subir de 379 a 604 px quedan huecos)
            def a_color(du, dv):
                x = (u + du - Kd.ppx) / Kd.fx * zz + tx
                y = (v + dv - Kd.ppy) / Kd.fy * zz
                return (np.floor(x / zz * Kc.fx + Kc.ppx + 0.5).astype(int),
                        np.floor(y / zz * Kc.fy + Kc.ppy + 0.5).astype(int))
            u0, v0 = a_color(-0.5, -0.5)
            u1, v1 = a_color(0.5, 0.5)
            zq = np.round(zz / d.get_units()).astype(np.uint16)
            us, vs, zs = [], [], []
            for du in range(3):
                for dv in range(3):
                    uc, vc = u0 + du, v0 + dv
                    k = (uc <= u1) & (vc <= v1) & (uc >= 0) & (uc < W) & (vc >= 0) & (vc < H)
                    us.append(uc[k]); vs.append(vc[k]); zs.append(zq[k])
            us, vs, zs = np.concatenate(us), np.concatenate(vs), np.concatenate(zs)
            buf = np.full(H * W, 65535, np.uint16)
            np.minimum.at(buf, vs * W + us, zs)          # z-buffer: gana el mas cercano
            buf[buf == 65535] = 0
            out = buf.reshape(H, W)
            nuevo_d = depth_frame(out, stream_profile(stream.depth, 0, format.z16, pd.fps(), W, H,
                                                      Kc, pc._pos_x), d.get_frame_number(), d.get_timestamp(),
                                  d.get_units())
            return composite_frame([nuevo_d if f is d else f for f in fs], fs.get_frame_number(),
                                   fs.get_timestamp())
        # color alineado a profundidad
        vv, uu = np.mgrid[0:H, 0:W]
        zz = np.where(z > 0, z, np.nan)
        x = (uu - Kd.ppx) / Kd.fx * zz + tx
        y = (vv - Kd.ppy) / Kd.fy * zz
        uc = np.round(x / zz * Kc.fx + Kc.ppx)
        vc = np.round(y / zz * Kc.fy + Kc.ppy)
        k = np.isfinite(uc) & (uc >= 0) & (uc < W) & (vc >= 0) & (vc < H)
        img = c.get_data()
        out = np.zeros_like(img)
        out[k] = img[vc[k].astype(int), uc[k].astype(int)]
        nuevo_c = frame(out, stream_profile(stream.color, 0, pc.format(), pc.fps(), W, H, Kd, pd._pos_x),
                        c.get_frame_number(), c.get_timestamp())
        return composite_frame([nuevo_c if f is c else f for f in fs], fs.get_frame_number(),
                               fs.get_timestamp())


class colorizer:
    def colorize(self, f):
        import cv2
        d = f.get_data()
        img = cv2.applyColorMap(cv2.convertScaleAbs(d, alpha=0.03), cv2.COLORMAP_JET)
        p = f.get_profile()
        return frame(img[:, :, ::-1].copy(), stream_profile(stream.depth, 0, format.rgb8, p.fps(),
                                                           p.width(), p.height(), p.get_intrinsics(),
                                                           p._pos_x), f.get_frame_number(), f.get_timestamp())

    process = colorize


class _filtro:
    def __init__(self, *a, **k): pass
    def process(self, f): return f
    def set_option(self, *a): pass
    def get_option(self, *a): return 0.0


class decimation_filter(_filtro): pass
class spatial_filter(_filtro): pass
class temporal_filter(_filtro): pass
class hole_filling_filter(_filtro): pass
class disparity_transform(_filtro): pass


class threshold_filter(_filtro):
    def __init__(self, min_dist=0.15, max_dist=4.0):
        self._min, self._max = min_dist, max_dist

    def set_option(self, o, v):
        if o.name == "min_distance": self._min = v
        if o.name == "max_distance": self._max = v

    def process(self, f):
        if not f.is_depth_frame():
            return f
        z = f.get_data().astype(np.float32) * f.get_units()
        out = f.get_data().copy()
        out[(z < self._min) | (z > self._max)] = 0
        return depth_frame(out, f.get_profile(), f.get_frame_number(), f.get_timestamp(), f.get_units())
