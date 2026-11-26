"""Construye la escena MuJoCo del reto a partir del modelo de Unitree, sin tocarlo.

Se carga unitree_mujoco/unitree_robots/h1_2/scene.xml con MjSpec y se le anade:
  * suelo claro y mate con juntas de baldosa (distractor);
  * la cinta de las cuatro pistas, cada una en su zona del suelo;
  * la zona de sombra del nivel 3: un tablero a 2.5 m (solo decorado, grupo 2) y debajo
    una penumbra translucida en el grupo 3, que solo pintan las camaras de COLOR: el
    infrarrojo lleva su propia luz (el emisor) y no ve la sombra, como en el robot;
  * la D435i en torso_link con tres camaras: color, IR1 (= origen de profundidad) e IR2.
"""

import math
import os

import mujoco
import numpy as np

from pista import NIVELES, Pista

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)


def _quat_yaw(yaw):
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


def _quat_pitch(p):
    return [math.cos(p / 2), 0.0, math.sin(p / 2), 0.0]


# Ejes de una camara MuJoCo (mira por -z, y arriba en la imagen) expresados en un
# enlace con convencion ROS (x delante, y izquierda, z arriba).
_R_OPT = np.array([[0.0, 0.0, -1.0],
                   [-1.0, 0.0, 0.0],
                   [0.0, 1.0, 0.0]])
Q_OPT = np.zeros(4)
mujoco.mju_mat2Quat(Q_OPT, _R_OPT.flatten())


def _anadir_camara(cuerpo, nombre, pos, intr, ancho, alto):
    cam = cuerpo.add_camera()
    cam.name = nombre
    cam.pos = pos
    cam.quat = Q_OPT.tolist()
    cam.resolution = [ancho, alto]
    cam.sensor_size = [ancho * 3e-6, alto * 3e-6]
    cam.focal_pixel = [intr["fx"], intr["fy"]]
    # MuJoCo mide el punto principal desde el centro de la imagen, con x hacia la
    # izquierda e y hacia arriba (comprobado proyectando la cinta: error < 1 px)
    cam.principal_pixel = [ancho / 2.0 - intr["cx"], alto / 2.0 - intr["cy"]]
    return cam


def construir(cfg):
    clave = "modelo_rl" if cfg.get("tipo_marcha", "rl") == "rl" else "modelo_cinematica"
    ruta = os.path.join(RAIZ, cfg["robot"][clave])
    spec = mujoco.MjSpec.from_file(os.path.normpath(ruta))
    esc = cfg["escena"]
    cam_cfg = cfg["camara"]

    # ---------------------------------------------------------------- aspecto
    spec.modelname = "h1_2_seguidor_linea"
    for luz in list(spec.lights):
        spec.delete(luz)
    spec.visual.rgba.haze = [0.85, 0.87, 0.9, 1]
    spec.visual.quality.shadowsize = 1024
    spec.visual.headlight.ambient = [0.0, 0.0, 0.0]
    spec.visual.headlight.diffuse = [0.0, 0.0, 0.0]
    spec.visual.headlight.specular = [0.0, 0.0, 0.0]
    spec.visual.map.znear = 0.005
    spec.visual.map.zfar = 30.0
    spec.stat.center = [2.0, 0.0, 1.0]
    spec.stat.extent = 6.0

    for t in spec.textures:
        if t.name == "groundplane":
            t.builtin = mujoco.mjtBuiltin.mjBUILTIN_CHECKER
            t.mark = mujoco.mjtMark.mjMARK_EDGE
            t.rgb1 = esc["suelo_rgb"]
            t.rgb2 = esc["suelo_rgb"]
            t.markrgb = esc["juntas_rgb"]
            t.width = 300
            t.height = 300
        elif t.type == mujoco.mjtTexture.mjTEXTURE_SKYBOX:
            t.rgb1 = [0.75, 0.78, 0.82]
            t.rgb2 = [0.75, 0.78, 0.82]
    for m in spec.materials:
        if m.name == "groundplane":
            m.reflectance = 0.0
            m.specular = 0.05
            m.shininess = 0.0
            m.texuniform = True
            rep = 1.0 / (2.0 * esc["baldosa_m"])   # el checker trae 2x2 baldosas
            m.texrepeat = [rep, rep]

    mat = spec.add_material()
    mat.name = "cinta"
    mat.rgba = list(esc["cinta_rgb"]) + [1.0]
    mat.specular = 0.0
    mat.shininess = 0.0
    mat.reflectance = 0.0

    # Laboratorio: moqueta moteada y la cinta del laboratorio (negra desde el 05/10/2026; antes
    # blanca). Colores en config_sim.yaml > laboratorio, con el contraste IR medido.
    lab = cfg.get("laboratorio", {})
    mat = spec.add_material()
    mat.name = "cinta_clara"
    mat.rgba = list(lab.get("cinta_rgb", [0.52, 0.52, 0.50])) + [1.0]
    mat.specular = 0.15
    mat.shininess = 0.2
    mat.reflectance = 0.0
    tex = spec.add_texture()
    tex.name = "moqueta"
    tex.type = mujoco.mjtTexture.mjTEXTURE_2D
    tex.builtin = mujoco.mjtBuiltin.mjBUILTIN_FLAT
    tex.mark = mujoco.mjtMark.mjMARK_RANDOM
    tex.random = 0.35
    tex.rgb1 = lab.get("moqueta_rgb", [0.34, 0.34, 0.35])
    tex.rgb2 = tex.rgb1
    tex.markrgb = lab.get("moqueta_motas_rgb", [0.26, 0.26, 0.27])
    tex.width = tex.height = 512
    mat = spec.add_material()
    mat.name = "moqueta"
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "moqueta"
    mat.texuniform = True
    mat.texrepeat = [1.0, 1.0]
    mat.specular = 0.0
    mat.reflectance = 0.0
    mat = spec.add_material()
    mat.name = "pintura_x"
    mat.rgba = [0.45, 0.45, 0.44, 1.0]
    mat.specular = 0.0
    mat = spec.add_material()
    mat.name = "mueble"
    mat.rgba = [0.55, 0.50, 0.45, 1.0]

    mat_tab = spec.add_material()
    mat_tab.name = "tablero"
    mat_tab.rgba = [0.45, 0.35, 0.25, 1.0]

    # ---------------------------------------------------------------- luces
    # Luz cenital uniforme + ambiente (como los fluorescentes de un laboratorio).
    total = 0.95
    frac = float(esc["luz_sombra"])
    sol = spec.worldbody.add_light()
    sol.name = "sol"
    sol.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
    sol.pos = [0, 0, 10]
    sol.dir = [0.0, 0.0, -1.0]
    sol.castshadow = False   # el shadow-mapping cuesta ~80 ms/fotograma en la GPU integrada
    sol.diffuse = [total * 0.72] * 3
    sol.ambient = [total * 0.28] * 3
    sol.specular = [0.05] * 3

    # ---------------------------------------------------------------- pistas
    pistas = {}
    for n in NIVELES:
        p = Pista(n)
        pistas[n] = p
        lab_n = p.estilo == "laboratorio"
        dz = 0.0006 if lab_n else 0.0          # la cinta va encima de la moqueta
        for i, (cx, cy, yaw, L, W) in enumerate(p.trozos_cinta()):
            g = spec.worldbody.add_geom()
            g.name = f"cinta_n{n}_{i}"
            g.type = mujoco.mjtGeom.mjGEOM_BOX
            g.size = [L / 2, W / 2, 0.0005]
            g.pos = [cx, cy, 0.0006 + dz]
            g.quat = _quat_yaw(yaw)
            g.material = "cinta_clara" if lab_n else "cinta"
            g.contype = 0
            g.conaffinity = 0
        if lab_n:
            dec = p.decorado_laboratorio()
            cx, cy, hx, hy = dec["moqueta"]
            g = spec.worldbody.add_geom()
            g.name = f"moqueta_n{n}"
            g.type = mujoco.mjtGeom.mjGEOM_BOX
            g.size = [hx, hy, 0.0002]
            g.pos = [cx, cy, 0.0002]
            g.material = "moqueta"
            g.contype = 0
            g.conaffinity = 0
            for i, (cx, cy, yaw, L, W) in enumerate(dec["x_pintada"]):
                g = spec.worldbody.add_geom()
                g.name = f"x_pintada_n{n}_{i}"
                g.type = mujoco.mjtGeom.mjGEOM_BOX
                g.size = [L / 2, W / 2, 0.0003]
                g.pos = [cx, cy, 0.0006 + 0.0001 * i]
                g.quat = _quat_yaw(yaw)
                g.material = "pintura_x"
                g.contype = 0
                g.conaffinity = 0
            for i, (cx, cy, rx, ry, brillo) in enumerate(dec["reflejos"]):
                # reflejo de un foco: mancha difusa (10 elipses translucidas superpuestas: el
                # brillo sube suave hacia el centro, sin bordes marcados)
                capas = 14
                for k in range(capas):
                    f = 1.0 - 0.065 * k
                    g = spec.worldbody.add_geom()
                    g.name = f"reflejo_n{n}_{i}_{k}"
                    g.type = mujoco.mjtGeom.mjGEOM_ELLIPSOID
                    g.size = [rx * f, ry * f, 0.0002]
                    g.pos = [cx, cy, 0.0005 + 0.00003 * k]
                    g.rgba = [1.0, 1.0, 0.97, 0.035 * brillo]
                    g.contype = 0
                    g.conaffinity = 0
            for i, (cx, cy, cz, sx, sy, sz) in enumerate(dec["muebles"]):
                g = spec.worldbody.add_geom()
                g.name = f"mueble_n{n}_{i}"
                g.type = mujoco.mjtGeom.mjGEOM_BOX
                g.size = [sx, sy, sz]
                g.pos = [cx, cy, cz]
                g.material = "mueble"
        for i, (cx, cy, yaw, L, W) in enumerate(p.cajas_sombra()):
            g = spec.worldbody.add_geom()
            g.name = f"tablero_sombra_n{n}_{i}"
            g.type = mujoco.mjtGeom.mjGEOM_BOX
            g.size = [L / 2, W / 2, 0.01]
            g.pos = [cx, cy, 2.5]
            g.quat = _quat_yaw(yaw)
            g.material = "tablero"
            g.contype = 0
            g.conaffinity = 0
            g.group = 2
            # penumbra: anillos de planos negros translucidos (cada uno algo mayor que
            # el anterior) para que la luz baje suave hasta "luz_sombra" en 25 cm. Solo
            # los pintan las camaras de color (grupo 3): el IR lleva su propia luz.
            capas = 20
            # MuJoCo pinta cada plano translucido dos veces (medido: 0.4 -> 0.16), de ahi el 2
            a_cap = 1.0 - frac ** (1.0 / (2 * capas))
            for k in range(capas):
                b = 0.0125 * (capas - 1 - k)
                sg = spec.worldbody.add_geom()
                sg.name = f"sombra_n{n}_{i}_{k}"
                sg.type = mujoco.mjtGeom.mjGEOM_PLANE
                sg.size = [L / 2 - 0.25 + b, W / 2 - 0.5 + b, 0.01]
                sg.pos = [cx, cy, 0.0015 + 0.0002 * k]
                sg.quat = _quat_yaw(yaw)
                sg.rgba = [0.0, 0.0, 0.0, a_cap]
                sg.contype = 0
                sg.conaffinity = 0
                sg.group = 3
            # cuatro postes para que se entienda en el visor
            for j, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
                c, s_ = math.cos(yaw), math.sin(yaw)
                lx, ly = sx * (L / 2 - 0.03), sy * (W / 2 - 0.03)
                pg = spec.worldbody.add_geom()
                pg.name = f"poste_n{n}_{i}_{j}"
                pg.type = mujoco.mjtGeom.mjGEOM_CYLINDER
                pg.size = [0.02, 1.25, 0]
                pg.pos = [cx + c * lx - s_ * ly, cy + s_ * lx + c * ly, 1.25]
                pg.rgba = [0.3, 0.3, 0.3, 1]
                pg.group = 2
                pg.contype = 0
                pg.conaffinity = 0

    # ---------------------------------------------------------------- D435i
    torso = spec.body("torso_link")
    d435 = torso.add_body()
    d435.name = "d435i_link"
    d435.pos = cam_cfg["pos"]
    # R = Rz(yaw) Ry(pitch) Rx(roll) en el marco de torso_link
    q = np.zeros(4)
    mujoco.mju_euler2Quat(q, np.array([cam_cfg.get("yaw_rad", 0.0), cam_cfg["pitch_rad"],
                                       cam_cfg.get("roll_rad", 0.0)]), "zyx")
    d435.quat = q.tolist()
    caja = d435.add_geom()
    caja.name = "d435i_carcasa"
    caja.type = mujoco.mjtGeom.mjGEOM_BOX
    caja.size = [0.0125, 0.045, 0.0125]
    caja.pos = [-0.013, -0.0175, 0]
    caja.rgba = [0.15, 0.15, 0.17, 1]
    caja.contype = 0
    caja.conaffinity = 0
    caja.group = 2     # no sale en las camaras (solo se pintan los grupos 0 y 1)
    W, H = cam_cfg["ancho"], cam_cfg["alto"]
    _anadir_camara(d435, "d435i_color", [0, cam_cfg["offset_color_y"], 0], cam_cfg["color"], W, H)
    _anadir_camara(d435, "d435i_ir1", [0, 0, 0], cam_cfg["ir"], W, H)
    _anadir_camara(d435, "d435i_ir2", [0, -cam_cfg["base_estereo"], 0], cam_cfg["ir"], W, H)

    # camara de seguimiento para el visor
    seg = spec.worldbody.add_camera()
    seg.name = "seguimiento"
    seg.mode = mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM
    seg.pos = [-3.0, -2.0, 2.5]
    seg.quat = [0.82, 0.35, -0.2, -0.4]

    # IMU fisica en el sitio "imu" del torso (la usa la marcha con fisica)
    for tipo, nombre in ((mujoco.mjtSensor.mjSENS_ACCELEROMETER, "sim_acc"),
                         (mujoco.mjtSensor.mjSENS_GYRO, "sim_gyro")):
        sn = spec.add_sensor()
        sn.name = nombre
        sn.type = tipo
        sn.objtype = mujoco.mjtObj.mjOBJ_SITE
        sn.objname = "imu"

    model = spec.compile()
    return model, pistas


if __name__ == "__main__":
    import yaml
    with open(os.path.join(RAIZ, "config_sim.yaml")) as f:
        cfg = yaml.safe_load(f)
    m, _ = construir(cfg)
    print(f"ngeom={m.ngeom} nbody={m.nbody} ncam={m.ncam} nu={m.nu}")
    for i in range(m.ncam):
        print(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_CAMERA, i),
              "fovy", round(float(m.cam_fovy[i]), 2), "intr", m.cam_intrinsic[i].round(5))
