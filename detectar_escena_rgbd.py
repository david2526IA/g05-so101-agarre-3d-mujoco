"""Localiza todas las cajas RGB-D visibles y selecciona por clase solicitada."""
import json

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import label
from scipy.spatial import ConvexHull

from detectar_rgbd import Observacion
from probar_pinza_so101 import PIEZAS


def estimar(puntos):
    altura = float(np.quantile(puntos[:, 2], .90))
    techo = puntos[np.abs(puntos[:, 2] - altura) <= .002, :2]
    if len(techo) < 100 or not .03 <= altura <= .19:
        return None
    contorno = techo[ConvexHull(techo).vertices]
    segmentos = np.roll(contorno, -1, axis=0) - contorno
    direcciones = segmentos / np.linalg.norm(segmentos, axis=1)[:, None]
    ejes = np.stack((direcciones, np.c_[-direcciones[:, 1], direcciones[:, 0]]), axis=1)
    proyecciones = contorno @ np.swapaxes(ejes, -1, -2)
    inferior, superior = proyecciones.min(axis=1), proyecciones.max(axis=1)
    lados = superior - inferior
    indice = np.argmin(lados.prod(axis=1))
    a, b = inferior[indice], superior[indice]
    base = ejes[indice]
    centro = ((a + b)/2) @ base
    eje = base[np.argmin(lados[indice])]
    giro = float((np.arctan2(eje[1], eje[0]) + np.pi/2) % np.pi - np.pi/2)
    ancho, fondo = sorted(lados[indice])
    medida = np.array([ancho, fondo, altura])
    errores = {nombre: float(np.linalg.norm(medida - [*sorted(tam[:2]), tam[2]]))
               for nombre, tam in PIEZAS.items()}
    pieza = min(errores, key=errores.get)
    if errores[pieza] > .025:
        return None
    esquinas = np.array([[a[0], a[1]], [b[0], a[1]], [b[0], b[1]], [a[0], b[1]]]) @ base
    return pieza, centro, giro, altura, ancho, esquinas


def detectar_escena(modelo, datos, destino, objetivo, *, perfil="nominal"):
    camara = modelo.camera("rgbd")
    with mj.Renderer(modelo, height=420, width=640) as render:
        render.update_scene(datos, camera="rgbd")
        rgb = render.render().copy()
        render.enable_depth_rendering()
        profundidad = render.render().copy()
    alto, ancho = profundidad.shape
    if perfil == "luz":
        rgb = np.clip(rgb * np.array([.66, .69, .74]), 0, 255).astype(np.uint8)
    elif perfil == "ruido":
        semilla = {"bandeja": 101, "carcasa": 102, "bloque": 103}[objetivo]
        profundidad += np.random.default_rng(semilla).normal(0., .001, profundidad.shape)
    elif perfil == "oclusion":
        # Obstrucción opaca simulada en el centro del campo de la cámara.
        area = np.s_[alto//4:3*alto//4, ancho//4:3*ancho//4]
        rgb[area] = 45
        profundidad[area] = .36
    f = alto / (2 * np.tan(np.deg2rad(camara.fovy[0]) / 2))
    origen, rotacion = datos.cam_xpos[camara.id], datos.cam_xmat[camara.id].reshape(3, 3)
    rojo, verde, azul = np.moveaxis(rgb.astype(float), -1, 0)
    componentes, cantidad = label((rojo > 45) & (rojo > 1.24*verde) & (verde > 1.6*azul))
    tamaños = np.bincount(componentes.ravel())
    imagen = Image.fromarray(rgb)
    dibujo = ImageDraw.Draw(imagen)
    fuente = ImageFont.truetype("DejaVuSans.ttf", 20)
    detecciones = []
    candidatos = []

    for indice in range(1, cantidad + 1):
        if tamaños[indice] < 100:
            continue
        v, u = np.where(componentes == indice)
        z = profundidad[v, u]
        rayos = np.c_[(u+.5-ancho/2)/f, -(v+.5-alto/2)/f, -np.ones(len(z))]
        resultado = estimar((rayos * z[:, None]) @ rotacion.T + origen)
        if resultado is None:
            continue
        pieza, centro, giro, altura, abertura, esquinas = resultado

        def pixel(xy):
            local = (np.array([*xy, altura]) - origen) @ rotacion
            return ancho/2 + f*local[0]/-local[2], alto/2 - f*local[1]/-local[2]

        vertices = [pixel(p) for p in esquinas]
        color = "#18ecff" if pieza == objetivo else "#8dff97"
        dibujo.line([*vertices, vertices[0]], fill=color, width=3)
        dibujo.text(pixel(centro), pieza, font=fuente, fill="white", stroke_width=2,
                    stroke_fill="black", anchor="mm")
        direccion = np.array([np.cos(giro), np.sin(giro)])
        dibujo.line([pixel(centro - direccion * abertura/2), pixel(centro + direccion * abertura/2)],
                    fill=color, width=3)
        detecciones.append({"pieza": pieza, "xy_m": centro.tolist(),
                            "giro_deg": np.rad2deg(giro), "altura_m": altura, "ancho_m": abertura})
        if pieza == objetivo:
            candidatos.append((centro, giro, altura, abertura))

    (destino / "deteccion.json").write_text(json.dumps(detecciones, indent=2) + "\n")
    escala = np.uint8(np.clip((.72-profundidad)/.16, 0, 1)*255)
    capturas = [("RGB de la escena", Image.fromarray(rgb)),
                ("Profundidad RGB-D", Image.fromarray(escala).convert("RGB")),
                (f"Detecciones · objetivo {objetivo}", imagen)]
    return Observacion(capturas, candidatos[0] if len(candidatos) == 1 else None)
