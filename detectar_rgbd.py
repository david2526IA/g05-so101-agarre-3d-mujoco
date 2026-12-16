"""Segmentación cromática y caja orientada a partir de RGB-D calibrado."""
from dataclasses import dataclass
import json

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import label
from scipy.spatial import ConvexHull

from probar_pinza_so101 import PIEZAS


@dataclass
class Observacion:
    capturas: list
    agarre: tuple | None = None


def detectar(modelo, datos, destino):
    camara = modelo.camera("rgbd")
    with mj.Renderer(modelo, height=420, width=640) as render:
        render.update_scene(datos, camera="rgbd")
        rgb = render.render().copy()
        render.enable_depth_rendering()
        profundidad = render.render().copy()
    rojo, verde, azul = np.moveaxis(rgb.astype(float), -1, 0)
    # La bancada es neutra y las piezas de la escena nominal son naranjas.
    mascara = (rojo > 45) & (rojo > 1.24 * verde) & (verde > 1.6 * azul)
    componentes, cantidad = label(mascara)
    tamaños = np.bincount(componentes.ravel(), minlength=cantidad + 1)
    tamaños[0] = 0
    f = rgb.shape[0] / (2 * np.tan(np.deg2rad(camara.fovy[0]) / 2))
    origen = datos.cam_xpos[camara.id].copy()
    rotacion = datos.cam_xmat[camara.id].reshape(3, 3).copy()
    imagen = Image.fromarray(rgb)
    dibujo = ImageDraw.Draw(imagen)
    escala = np.uint8(np.clip((.72 - profundidad) / .16, 0, 1) * 255)
    capturas = [("Captura RGB", Image.fromarray(rgb)),
                ("Profundidad RGB-D", Image.fromarray(escala).convert("RGB"))]
    if tamaños.max() < 100:
        return Observacion(capturas)

    filas, columnas = np.where(componentes == tamaños.argmax())
    z = profundidad[filas, columnas]
    rayos = np.c_[(columnas + .5 - rgb.shape[1]/2)/f,
                  -(filas + .5 - rgb.shape[0]/2)/f, -np.ones(len(z))]
    puntos = (rayos * z[:, None]) @ rotacion.T + origen
    altura = float(np.quantile(puntos[:, 2], .90))
    techo = puntos[np.abs(puntos[:, 2] - altura) <= .002, :2]
    if len(techo) < 100 or not .03 <= altura <= .19:
        return Observacion(capturas)
    contorno = techo[ConvexHull(techo).vertices]
    # Ajusta el rectángulo de área mínima al contorno de la cara superior.
    diferencias = np.roll(contorno, -1, axis=0) - contorno
    direcciones = diferencias / np.linalg.norm(diferencias, axis=1)[:, None]
    ejes = np.stack((direcciones, np.c_[-direcciones[:, 1], direcciones[:, 0]]), axis=1)
    proyecciones = contorno @ np.swapaxes(ejes, -1, -2)
    limites = (proyecciones.min(axis=1), proyecciones.max(axis=1))
    lados = limites[1] - limites[0]
    mejor = int(np.argmin(lados.prod(axis=1)))
    ejes = ejes[mejor]
    lado = lados[mejor]
    centro = ((limites[0][mejor] + limites[1][mejor]) / 2) @ ejes
    eje = ejes[np.argmin(lado)]
    giro = float((np.arctan2(eje[1], eje[0]) + np.pi/2) % np.pi - np.pi/2)
    ancho, fondo = sorted(lado)
    medida = np.array([ancho, fondo, altura])
    errores = {nombre: float(np.linalg.norm(medida - [*sorted(tam[:2]), tam[2]]))
               for nombre, tam in PIEZAS.items()}
    pieza = min(errores, key=errores.get)
    if errores[pieza] > .025:
        return Observacion(capturas)

    def pixel(xy):
        local = (np.array([*xy, altura]) - origen) @ rotacion
        return (rgb.shape[1]/2 + f*local[0]/-local[2],
                rgb.shape[0]/2 - f*local[1]/-local[2])

    a, b = limites[0][mejor], limites[1][mejor]
    vertices = np.array([[a[0], a[1]], [b[0], a[1]], [b[0], b[1]], [a[0], b[1]]]) @ ejes
    esquinas = [pixel(p) for p in vertices]
    dibujo.line([*esquinas, esquinas[0]], fill="#80ff93", width=3)
    direccion = np.array([np.cos(giro), np.sin(giro)])
    dibujo.line([pixel(centro - direccion * ancho/2), pixel(centro + direccion * ancho/2)],
                fill="#19e4ff", width=4)
    dibujo.text((12, 12), f"{pieza} | {1000*ancho:.1f} mm | {np.rad2deg(giro):+.1f}°",
                fill="white", stroke_width=2, stroke_fill="black")
    capturas.append(("Detección y eje de cierre", imagen))
    destino.mkdir(exist_ok=True, parents=True)
    (destino / "deteccion.json").write_text(json.dumps({
        "pieza_detectada": pieza, "xy_m": centro.tolist(), "giro_deg": np.rad2deg(giro),
        "altura_m": altura, "ancho_m": ancho, "fondo_m": fondo, "pixeles_techo": len(techo),
    }, indent=2) + "\n")
    return Observacion(capturas, (centro, giro, altura, ancho))
