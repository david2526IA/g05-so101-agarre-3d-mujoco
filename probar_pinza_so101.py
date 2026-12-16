"""Simula la pinza paralela de 260 mm acoplada a la muñeca del SO-101."""
from pathlib import Path
import csv
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.optimize import least_squares

from buscar_agarres import PIEZAS
from ensayar_agarres import MODELO

SALIDA = Path(__file__).resolve().parent / "evidencia/pinza-so101"
PASO = .002
CENTRO = np.array([0., 0., -.146])
SEMILLA = np.array([0., -.4, .6, 1.1, 0.])
PADS = {frozenset(("pieza", f"pad_{s}")) for s in (-1, 1)}


def vector(valores):
    return " ".join(map(str, valores))


def construir(dimensiones, xy, altura_base, giro=0., otras=(), panoramica=False):
    xml = ET.parse(MODELO).getroot()
    xml.find("compiler").set("meshdir", str(MODELO.parent / "assets"))
    ET.SubElement(xml, "option", timestep=str(PASO), integrator="implicitfast",
                  cone="elliptic", iterations="100")
    visual = ET.SubElement(xml, "visual")
    ET.SubElement(visual, "global", offwidth="640", offheight="420")
    mundo = xml.find("worldbody")
    mundo.find("body").set("pos", vector((-.145, .01, altura_base)))
    muñeca = mundo.find(".//body[@name='gripper']")
    muñeca.remove(muñeca.find("body[@name='moving_jaw_so101_v1']"))
    actuadores = xml.find("actuator")
    actuadores.remove(actuadores.find("position[@name='gripper']"))
    for indice, geom in enumerate(mundo.findall(".//geom[@class='collision']")):
        geom.set("name", f"brazo_{indice}")
        geom.set("contype", "1")
        geom.set("conaffinity", "1")
        geom.set("rgba", "0 0 0 0")

    ET.SubElement(muñeca, "geom", name="travesano", type="box", pos="0 0 -.091",
                  size=".158 .026 .014", mass=".14", rgba=".16 .27 .42 1")
    ET.SubElement(muñeca, "geom", name="adaptador", type="box", pos="0 0 -.069",
                  size=".016 .016 .023", mass=".022", rgba=".16 .27 .42 1")
    for signo in (-1, 1):
        dedo = ET.SubElement(muñeca, "body", name=f"dedo_{signo}",
                             pos=f"{signo * .139} 0 -.146")
        junta = f"cierre_{signo}"
        ET.SubElement(dedo, "joint", name=junta, type="slide", axis=f"{-signo} 0 0",
                      range="0 .098", damping="8")
        ET.SubElement(dedo, "geom", name=f"pad_{signo}", type="box", size=".009 .024 .040",
                      mass=".055", friction="1.1 .01 .001", rgba=".18 .52 .57 1")
        ET.SubElement(actuadores, "position", joint=junta, kp="5500", kv="45", forcerange="-50 50")

    ET.SubElement(mundo, "geom", name="mesa", type="plane", size=".65 .55 .02",
                  rgba=".33 .37 .40 1")
    ET.SubElement(mundo, "geom", name="pedestal", type="box",
                  pos=vector((-.145, .01, altura_base/2)),
                  size=vector((.045, .045, altura_base/2)), rgba=".25 .28 .33 1")
    ET.SubElement(mundo, "light", pos="0 -.6 1", dir="0 .4 -1")
    ET.SubElement(mundo, "camera", name="general", pos=".54 -.72 .45",
                  xyaxes=".80 .60 0 -.24 .32 .92", fovy="47")
    ET.SubElement(mundo, "camera", name="rgbd", pos=".125 .01 .72", fovy="60" if panoramica else "38")
    if panoramica:
        mundo.find("camera[@name='general']").set("fovy", "60")
    for nombre, tam, centro, yaw in (("pieza", dimensiones, xy, giro), *otras):
        ancho, fondo = sorted(tam[:2])
        cuerpo = ET.SubElement(mundo, "body", name=nombre,
                               pos=vector((*centro, tam[2]/2 + .001)),
                               quat=vector((np.cos(yaw/2), 0, 0, np.sin(yaw/2))))
        ET.SubElement(cuerpo, "freejoint")
        ET.SubElement(cuerpo, "geom", name=nombre, type="box",
                      size=vector((ancho/2, fondo/2, tam[2]/2)),
                      density="350", rgba=".88 .50 .15 1")
    return mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))


def resolver(modelo, datos, punto, inicio, giro=0.):
    eje_cierre = np.array([np.cos(giro), np.sin(giro), 0.])
    def residuo(q):
        datos.qpos[:5] = q
        mj.mj_forward(modelo, datos)
        muñeca = datos.body("gripper")
        rotacion = muñeca.xmat.reshape(3, 3)
        return np.r_[100 * (muñeca.xpos + rotacion @ CENTRO - punto),
                     6 * (rotacion[:, 2] - [0, 0, 1]),
                     6 * (rotacion[:, 0] - eje_cierre)]

    limites = modelo.jnt_range[:5] + [.001, -.001]
    ajuste = least_squares(residuo, inicio, bounds=limites.T, max_nfev=100)
    if np.linalg.norm(ajuste.fun[:3]) > .25 or np.linalg.norm(ajuste.fun[3:]) > .65:
        raise ValueError(f"error de pose {np.linalg.norm(ajuste.fun[:3])*10:.1f} mm")
    return ajuste.x


def ensayo(nombre, dimensiones, xy, altura_base, guardar=False, *, giro=0., salida=SALIDA, salida_x=0., detectar=None, otras=(), seguimiento=None):
    modelo = construir(dimensiones, xy, altura_base, giro, otras, seguimiento is not None)
    datos, ik = mj.MjData(modelo), mj.MjData(modelo)
    pieza_z = dimensiones[2] / 2
    filas, capturas = [], []
    destino = salida / nombre
    if guardar:
        destino.mkdir(exist_ok=True, parents=True)
    render = mj.Renderer(modelo, height=420, width=640) if guardar else None

    def captura(etiqueta):
        if render is not None:
            render.update_scene(datos, camera="general")
            capturas.append((etiqueta, Image.fromarray(render.render())))

    estado = "completado"
    fase = "Inicio"
    try:
        try:
            objetivo_xy, objetivo_giro = xy, giro
            altura, ancho = dimensiones[2], min(dimensiones[:2])
            if detectar is not None:
                fase = "Detección RGB-D"
                datos.qpos[0] = -1.5
                mj.mj_forward(modelo, datos)
                observacion = detectar(modelo, datos, destino)
                capturas.extend(observacion.capturas)
                if observacion.agarre is None:
                    raise RuntimeError("Sin pieza válida")
                objetivo_xy, objetivo_giro, altura, ancho = observacion.agarre
                salida_x = .015 if objetivo_xy[0] < .1125 else 0.
                fase = "Inicio"
            # La altura detectada fija la holgura del travesaño sobre la cara superior.
            mordaza_z = max(.051, altura / 2 + .006, altura - .032)
            cierre = .130 - ancho / 2 + .005
            inicio_z = mordaza_z + .073
            fases = [("Estabilización", inicio_z, 0., .4),
                     ("Descenso", mordaza_z, 0., 1.4),
                     ("Cierre", mordaza_z, cierre, .8),
                     ("Elevación", inicio_z, cierre, 1.4),
                     ("Sostenido", inicio_z, cierre, .6)]
            q = resolver(modelo, ik, (*objetivo_xy, inicio_z), SEMILLA, objetivo_giro)
            datos.qpos[:5] = q
            datos.ctrl[:5] = q
            mj.mj_forward(modelo, datos)
            captura("Inicio · apertura 260 mm")
            # Resolver puntos intermedios controla el avance durante la subida.
            anterior_z = inicio_z
            for fase, z, apertura, segundos in fases:
                segmentos = 8 if z != anterior_z else 1
                for i, nivel in enumerate(np.linspace(anterior_z, z, segmentos + 1)[1:], 1):
                    avance = 0.
                    if fase == "Elevación":
                        avance = salida_x * min(1., 2 * i / segmentos)
                    elif fase == "Sostenido":
                        avance = salida_x
                    anterior = datos.ctrl.copy()
                    q = resolver(modelo, ik, (objetivo_xy[0] + avance, objetivo_xy[1], nivel), q, objetivo_giro)
                    final = np.r_[q, apertura, apertura]
                    pasos = round(segundos / (segmentos * PASO))
                    for paso in range(1, pasos + 1):
                        u = paso / pasos
                        datos.ctrl[:] = anterior + u * u * (3 - 2 * u) * (final - anterior)
                        mj.mj_step(modelo, datos)
                        pares = {frozenset(modelo.geom(g).name for g in (c.geom1, c.geom2))
                                 for c in datos.contact if c.dist <= 0}
                        permitidos = {frozenset(("mesa", "pieza"))}
                        permitidos.update(frozenset(("mesa", n)) for n, *_ in otras)
                        if apertura:
                            permitidos |= PADS
                        indebidos = pares - permitidos
                        subida = 1000 * (datos.body("pieza").xpos[2] - pieza_z)
                        filas.append((fase, datos.time, subida, PADS <= pares,
                                      "|".join(sorted("+".join(sorted(p)) for p in indebidos))))
                        if indebidos:
                            raise RuntimeError(filas[-1][-1])
                anterior_z = z
                captura(f"{fase} · {filas[-1][2]:.1f} mm")
        except (ValueError, RuntimeError) as error:
            tipo = "Percepción" if fase == "Detección RGB-D" else ("IK" if isinstance(error, ValueError) else "Contacto")
            estado = f"{tipo} · {fase} · {error}"
            captura(estado)
    finally:
        if render is not None:
            render.close()

    if seguimiento is not None:
        for nombre_otro, *_ in otras:
            cuerpo_otro = datos.body(nombre_otro)
            matriz = cuerpo_otro.xmat.reshape(3, 3)
            seguimiento[nombre_otro] = (tuple(cuerpo_otro.xpos[:2]),
                                        float(np.arctan2(matriz[1, 0], matriz[0, 0])))
    sostenido = [f for f in filas if f[0] == "Sostenido"]
    minimo = min((f[2] for f in sostenido), default=0.)
    exito = estado == "completado" and len(sostenido) == 300 and minimo >= 50 and all(f[3] for f in sostenido)
    if guardar:
        with (destino / "pasos.csv").open("w") as archivo:
            tabla = csv.writer(archivo)
            tabla.writerow(["fase", "tiempo_s", "subida_mm", "bilateral", "contacto_indebido"])
            tabla.writerows(filas)
        hoja = Image.new("RGB", (960, ((len(capturas) + 2) // 3) * 242), "white")
        dibujo = ImageDraw.Draw(hoja)
        fuente = ImageFont.truetype("DejaVuSans.ttf", 13)
        for i, (etiqueta, img) in enumerate(capturas):
            x, y = (i % 3) * 320, (i // 3) * 242
            img.save(destino / f"{i:02}.png")
            hoja.paste(img.resize((320, 210)), (x, y + 29))
            dibujo.text((x+7, y+7), etiqueta, fill="#192d41", font=fuente)
        hoja.save(destino / "flujo.png")
    return estado, round(minimo, 2), round(max((f[2] for f in filas), default=0.), 2), exito


def main():
    resultados = []
    for pieza, dimensiones in PIEZAS.items():
        for montaje, altura in (("base-baja", .018), ("pedestal", .18)):
            xy = (.071, .01) if montaje == "base-baja" else (.125, .01)
            estado, minimo, pico, exito = ensayo(
                f"{pieza}-{montaje}", dimensiones, xy, altura, guardar=True
            )
            resultados.append((pieza, montaje, altura, *xy, estado, minimo, pico, exito))
    with (SALIDA / "resumen.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["pieza", "montaje", "altura_base_m", "x_m", "y_m", "estado",
                        "minimo_sostenido_mm", "pico_mm", "exito"])
        tabla.writerows(resultados)
    print(*resultados, sep="\n")


if __name__ == "__main__":
    main()
