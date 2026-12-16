"""Evalúa una pinza paralela de 260 mm sobre un eje vertical simulado."""
import csv
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from buscar_agarres import PIEZAS

DESTINO = Path(__file__).resolve().parent / "evidencia/pinza-amplia"
PASO = .002
FASES = [
    ("Estabilización", .33, .0, .4),
    ("Aproximación", .27, .0, .8),
    ("Descenso", None, .0, 1.0),
    ("Cierre", None, None, .8),
    ("Elevación", None, None, 1.2),
    ("Sostenido", None, None, .6),
]


def modelo_pieza(anchura, fondo, altura):
    # Se orienta la dimensión horizontal más corta entre las mordazas.
    mitad_x, mitad_y = sorted((anchura / 2, fondo / 2))
    mitad_z = altura / 2
    dedos = "".join(
        f'''<body name="dedo_{signo}" pos="{signo * .139} 0 -.095">
          <joint name="cierre_{signo}" type="slide" axis="{-signo} 0 0"
                 range="0 .098" damping="8"/>
          <geom name="pad_{signo}" type="box" size=".009 .024 .040"
                mass=".1" friction="1.1 .01 .001" rgba=".18 .52 .57 1"/>
        </body>''' for signo in (-1, 1)
    )
    actuadores = "".join(
        f'<position joint="cierre_{signo}" kp="5500" kv="45" forcerange="-50 50"/>'
        for signo in (-1, 1)
    )
    return mj.MjModel.from_xml_string(f'''
    <mujoco>
      <option timestep="{PASO}" integrator="implicitfast" cone="elliptic" iterations="100"/>
      <visual><global offwidth="640" offheight="420"/></visual>
      <worldbody>
        <light pos="0 -.6 1" dir="0 .4 -1"/>
        <camera name="general" pos=".52 -.75 .46" xyaxes=".82 .56 0 -.22 .32 .92" fovy="38"/>
        <geom name="mesa" type="plane" size=".8 .65 .02" rgba=".31 .34 .38 1"/>
        <body name="pieza" pos="0 0 {mitad_z + .001}">
          <freejoint/>
          <geom name="pieza" type="box" size="{mitad_x} {mitad_y} {mitad_z}"
                density="350" rgba=".88 .50 .15 1"/>
        </body>
        <body name="carro" pos="0 0 .33">
          <joint name="vertical" type="slide" axis="0 0 1" damping="10"/>
          <geom name="travesano" type="box" size=".158 .026 .019" mass=".4" rgba=".12 .24 .37 1"/>
          {dedos}
        </body>
      </worldbody>
      <actuator>
        <position joint="vertical" kp="9000" kv="120" forcerange="-180 180"/>
        {actuadores}
      </actuator>
    </mujoco>''')


def ensayo(nombre, dimensiones):
    modelo = modelo_pieza(*dimensiones)
    datos = mj.MjData(modelo)
    mj.mj_forward(modelo, datos)
    centro_z = dimensiones[2] / 2
    z_agarre = max(centro_z, .050) + .095
    cierre = .130 - min(dimensiones[:2]) / 2 + .005
    alturas = {"Descenso": z_agarre, "Cierre": z_agarre,
               "Elevación": z_agarre + .075, "Sostenido": z_agarre + .075}
    capturas, filas = [], []
    abandono = False
    destino = DESTINO / nombre
    destino.mkdir(exist_ok=True, parents=True)

    def capturar(etiqueta, render):
        render.update_scene(datos, camera="general")
        imagen = Image.fromarray(render.render())
        capturas.append((etiqueta, imagen))

    with mj.Renderer(modelo, height=420, width=640) as render:
        capturar("Inicio · apertura 260 mm", render)
        for fase, altura, apertura, segundos in FASES:
            anterior = datos.ctrl.copy()
            z_final = alturas[fase] if altura is None else altura
            final = np.array([z_final - .33, *([cierre if apertura is None else apertura] * 2)])
            total = round(segundos / PASO)
            for i in range(1, total + 1):
                u = i / total
                datos.ctrl[:] = anterior + u*u*(3 - 2*u)*(final - anterior)
                mj.mj_step(modelo, datos)
                pares = {frozenset(modelo.geom(g).name for g in (c.geom1, c.geom2))
                         for c in datos.contact if c.dist <= 0}
                mordazas = {frozenset(("pieza", f"pad_{signo}")) for signo in (-1, 1)}
                permitidos = {frozenset(("mesa", "pieza"))}
                if apertura is None:
                    permitidos |= mordazas
                indebidos = pares - permitidos
                subida = 1000 * (datos.body("pieza").xpos[2] - centro_z)
                filas.append((fase, datos.time, subida, mordazas <= pares,
                              "|".join(sorted("+".join(sorted(p)) for p in indebidos))))
                if indebidos:
                    abandono = True
                    break
            capturar(f"{fase} · {subida:.1f} mm" + (" · colisión" if abandono else ""), render)
            if abandono:
                break

    with (destino / "pasos.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["fase", "tiempo_s", "subida_mm", "bilateral", "contacto_indebido"])
        tabla.writerows(filas)
    hoja = Image.new("RGB", (960, ((len(capturas) + 2) // 3) * 242), "white")
    dibujo = ImageDraw.Draw(hoja)
    fuente = ImageFont.truetype("DejaVuSans.ttf", 15)
    for i, (etiqueta, imagen) in enumerate(capturas):
        x, y = (i % 3) * 320, (i // 3) * 242
        imagen.save(destino / f"{i:02}.png")
        hoja.paste(imagen.resize((320, 210)), (x, y + 28))
        dibujo.text((x + 7, y + 6), etiqueta, fill="#192d41", font=fuente)
    hoja.save(destino / "flujo.png")
    sostenido = [f for f in filas if f[0] == "Sostenido"]
    minimo = min((f[2] for f in sostenido), default=0.0)
    exito = len(sostenido) == 300 and minimo >= 50 and all(f[3] for f in sostenido) and not abandono
    return nombre, round(minimo, 2), round(max(f[2] for f in filas), 2), abandono, exito


def main():
    resultados = [ensayo(nombre, dimensiones) for nombre, dimensiones in PIEZAS.items()]
    with (DESTINO / "resumen.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["pieza", "minimo_sostenido_mm", "pico_mm", "colision", "exito"])
        tabla.writerows(resultados)
    print(*resultados, sep="\n")


if __name__ == "__main__":
    main()
