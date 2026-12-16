"""Evalúa la condición necesaria de contacto bilateral en agarres cenitales."""
from pathlib import Path
import csv
import sys
import numpy as np
import mujoco as mj
from itertools import product

base = Path(__file__).resolve().parent
g10 = base / "dependencias/g10"
sys.path.insert(0, str(g10))
from seguimiento.manipulacion import _modelo, ROBOTS, PADS

modelo = _modelo(g10 / "modelos/so101/so101_new_calib.xml", ROBOTS["so101"], .015, 1)
datos = mj.MjData(modelo)
junta = modelo.joint("gripper")
angulos = np.linspace(*junta.range, 2001)
signos = np.array(list(product([-1, 1], repeat=3)))
distancias = []
for angulo in angulos:
    datos.qpos[junta.qposadr] = angulo
    mj.mj_forward(modelo, datos)
    vertices = []
    for nombre in PADS:
        pad = modelo.geom(nombre)
        rot = datos.geom_xmat[pad.id].reshape(3, 3)
        vertices.append((signos * pad.size) @ rot.T + datos.geom_xpos[pad.id])
    distancias.append(1000 * np.abs((vertices[0][:, None] - vertices[1]) @ datos.geom_xmat[modelo.geom(PADS[0]).id].reshape(3, 3)[:, 0]).max())

# Entre muestras un punto de la mandíbula móvil recorre a lo sumo r * delta.
radio_mm = 1000 * np.linalg.norm(vertices[1] - datos.xanchor[junta.id], axis=1).max()
cota = max(distancias) + radio_mm * np.diff(angulos).max() / 2
print("Cota entre almohadillas (mm)", cota)
anchos = {"Bandeja": 170, "Carcasa": 135, "Bloque": 125}
assert min(anchos.values()) > cota
with (base / "evidencia/apertura.csv").open("w") as f:
    tabla = csv.writer(f)
    tabla.writerow(["angulo_rad", "distancia_maxima_mm"])
    tabla.writerows(zip(angulos, distancias))
from PIL import Image, ImageDraw, ImageFont
fig = Image.new("RGB", (1100, 680), "white")
d = ImageDraw.Draw(fig)
fuente = ImageFont.truetype("DejaVuSans.ttf", 22)
def texto(x, y, s):
    d.text((x,y), s, font=fuente, fill="#192d41")
texto(30, 15, "G05  |  Del candidato RGB-D a la decisión de movimiento")
img = Image.open(base / "evidencia/candidatos.png")
img.thumbnail((560,380))
fig.paste(img, (0,90))
texto(575, 85, "Anchura mínima entre caras opuestas")
for i,(nombre, ancho) in enumerate(anchos.items()):
    y = 150+i*85
    texto(575,y,nombre + f"   {ancho} mm")
    d.rectangle((575,y+32,575+ancho*2.6,y+49),fill="#268483")
x = 575 + cota*2.6
d.line((x,185,x,400), fill="#a13733", width=4)
texto(575,405,f"Cota del SO-101   {cota:.1f} mm")
texto(35,505,"1   Detectar las tres piezas y proponer un eje de cierre.")
texto(35,550,"2   Recorrer todo el rango articular de la pinza en MuJoCo.")
texto(35,595,"3   Rechazar los tres cierres antes de aproximar el brazo.")
fig.save(base / "evidencia/flujo-apertura.png")
