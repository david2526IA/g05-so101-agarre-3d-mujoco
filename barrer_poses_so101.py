"""Evalúa nueve posiciones y tres orientaciones por pieza en la bancada."""
from collections import Counter
import argparse
import csv
from itertools import product

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from probar_pinza_so101 import PIEZAS, SALIDA, ensayo

DESTINO = SALIDA.parent / "pinza-so101-poses"
DESTINO_CORREGIDO = SALIDA.parent / "pinza-so101-poses-corregidas"
X = (.100, .125, .150)
Y = (-.035, .010, .055)
GIROS = (-45, 0, 45)


def dibujar(filas, destino=DESTINO):
    ancho, alto = 1080, 890
    imagen = Image.new("RGB", (ancho, alto), "#f6f8fa")
    dibujo = ImageDraw.Draw(imagen)
    normal = ImageFont.truetype("DejaVuSans.ttf", 17)
    grande = ImageFont.truetype("DejaVuSans.ttf", 25)
    dibujo.text((36, 24), "G05 · Levantamientos por posición y giro", font=grande, fill="#192d41")
    dibujo.text((36, 64), "Alturas en mm durante el sostenimiento · IK indica pose fuera de tolerancia",
                font=normal, fill="#192d41")

    for i, pieza in enumerate(PIEZAS):
        x0 = 36 + 344 * i
        for j, giro in enumerate(GIROS):
            y0 = 119 + 237 * j
            dibujo.text((x0, y0), f"{pieza.capitalize()} · {giro:+d}°", font=grande, fill="#192d41")
            dibujo.text((x0 + 63, y0 + 41), "X (mm)", font=normal, fill="#192d41")
            for k, y in enumerate(reversed(Y)):
                dibujo.text((x0, y0 + 74 + k * 42), f"Y {y*1000:+.0f}", font=normal, fill="#192d41")
                for col, x in enumerate(X):
                    if k == 0:
                        dibujo.text((x0 + 144 + col * 68, y0 + 51), f"{x*1000:.0f}",
                                    font=normal, fill="#192d41", anchor="mm")
                    fila = filas[(pieza, x, y, giro)]
                    estado, minimo, _, exito = fila
                    if exito:
                        color, texto = "#c8ead7", f"{minimo:.1f}"
                    elif estado.startswith("IK"):
                        color, texto = "#e3e7ed", "IK"
                    elif estado.startswith("Contacto"):
                        color, texto = "#f5d2cd", "Choque"
                    else:
                        color, texto = "#f7e5b6", "Inestable"
                    a = x0 + 111 + col * 68
                    b = y0 + 68 + k * 42
                    dibujo.rounded_rectangle((a, b, a+66, b+37), radius=5, fill=color)
                    dibujo.text((a+33, b+19), texto, font=normal, fill="#192d41", anchor="mm")
    imagen.save(destino / "mapa.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--corregido", action="store_true", help="Aplica la salida de 15 mm en la fila cercana")
    parser.add_argument("--reanudar", action="store_true", help="Conserva las pruebas ya registradas")
    args = parser.parse_args()
    corregido = args.corregido
    destino = DESTINO_CORREGIDO if corregido else DESTINO
    destino.mkdir(exist_ok=True, parents=True)
    filas = {}
    resumen = destino / "resumen.csv"
    existentes = {}
    if args.reanudar and resumen.is_file():
        with resumen.open() as archivo:
            existentes = {r["ensayo"]: r for r in csv.DictReader(archivo)}
    with resumen.open("a" if existentes else "w") as archivo:
        tabla = csv.writer(archivo)
        if not existentes:
            tabla.writerow(["pieza", "ensayo", "x_m", "y_m", "giro_deg", "estado",
                        "minimo_sostenido_mm", "pico_mm", "exito", "salida_x_mm"])
        for pieza, dimensiones in PIEZAS.items():
            for ix, iy, giro in product(range(3), range(3), GIROS):
                x, y = X[ix], Y[iy]
                nombre = f"{pieza}-x{ix+1}-y{iy+1}-g{giro:+d}"
                salida_x = .015 if corregido and x == min(X) else 0.
                if nombre in existentes:
                    fila = existentes[nombre]
                    resultado = (fila["estado"], float(fila["minimo_sostenido_mm"]),
                                 float(fila["pico_mm"]), fila["exito"] == "True")
                else:
                    resultado = ensayo(nombre, dimensiones, (x, y), .18, guardar=True,
                                       giro=np.deg2rad(giro), salida=destino, salida_x=salida_x)
                    tabla.writerow([pieza, nombre, x, y, giro, *resultado, round(1000 * salida_x)])
                    archivo.flush()
                filas[(pieza, x, y, giro)] = resultado
            conteo = Counter("estable" if r[-1] else r[0].split(" · ")[0]
                             for clave, r in filas.items() if clave[0] == pieza)
            print(pieza, conteo, flush=True)
    dibujar(filas, destino)


if __name__ == "__main__":
    main()
