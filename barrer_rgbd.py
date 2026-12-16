"""Repite las 81 variantes con pose de agarre estimada desde la cámara."""
import argparse
from collections import Counter
import csv
from itertools import product
import json

import numpy as np
from PIL import Image

from barrer_poses_so101 import X, Y, GIROS, dibujar
from detectar_rgbd import detectar
from probar_pinza_so101 import PIEZAS, SALIDA, ensayo

DESTINO = SALIDA.parent / "pinza-so101-rgbd"
CAMPOS = ["pieza", "ensayo", "x_m", "y_m", "giro_deg", "estado",
          "minimo_sostenido_mm", "pico_mm", "exito", "pieza_detectada", "error_xy_mm",
          "error_giro_deg"]
CASOS = {f"{pieza}-x{ix+1}-y{iy+1}-g{giro:+d}": (pieza, X[ix], Y[iy], giro)
         for pieza, ix, iy, giro in product(PIEZAS, range(3), range(3), GIROS)}


def verificar(filas):
    assert set(filas) == set(CASOS)
    mapa = {}
    for nombre, (pieza, x, y, giro) in CASOS.items():
        fila = filas[nombre]
        ruta = DESTINO / nombre
        with (ruta / "pasos.csv").open() as archivo:
            pasos = list(csv.DictReader(archivo))
        sostenido = [p for p in pasos if p["fase"] == "Sostenido"]
        choque = any(p["contacto_indebido"] for p in pasos)
        exito = len(sostenido) == 300 and not choque and all(
            float(p["subida_mm"]) >= 50 and p["bilateral"] == "True" for p in sostenido
        )
        assert exito == (fila["exito"] == "True")
        assert choque == fila["estado"].startswith("Contacto")
        for captura in ruta.glob("*.png"):
            with Image.open(captura) as imagen:
                imagen.verify()
        with Image.open(ruta / "flujo.png") as imagen:
            imagen.verify()
        mapa[(pieza, x, y, giro)] = fila["estado"], float(fila["minimo_sostenido_mm"]), float(fila["pico_mm"]), exito
    dibujar(mapa, DESTINO)
    for pieza in PIEZAS:
        casos = [f for f in filas.values() if f["pieza"] == pieza]
        print(pieza, Counter("estable" if f["exito"] == "True" else f["estado"] for f in casos))
    correctas = sum(f["pieza"] == f["pieza_detectada"] for f in filas.values())
    resultados = [f for f in filas.values() if f["pieza_detectada"]]
    print("Clases correctas:", correctas, "| Máximo XY:", max(float(f["error_xy_mm"]) for f in resultados),
          "| Máximo giro:", max(float(f["error_giro_deg"]) for f in resultados))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reanudar", action="store_true")
    parser.add_argument("--limite", type=int)
    args = parser.parse_args()
    DESTINO.mkdir(exist_ok=True, parents=True)
    resumen = DESTINO / "resumen.csv"
    existentes = {}
    if args.reanudar and resumen.is_file():
        with resumen.open() as archivo:
            existentes = {f["ensayo"]: f for f in csv.DictReader(archivo)}
    pendientes = [(n, c) for n, c in CASOS.items() if n not in existentes]
    with resumen.open("a" if existentes else "w") as archivo:
        salida = csv.writer(archivo)
        if not existentes:
            salida.writerow(CAMPOS)
        for nombre, (pieza, x, y, giro) in pendientes[:args.limite]:
            ruta = DESTINO / nombre / "deteccion.json"
            ruta.unlink(missing_ok=True)
            resultado = ensayo(nombre, PIEZAS[pieza], (x, y), .18, guardar=True,
                               giro=np.deg2rad(giro), salida=DESTINO, detectar=detectar)
            medidas = ("", "", "")
            if ruta.is_file():
                obs = json.loads(ruta.read_text())
                error_xy = 1000 * np.linalg.norm(np.array(obs["xy_m"]) - [x, y])
                error_giro = abs((obs["giro_deg"] - giro + 90) % 180 - 90)
                medidas = obs["pieza_detectada"], round(error_xy, 3), round(error_giro, 3)
            valores = [pieza, nombre, x, y, giro, *resultado, *medidas]
            existentes[nombre] = dict(zip(CAMPOS, map(str, valores), strict=True))
            salida.writerow(valores)
            archivo.flush()
    if len(existentes) == len(CASOS):
        verificar(existentes)
    else:
        print(f"{len(existentes)}/{len(CASOS)} ensayos registrados", flush=True)


if __name__ == "__main__":
    main()
