"""Contrasta cada resultado con sus pasos y comprueba las capturas."""
import argparse
from collections import Counter
import csv

from PIL import Image

from barrer_poses_so101 import DESTINO, DESTINO_CORREGIDO, GIROS, X, Y, dibujar
from probar_pinza_so101 import PIEZAS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--corregido", action="store_true")
    corregido = parser.parse_args().corregido
    destino = DESTINO_CORREGIDO if corregido else DESTINO
    with (destino / "resumen.csv").open() as archivo:
        resultados = list(csv.DictReader(archivo))
    assert len(resultados) == len(X) * len(Y) * len(GIROS) * len(PIEZAS)
    assert len({r["ensayo"] for r in resultados}) == len(resultados)
    mapa = {}
    condiciones = {}
    for r in resultados:
        ruta = destino / r["ensayo"]
        with (ruta / "pasos.csv").open() as archivo:
            pasos = list(csv.DictReader(archivo))
        sostenido = [p for p in pasos if p["fase"] == "Sostenido"]
        choque = any(p["contacto_indebido"] for p in pasos)
        exito = (len(sostenido) == 300 and not choque
                 and all(float(p["subida_mm"]) >= 50 and p["bilateral"] == "True"
                         for p in sostenido))
        assert exito == (r["exito"] == "True")
        assert choque == r["estado"].startswith("Contacto")
        for png in ruta.glob("*.png"):
            with Image.open(png) as imagen:
                imagen.verify()
        assert (ruta / "flujo.png").is_file()
        clave = (r["pieza"], float(r["x_m"]), float(r["y_m"]), int(r["giro_deg"]))
        mapa[clave] = r["estado"], float(r["minimo_sostenido_mm"]), float(r["pico_mm"]), exito
        condiciones.setdefault(clave[1:], []).append(exito)

    esperadas = {(pieza, x, y, giro) for pieza in PIEZAS for x in X for y in Y for giro in GIROS}
    assert mapa.keys() == esperadas
    if corregido:
        for r in resultados:
            assert int(r["salida_x_mm"]) == (15 if float(r["x_m"]) == min(X) else 0)
    dibujar(mapa, destino)
    for pieza in PIEZAS:
        casos = [r for r in resultados if r["pieza"] == pieza]
        exitos = [r for r in casos if r["exito"] == "True"]
        print(pieza, len(exitos), Counter(r["estado"].split(" · ")[0] for r in casos),
              "mínimos sostenidos", [min(float(r["minimo_sostenido_mm"]) for r in exitos),
                                    max(float(r["minimo_sostenido_mm"]) for r in exitos)] if exitos else [])
    print("Poses con éxito para las tres:", [c for c, e in condiciones.items() if all(e)])


if __name__ == "__main__":
    main()
