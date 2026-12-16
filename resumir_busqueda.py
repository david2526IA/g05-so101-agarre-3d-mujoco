"""Verifica los registros y selecciona capturas representativas por pieza."""
from collections import Counter
import csv

from PIL import Image, ImageDraw, ImageFont

from buscar_agarres import DESTINO, PIEZAS


def main(destino=DESTINO, por_pieza=90):
    with (destino / "resumen.csv").open() as archivo:
        filas = list(csv.DictReader(archivo))
    assert len(filas) == por_pieza * len(PIEZAS) and len({f["ensayo"] for f in filas}) == por_pieza * len(PIEZAS)

    for pieza in PIEZAS:
        casos = [f for f in filas if f["ensayo"].startswith(pieza)]
        assert len(casos) == por_pieza
        exitos = []
        for fila in casos:
            base = destino / fila["ensayo"]
            with base.with_suffix(".csv").open() as archivo:
                pasos = list(csv.DictReader(archivo))
            sostenido = [p for p in pasos if p["fase"] == "Sostenido"]
            valido = (len(sostenido) == 300
                      and all(float(p["subida_mm"]) >= 50 and p["bilateral"] == "True"
                              for p in sostenido)
                      and all(not p["contacto_indebido"] for p in pasos))
            assert valido == (fila["exito"] == "True")
            with Image.open(base.with_suffix(".png")) as imagen:
                imagen.verify()
            if valido:
                exitos.append(fila)

        print(pieza, len(exitos), Counter(f["terminacion"] for f in casos),
              max(float(f["subida_max_mm"]) for f in casos))
        ejemplos = []
        for estado in dict.fromkeys(f["terminacion"] for f in casos):
            grupo = [f for f in casos if f["terminacion"] == estado]
            ejemplos.append(max(grupo, key=lambda f: float(f["subida_max_mm"])))
        ejemplos.sort(key=lambda f: (f["exito"] != "True", f["terminacion"]))
        capturas = []
        for fila in ejemplos:
            with Image.open(destino / (fila["ensayo"] + ".png")) as imagen:
                capturas.append(imagen.copy())
        hoja = Image.new("RGB", (960, sum(i.height + 38 for i in capturas) + 52), "white")
        dibujo = ImageDraw.Draw(hoja)
        fuente = ImageFont.truetype("DejaVuSans.ttf", 17)
        dibujo.text((12, 12), f"{pieza.capitalize()} · {len(exitos)} / {por_pieza} levantamientos válidos",
                    fill="#172e41", font=fuente)
        y = 52
        for fila, captura in zip(ejemplos, capturas, strict=True):
            texto = f'{fila["ensayo"]} · {fila["terminacion"]} · subida máxima {fila["subida_max_mm"]} mm'
            dibujo.text((12, y), texto, fill="#172e41", font=fuente)
            hoja.paste(captura, (0, y + 32))
            y += captura.height + 38
        hoja.save(destino / f"flujo-{pieza}.png")


if __name__ == "__main__":
    import argparse
    from buscar_laterales import DESTINO as LATERALES

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--laterales", action="store_true")
    args = parser.parse_args()
    main(LATERALES, 24) if args.laterales else main()
