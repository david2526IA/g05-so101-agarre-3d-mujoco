"""Explora aproximaciones y cierres sobre esquinas de las cajas originales."""
from itertools import product
import csv

import numpy as np

from ensayar_agarres import SALIDA, ensayo

DESTINO = SALIDA.parent / "busqueda"
PIEZAS = {
    "bandeja": (.23, .17, .069),
    "carcasa": (.16, .135, .14),
    "bloque": (.13, .125, .083),
}


def main():
    DESTINO.mkdir(exist_ok=True)
    variantes = list(product((-40, -20, 0, 20, 40), (-.015, 0, .012),
                             (.35, .9, 1.4), (.005, .020)))
    with (DESTINO / "resumen.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["ensayo", "terminacion", "subida_max_mm", "exito",
                        "giro_deg", "margen_m", "apertura_rad", "profundidad_m"])
        for pieza, dimensiones in PIEZAS.items():
            for indice, (giro, margen, apertura, profundidad) in enumerate(variantes, 1):
                fila = ensayo(f"{pieza}-{indice:03}", dimensiones, np.deg2rad(giro), True,
                              ajuste=(margen, apertura, profundidad), salida=DESTINO)
                tabla.writerow([*fila, giro, margen, apertura, profundidad])
                archivo.flush()


if __name__ == "__main__":
    main()
