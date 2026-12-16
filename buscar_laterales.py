"""Prueba entradas inclinadas y laterales sobre las tres cajas nominales."""
from itertools import product
import csv

import numpy as np

from buscar_agarres import PIEZAS
from ensayar_agarres import SALIDA, ensayo

DESTINO = SALIDA.parent / "laterales"


def main():
    DESTINO.mkdir(exist_ok=True)
    variantes = product((-90, -55, -30, 30, 55, 90), (-.012, .012), (.65, 1.4))
    variantes = list(variantes)
    with (DESTINO / "resumen.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["ensayo", "terminacion", "subida_max_mm", "exito",
                        "inclinacion_deg", "margen_m", "apertura_rad"])
        for pieza, dimensiones in PIEZAS.items():
            for indice, (grados, margen, apertura) in enumerate(variantes, 1):
                fila = ensayo(f"{pieza}-{indice:03}", dimensiones, 0, True,
                              ajuste=(margen, apertura, .012), salida=DESTINO,
                              inclinacion=np.deg2rad(grados), camara="general")
                tabla.writerow([*fila, grados, margen, apertura])
                archivo.flush()


if __name__ == "__main__":
    main()
