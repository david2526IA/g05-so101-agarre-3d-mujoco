"""Recoge tres piezas por turno en una bancada compartida."""
from functools import partial
import csv
import json

import numpy as np

from detectar_escena_rgbd import detectar_escena
from probar_pinza_so101 import PIEZAS, SALIDA, ensayo

DESTINO = SALIDA.parent / "rgbd-tres-piezas"
ESCENAS = {
    "escena-a": {"bandeja": ((.145, .010), 0), "carcasa": ((.000, .225), 12),
                 "bloque": ((.030, -.230), -30)},
    "escena-b": {"bandeja": ((.145, .005), 10), "carcasa": ((.000, -.220), -10),
                 "bloque": ((.025, .240), 30)},
}


def main():
    DESTINO.mkdir(exist_ok=True, parents=True)
    with (DESTINO / "resumen.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["escena", "turno", "pieza", "presentes", "detectadas",
                        "estado", "minimo_sostenido_mm", "pico_mm", "exito"])
        for escena, diseño in ESCENAS.items():
            pendientes = {n: (xy, np.deg2rad(g)) for n, (xy, g) in diseño.items()}
            for turno, pieza in enumerate(pendientes.copy(), 1):
                xy, giro = pendientes[pieza]
                otras = [(n, PIEZAS[n], pos, yaw) for n, (pos, yaw) in pendientes.items() if n != pieza]
                estado_final = {}
                carpeta = f"{escena}-{turno}-{pieza}"
                resultado = ensayo(carpeta, PIEZAS[pieza], xy, .18, guardar=True, giro=giro,
                                   salida=DESTINO, detectar=partial(detectar_escena, objetivo=pieza),
                                   otras=otras, seguimiento=estado_final)
                detecciones = json.loads((DESTINO / carpeta / "deteccion.json").read_text())
                tabla.writerow([escena, turno, pieza, len(pendientes), len(detecciones), *resultado])
                archivo.flush()
                print(escena, turno, pieza, [d["pieza"] for d in detecciones], resultado, flush=True)
                if resultado[-1]:
                    # Tras verificar el levantamiento, la estación de prueba retira la caja.
                    pendientes = estado_final
                else:
                    pendientes.update(estado_final)


if __name__ == "__main__":
    main()
