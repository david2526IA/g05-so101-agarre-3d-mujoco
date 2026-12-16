"""Propone cierres geométricos sobre nubes segmentadas del simulador G19."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def representar(nube, destino):
    with nube.open() as entrada:
        for linea in entrada:
            if linea.strip() == "end_header":
                break
        puntos = np.loadtxt(entrada, ndmin=2)
    fig, eje = plt.subplots(figsize=(8, 5))
    for etiqueta in np.unique(puntos[:, 6]):
        objeto = puntos[puntos[:, 6] == etiqueta]
        xy = objeto[:, :2]
        eje.scatter(*xy.T, c=objeto[:, 3:6] / 255, s=8)
        _, vectores = np.linalg.eigh(np.cov(xy.T))
        cierre = vectores[:, 0]
        centro = xy.mean(axis=0)
        proyeccion = (xy - centro) @ cierre
        limites = np.quantile(proyeccion, [0.02, 0.98])
        extremos = centro + limites[:, None] * cierre
        eje.plot(*extremos.T, "k|-")
        eje.annotate(f"{int(etiqueta)} · {1000 * np.ptp(limites):.0f} mm",
                     centro, xytext=(6, 12), textcoords="offset points")
    eje.set(aspect="equal", xlabel="X (m)", ylabel="Y (m)",
            title="G05 · Cierres candidatos sobre la nube RGB-D simulada")
    fig.tight_layout()
    fig.savefig(destino, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nube", type=Path)
    parser.add_argument("figura", type=Path)
    args = parser.parse_args()
    representar(args.nube, args.figura)
