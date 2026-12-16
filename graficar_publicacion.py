"""Genera las figuras de publicación desde los registros de MuJoCo."""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

RAIZ = Path(__file__).resolve().parent / "evidencia"
SALIDA = RAIZ / "publicacion"
PIEZAS = ("bandeja", "carcasa", "bloque")
COLORES = ("#007e87", "#b74720", "#6651a0")
PERFILES = (
    ("A · nominal", RAIZ / "rgbd-deposito-continuo"),
    ("B · nominal", RAIZ / "rgbd-validacion-ampliada/escena-b-nominal"),
    ("C · nominal", RAIZ / "rgbd-validacion-ampliada/escena-c-nominal"),
    ("A · RGB atenuado", RAIZ / "rgbd-validacion-ampliada/escena-a-luz"),
    ("A · ruido de profundidad", RAIZ / "rgbd-validacion-ampliada/escena-a-ruido"),
)


def leer(ruta):
    with ruta.open() as archivo:
        return list(csv.DictReader(archivo))


def alturas():
    fig, eje = plt.subplots(figsize=(10.5, 5), layout="constrained")
    fig.suptitle("Altura mínima sostenida en cinco ciclos de depósito", fontsize=17, weight="bold")
    for indice, (pieza, color) in enumerate(zip(PIEZAS, COLORES, strict=True)):
        valores = []
        for _, carpeta in PERFILES:
            casos = {fila["pieza"]: fila for fila in leer(carpeta / "resumen.csv")}
            assert casos[pieza]["estado"] == "depositada"
            valores.append(float(casos[pieza]["minimo_sostenido_mm"]))
        eje.scatter(valores, [i + (indice - 1) * .17 for i in range(len(PERFILES))],
                    s=75, color=color, label=pieza.capitalize(), zorder=3)
    eje.axvline(50, ls="--", color="#435264", label="Umbral de aceptación")
    eje.set(yticks=range(len(PERFILES)), yticklabels=[n for n, _ in PERFILES],
            xlim=(47, 74), xlabel="Altura mínima durante 0,6 s (mm)")
    eje.invert_yaxis()
    eje.grid(axis="x", alpha=.20)
    eje.legend(loc="lower center", bbox_to_anchor=(.5, -0.25), ncols=4, frameon=False)
    fig.savefig(SALIDA / "alturas-ciclos.png", dpi=160)
    plt.close(fig)


def ciclo():
    fig, ejes = plt.subplots(3, 1, figsize=(10.5, 7), sharex=True, layout="constrained")
    fig.suptitle("Altura de cada pieza durante el ciclo continuo nominal", fontsize=17, weight="bold")
    for eje, pieza, color in zip(ejes, PIEZAS, COLORES, strict=True):
        pasos = leer(PERFILES[0][1] / pieza / "pasos.csv")
        assert all(not p["contacto_indebido"] for p in pasos)
        tiempos = [float(p["tiempo_s"]) for p in pasos]
        eje.plot(tiempos, [float(p["subida_mm"]) for p in pasos], color=color, lw=2)
        sostenido = [float(p["tiempo_s"]) for p in pasos if p["fase"] == "Sostenido"]
        eje.axvspan(sostenido[0], sostenido[-1], color=color, alpha=.19)
        eje.axhline(50, ls="--", color="#435264", lw=.9)
        eje.set(ylabel="Altura (mm)", title=pieza.capitalize(), ylim=(-7, 80))
        eje.grid(alpha=.18)
    ejes[-1].set_xlabel("Tiempo acumulado (s)")
    fig.savefig(SALIDA / "altura-durante-ciclo.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    SALIDA.mkdir(exist_ok=True, parents=True)
    alturas()
    ciclo()
