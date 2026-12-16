"""Verifica los resultados de aceptación y las capturas entregadas de G05."""
import csv
import json

from PIL import Image

from barrer_rgbd import DESTINO as RGBD, verificar
from ciclo_continuo_rgbd import DESTINO as CONTINUO, NOMBRES


def leer(ruta):
    with ruta.open() as archivo:
        return list(csv.DictReader(archivo))


def verificar_ciclo(carpeta_ciclo):
    resumen = leer(carpeta_ciclo / "resumen.csv")
    assert [f["pieza"] for f in resumen] == list(NOMBRES)
    fin = 0.
    for fila in resumen:
        assert fila["estado"] == "depositada" and float(fila["inicio_s"]) == fin
        fin = float(fila["fin_s"])
        carpeta = carpeta_ciclo / fila["pieza"]
        pasos = leer(carpeta / "pasos.csv")
        assert pasos and not any(p["contacto_indebido"] for p in pasos)
        assert abs(float(pasos[0]["tiempo_s"]) - float(fila["inicio_s"]) - .002) < 1e-8
        assert float(pasos[-1]["tiempo_s"]) == fin
        assert all(abs(float(b["tiempo_s"])-float(a["tiempo_s"])-.002)<1e-8
                   for a, b in zip(pasos, pasos[1:]))
        sostenido = [p for p in pasos if p["fase"] == "Sostenido"]
        deposito = [p for p in pasos if p["fase"] == "Verificación del depósito"]
        assert len(sostenido) == 300 and all(p["bilateral"] == "True" and
                                            float(p["subida_mm"]) >= 50 for p in sostenido)
        assert len(deposito) == 200 and all(p["sobre_mesa"] == "True" and
                                           p["bilateral"] == "False" for p in deposito)
        detectadas = json.loads((carpeta / "deteccion.json").read_text())
        assert fila["pieza"] in {d["pieza"] for d in detectadas}
        for png in carpeta.glob("*.png"):
            with Image.open(png) as imagen:
                imagen.verify()

    final = json.loads((carpeta_ciclo / "estado-final.json").read_text())
    assert fin == final["tiempo_s"] and final["piezas"].keys() == NOMBRES.keys()
    assert all(p["velocidad_espacial"] <= .02 for p in final["piezas"].values())
    with Image.open(carpeta_ciclo / "escena-final.png") as imagen:
        imagen.verify()
    print(f"{carpeta_ciclo.name}: 3 depósitos y {fin:.2f} s continuos verificados.")


def main():
    resultados = leer(RGBD / "resumen.csv")
    verificar({f["ensayo"]: f for f in resultados})
    assert len(resultados) == 81 and all(f["exito"] == "True" and
                                        f["pieza"] == f["pieza_detectada"] for f in resultados)
    ampliada = CONTINUO.parent / "rgbd-validacion-ampliada"
    for carpeta in (CONTINUO, *(ampliada / nombre for nombre in (
        "escena-b-nominal", "escena-c-nominal", "escena-a-luz", "escena-a-ruido"
    ))):
        verificar_ciclo(carpeta)

    oclusion = ampliada / "escena-a-oclusion"
    resumen = leer(oclusion / "resumen.csv")
    assert len(resumen) == 1 and resumen[0]["estado"].startswith("Detección ambigua")
    assert float(resumen[0]["inicio_s"]) == float(resumen[0]["fin_s"]) == 0.
    assert not leer(oclusion / "bandeja" / "pasos.csv")
    with Image.open(oclusion / "bandeja" / "flujo.png") as imagen:
        imagen.verify()
    print("Oclusión: rechazo sin movimiento verificado.")


if __name__ == "__main__":
    main()
