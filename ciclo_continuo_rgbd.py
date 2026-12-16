"""Recogida y depósito de tres piezas en un único estado físico de MuJoCo."""
import argparse
import csv
import json
from pathlib import Path
import subprocess
from contextlib import nullcontext
from functools import partial

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from detectar_escena_rgbd import detectar_escena
from ensayar_escena_rgbd import ESCENAS
from probar_pinza_so101 import PASO, PIEZAS, SALIDA, SEMILLA, construir, resolver

DESTINO = SALIDA.parent / "rgbd-deposito-continuo"
AMPLIADAS = dict(ESCENAS, **{
    "escena-c": {"bandeja": ((.152, -.008), -12), "carcasa": ((.008, .238), 19),
                 "bloque": ((.036, -.244), -20)},
})
NOMBRES = {"bandeja": "pieza", "carcasa": "carcasa", "bloque": "bloque"}
APOYOS = {frozenset(("mesa", n)) for n in NOMBRES.values()}


class Ciclo:
    def __init__(self, diseño, perfil="nominal"):
        self.perfil = perfil
        self.lado = np.sign(diseño["carcasa"][0][1])
        xy, grados = diseño["bandeja"]
        otras = [(n, PIEZAS[n], p, np.deg2rad(g)) for n, (p, g) in diseño.items() if n != "bandeja"]
        self.modelo = construir(PIEZAS["bandeja"], xy, .18, np.deg2rad(grados), otras, True)
        self.datos = mj.MjData(self.modelo)
        self.ik = mj.MjData(self.modelo)
        self.q = resolver(self.modelo, self.ik, (*xy, .135), SEMILLA, np.deg2rad(grados))
        # Configuración inicial de observación. A partir de aquí solo avanzan los actuadores.
        self.q[0] = -1.35
        self.datos.qpos[:5] = self.q
        self.datos.ctrl[:5] = self.q
        mj.mj_forward(self.modelo, self.datos)
        self.filas = []
        self.capturas = []
        self.render = None
        self.video = None
        self.paso_video = 0
        self.inserto = None

    def captura(self, etiqueta):
        self.render.update_scene(self.datos, camera="general")
        self.capturas.append((etiqueta, Image.fromarray(self.render.render())))

    def paso(self, fase, pieza, anterior, final, u, contacto):
        self.datos.ctrl[:] = anterior + u*u*(3 - 2*u)*(final - anterior)
        mj.mj_step(self.modelo, self.datos)
        if self.video is not None:
            self.paso_video += 1
            if self.paso_video % 20 == 0:
                self.render.update_scene(self.datos, camera="general")
                fotograma = Image.fromarray(self.render.render())
                dibujo = ImageDraw.Draw(fotograma)
                dibujo.rectangle((0, 0, 640, 35), fill="#102238")
                dibujo.text((12, 8), f"G05 | {self.clase} | {fase} | {self.datos.time:.1f} s",
                            font=self.fuente_video, fill="white")
                if self.inserto is not None:
                    fotograma.paste(self.inserto, (440, 280))
                self.video.stdin.write(fotograma.tobytes())
        pares = {frozenset(self.modelo.geom(g).name for g in (c.geom1, c.geom2))
                 for c in self.datos.contact if c.dist <= 0}
        pads = {frozenset((pieza, f"pad_{s}")) for s in (-1, 1)}
        indebidos = pares - (APOYOS | (pads if contacto else set()))
        cuerpo = self.datos.body(pieza)
        subida = 1000*(cuerpo.xpos[2] - self.z_inicial)
        fila = (fase, self.datos.time, float(subida), pads <= pares,
                frozenset(("mesa", pieza)) in pares,
                "|".join(sorted("+".join(sorted(p)) for p in indebidos)))
        self.filas.append(fila)
        if indebidos:
            self.captura(f"Parada · {fase}")
            raise RuntimeError(f"{fase}: {fila[-1]}")
        return fila

    def mover(self, fase, pieza, puntos, giro, cierre, duracion, contacto=False):
        pasos = round(duracion / (len(puntos)*PASO))
        tramo = []
        for numero, punto in enumerate(puntos, 1):
            anterior = self.datos.ctrl.copy()
            self.q = resolver(self.modelo, self.ik, punto, self.q, giro)
            final = np.r_[self.q, cierre, cierre]
            for i in range(1, pasos+1):
                tramo.append(self.paso(fase, pieza, anterior, final, i/pasos, contacto))
            if fase == "Aproximación" and numero < len(puntos):
                self.captura(f"Corredor de aproximación · {numero}")
        self.captura(f"{fase} · {tramo[-1][2]:.1f} mm")
        return tramo

    def manipular(self, clase, destino):
        self.clase = clase
        pieza = NOMBRES[clase]
        self.z_inicial = float(self.datos.body(pieza).xpos[2]) - .001
        observacion = detectar_escena(self.modelo, self.datos, destino, clase, perfil=self.perfil)
        self.capturas.extend(observacion.capturas)
        if self.video is not None:
            self.inserto = observacion.capturas[-1][1].resize((192, 126))
        if observacion.agarre is None:
            raise RuntimeError(f"Detección ambigua: {clase}")
        xy, giro, altura, ancho = observacion.agarre
        cierre = .130 - ancho/2 + .005
        bajo = max(.051, altura/2+.006, altura-.032)
        alto = bajo+.073
        avance = .015 if xy[0] < .1125 else 0.
        desplazamiento_x = .015 if abs(xy[1]) > .242 else .022
        destino_xy = xy + [desplazamiento_x, 0]

        def punto(centro, z):
            return np.r_[centro, z]

        def linea(origen, fin):
            return np.linspace(origen, fin, 9)[1:]

        arriba = punto(xy, alto)
        abajo = punto(xy, bajo)
        arriba_salida = punto(xy+[avance, 0], alto)
        arriba_deposito = punto(destino_xy, alto)
        abajo_deposito = punto(destino_xy, bajo+.003)
        m = partial(self.mover, pieza=pieza, giro=giro)
        entrada = punto(xy, alto + (.024 if clase == "carcasa" else 0.))
        intermedios = {
            "bandeja": [],
            "carcasa": [(.09, .09, .190), (.045, .170, .205)],
            "bloque": [(.045, .120, .198), (.10, .010, .190), (.120, -.125, .185)],
        }
        m("Aproximación", puntos=[*(np.array(p) * [1, self.lado, 1] for p in intermedios[clase]), entrada], cierre=0., duracion=3.0)
        m("Descenso", puntos=linea(entrada, abajo), cierre=0., duracion=1.4)
        m("Cierre", puntos=[abajo], cierre=cierre, duracion=.8, contacto=True)
        subida = linea(abajo, arriba_salida)
        subida[:, 0] = xy[0] + avance * np.minimum(1., np.linspace(.125, 1, 8)*2)
        m("Elevación", puntos=subida, cierre=cierre, duracion=1.4, contacto=True)
        sostenido = m("Sostenido", puntos=[arriba_salida], cierre=cierre, duracion=.6, contacto=True)
        minimo = min(f[2] for f in sostenido)
        if not all(f[2] >= 50 and f[3] for f in sostenido):
            raise RuntimeError(f"Levantamiento inestable: {minimo:.2f} mm")
        m("Traslado", puntos=linea(arriba_salida, arriba_deposito), cierre=cierre, duracion=.8, contacto=True)
        m("Depósito", puntos=linea(arriba_deposito, abajo_deposito), cierre=cierre, duracion=1.4, contacto=True)
        m("Apertura", puntos=[abajo_deposito], cierre=0., duracion=.8, contacto=True)
        m("Retirada", puntos=linea(abajo_deposito, arriba_deposito), cierre=0., duracion=1.4)
        estable = m("Verificación del depósito", puntos=[arriba_deposito], cierre=0., duracion=.4)
        cuerpo = self.datos.body(pieza)
        if (not all(f[4] and not f[3] for f in estable)
                or np.linalg.norm(cuerpo.xpos[:2] - destino_xy) > .02
                or np.linalg.norm(cuerpo.cvel) > .02):
            raise RuntimeError("La pieza no quedó apoyada y estable en el depósito")
        desplazamiento = 1000*np.linalg.norm(cuerpo.xpos[:2] - xy)
        return minimo, desplazamiento


def guardar(destino, ciclo):
    with (destino / "pasos.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["fase", "tiempo_s", "subida_mm", "bilateral", "sobre_mesa", "contacto_indebido"])
        tabla.writerows(ciclo.filas)
    hoja = Image.new("RGB", (960, ((len(ciclo.capturas)+2)//3)*242), "white")
    dibujo = ImageDraw.Draw(hoja)
    fuente = ImageFont.truetype("DejaVuSans.ttf", 15)
    for i, (etiqueta, imagen) in enumerate(ciclo.capturas):
        x, y = (i%3)*320, (i//3)*242
        imagen.save(destino / f"{i:02}.png")
        hoja.paste(imagen.resize((320, 210)), (x,y+29))
        dibujo.text((x+7,y+6), etiqueta, font=fuente, fill="#192d41")
    hoja.save(destino / "flujo.png")


def ejecutar(escena, perfil, carpeta, video=None):
    carpeta.mkdir(exist_ok=True, parents=True)
    ciclo = Ciclo(AMPLIADAS[escena], perfil)
    proceso = nullcontext()
    if video is not None:
        video.parent.mkdir(parents=True, exist_ok=True)
        proceso = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pixel_format", "rgb24",
             "-video_size", "640x420", "-framerate", "25", "-i", "-", "-c:v", "libx264",
             "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(video)],
            stdin=subprocess.PIPE,
        )
        ciclo.fuente_video = ImageFont.truetype("DejaVuSans.ttf", 17)
    with (proceso as grabador, mj.Renderer(ciclo.modelo, height=420, width=640) as render,
          (carpeta/"resumen.csv").open("w") as archivo):
        ciclo.render = render
        ciclo.video = grabador
        tabla = csv.writer(archivo)
        tabla.writerow(["pieza", "estado", "minimo_sostenido_mm", "desplazamiento_deposito_mm",
                        "inicio_s", "fin_s"])
        for clase in NOMBRES:
            destino = carpeta / clase
            destino.mkdir(exist_ok=True)
            ciclo.filas.clear()
            ciclo.capturas.clear()
            inicio = ciclo.datos.time
            try:
                minimo, desplazamiento = ciclo.manipular(clase, destino)
                estado = "depositada"
            except (ValueError, RuntimeError) as error:
                minimo, desplazamiento = 0., 0.
                estado = str(error)
            guardar(destino, ciclo)
            tabla.writerow([clase, estado, minimo, desplazamiento, inicio, ciclo.datos.time])
            print(clase, estado, minimo, desplazamiento, flush=True)
            if estado != "depositada":
                if (perfil == "oclusion" and estado.startswith("Detección ambigua: bandeja")
                        and inicio == ciclo.datos.time == 0):
                    print("Rechazo seguro antes de mover el brazo", flush=True)
                    return
                raise RuntimeError(estado)
        pares_finales = {frozenset(ciclo.modelo.geom(g).name for g in (c.geom1, c.geom2))
                         for c in ciclo.datos.contact if c.dist <= 0}
        posiciones = {}
        for clase, nombre in NOMBRES.items():
            cuerpo = ciclo.datos.body(nombre)
            velocidad = float(np.linalg.norm(cuerpo.cvel))
            if frozenset(("mesa", nombre)) not in pares_finales or velocidad > .02:
                raise RuntimeError(f"Depósito final inestable: {clase}")
            posiciones[clase] = {"xyz_m": cuerpo.xpos.tolist(), "velocidad_espacial": velocidad}
        (carpeta / "estado-final.json").write_text(json.dumps({
            "tiempo_s": ciclo.datos.time, "piezas": posiciones,
        }, indent=2) + "\n")
        render.update_scene(ciclo.datos, camera="general")
        Image.fromarray(render.render()).save(carpeta / "escena-final.png")
        if grabador is not None:
            grabador.stdin.close()
            if grabador.wait() != 0:
                raise RuntimeError("Falló la codificación del vídeo")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--escena", choices=AMPLIADAS, default="escena-a")
    parser.add_argument("--perfil", choices=("nominal", "luz", "ruido", "oclusion"), default="nominal")
    parser.add_argument("--video", type=Path, help="Graba la ejecución en MP4 con FFmpeg")
    args = parser.parse_args()
    base = DESTINO if (args.escena, args.perfil) == ("escena-a", "nominal") else (
        DESTINO.parent / "rgbd-validacion-ampliada" / f"{args.escena}-{args.perfil}"
    )
    ejecutar(args.escena, args.perfil, base, args.video)


if __name__ == "__main__":
    main()
