"""Ejecuta trayectorias de agarre en la celda MuJoCo del SO-101."""
from pathlib import Path
import csv
import sys

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw
from scipy.optimize import least_squares

RAIZ = Path(__file__).resolve().parent
G10 = RAIZ / "dependencias/g10"
sys.path.insert(0, str(G10))
from seguimiento.manipulacion import ALTURA_MESA, PADS, PASO, Celda

SALIDA = RAIZ / "evidencia/ensayos"
MODELO = G10 / "modelos/so101/so101_new_calib.xml"


def resolver(celda, punto, giro, inicio, inclinacion=0.0):
    eje = np.array([np.sin(inclinacion), 0.0, np.cos(inclinacion)])
    normal = np.array([np.cos(inclinacion), 0.0, -np.sin(inclinacion)])
    cierre = np.cos(giro) * normal + np.sin(giro) * np.array([0, 1, 0])
    def residuo(articulaciones):
        datos = celda._ik
        datos.qpos[:5] = articulaciones
        mj.mj_forward(celda.modelo, datos)
        matriz = datos.xmat[celda._pinza].reshape(3, 3)
        centro = datos.xpos[celda._pinza] + matriz @ celda.robot.centro
        if inclinacion:
            return np.r_[100 * (centro - punto), 4 * (matriz[:, 2] - eje),
                         4 * (matriz[:, 0] - cierre)]
        return np.r_[100 * (centro - punto), 4 * (matriz[:, 2] - eje),
                     4 * (matriz[1, 0] - np.sin(giro))]

    limites = celda.modelo.jnt_range[:5] + [.001, -.001]
    resultado = least_squares(residuo, inicio, bounds=limites.T, max_nfev=100)
    if np.linalg.norm(resultado.fun[:3]) > .2 or np.linalg.norm(resultado.fun[3:]) > .6:
        raise ValueError("Pose fuera de tolerancia")
    return resultado.x


def ensayo(nombre, dimensiones, angulo, esquina, *, ajuste=None, salida=SALIDA, inclinacion=0.0, camara="cenital"):
    celda = Celda(MODELO)
    modelo, datos = celda.modelo, celda.datos
    margen, apertura, profundidad = ajuste or (.015, .65, None)
    caja = modelo.geom("azul")
    caja.size[:] = np.array(dimensiones) / 2
    modelo.geom_aabb[caja.id, 3:] = caja.size
    modelo.geom_rbound[caja.id] = np.linalg.norm(caja.size)
    modelo.geom("naranja").contype[:] = 0
    modelo.geom("naranja").conaffinity[:] = 0
    modelo.geom("naranja").rgba[3] = 0
    cuerpo = modelo.body("azul")
    altura = ALTURA_MESA + caja.size[2]
    modelo.body_pos[cuerpo.id, 2] = altura
    direccion = int(modelo.jnt_qposadr[cuerpo.jntadr[0]])
    modelo.qpos0[direccion + 2] = altura
    lado_x = -1 if inclinacion > 0 else 1
    if esquina:
        # Coloca la esquina de prueba donde se hizo el agarre de control.
        modelo.qpos0[direccion:direccion + 2] += (caja.size[:2] - margen) * [lado_x, 1]
    mj.mj_setConst(modelo, datos)
    celda.reiniciar()
    capturas = []
    filas = []

    def captura(etiqueta):
        capturas.append((etiqueta, Image.fromarray(celda.imagen(camara))))

    try:
        captura("Inicio")
        x, y = datos.body("azul").xpos[:2]
        if esquina:
            x -= lado_x * (caja.size[0] - margen)
            y -= caja.size[1] - margen
        z = altura + .005 if esquina else celda.robot.altura_recogida
        techo = altura + caja.size[2]
        aproximacion = max(.105, techo + .025)
        elevacion = max(.113, z + .075)
        if profundidad is not None:
            z = techo - profundidad
            aproximacion = techo + .014
            elevacion = z + .065
        fases = [
            ("Aproximacion", aproximacion, apertura, 1.1),
            ("Descenso", z, apertura, 1.3),
            ("Cierre", z, -.12, .8),
            ("Elevacion", elevacion, -.12, 1.0),
            ("Sostenido", elevacion, -.12, .6),
        ]
        desplazamiento = np.zeros(2)
        if inclinacion:
            lateral = abs(inclinacion) >= np.deg2rad(75)
            z = altura if lateral else techo - profundidad
            elevacion = z + .060
            desplazamiento = np.array([np.sign(inclinacion) * .045, 0.0])
            fases = [
                ("Preparacion", z + (.010 if lateral else .030), apertura, 1.1),
                ("Entrada lateral" if lateral else "Entrada inclinada", z, apertura, 1.3),
                ("Cierre", z, -.12, .8),
                ("Elevacion", elevacion, -.12, 1.2),
                ("Sostenido", elevacion, -.12, .6),
            ]
        resultado = "completado"
        for fase, nivel, apertura, segundos in fases:
            anterior = datos.ctrl.copy()
            punto = np.array([x - .001, y, nivel])
            if fase == "Preparacion":
                punto[:2] += desplazamiento
            try:
                articulaciones = resolver(celda, punto, angulo, anterior[:5], inclinacion)
            except ValueError:
                resultado = f"IK · {fase}"
                captura(resultado)
                break
            siguiente = np.r_[articulaciones, apertura]
            pasos = round(segundos / PASO)
            for paso in range(1, pasos + 1):
                u = paso / pasos
                datos.ctrl[:] = anterior + u*u*(3 - 2*u)*(siguiente - anterior)
                mj.mj_step(modelo, datos)
                pares = [{modelo.geom(c.geom1).name, modelo.geom(c.geom2).name}
                         for c in datos.contact if c.dist <= 0]
                permitidos = [{"azul", "mesa"}]
                if fase in {"Cierre", "Elevacion", "Sostenido"}:
                    permitidos.extend({"azul", pad} for pad in PADS)
                indebidos = ["+".join(sorted(p)) for p in pares if p not in permitidos]
                bilateral = all({"azul", pad} in pares for pad in PADS)
                filas.append((fase, datos.time, 1000*(datos.body("azul").xpos[2]-altura),
                              bilateral, "|".join(sorted(set(indebidos)))))
                if indebidos:
                    resultado = f"Contacto · {fase}"
                    break
            captura(fase if not indebidos else resultado)
            if indebidos:
                break
    finally:
        celda.cerrar()

    with (salida / f"{nombre}.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["fase", "tiempo_s", "subida_mm", "bilateral", "contacto_indebido"])
        tabla.writerows(filas)
    hoja = Image.new("RGB", (960, ((len(capturas)+2)//3)*272), "white")
    dibujo = ImageDraw.Draw(hoja)
    for i, (etiqueta, imagen) in enumerate(capturas):
        x, y = (i % 3)*320, (i // 3)*272
        hoja.paste(imagen.resize((320, 240)), (x,y+29))
        dibujo.text((x+8,y+7), etiqueta, fill="black")
    hoja.save(salida / f"{nombre}.png")
    sostenido = [f for f in filas if f[0] == "Sostenido"]
    exito = resultado == "completado" and bool(sostenido) and all(f[2] >= 50 and f[3] for f in sostenido)
    return nombre, resultado, round(max((f[2] for f in filas), default=0), 2), exito


if __name__ == "__main__":
    SALIDA.mkdir(exist_ok=True)
    control = ensayo("control", (.03, .03, .03), 0, False)
    print(control, flush=True)
    assert control[-1], "El control debe levantar al menos 50 mm durante 0,6 s"
    resultados = [control]
    for nombre, dimensiones in {"bandeja": (.23,.17,.069), "carcasa": (.16,.135,.14),
                                "bloque": (.13,.125,.083)}.items():
        for grados in (-20, 0, 20):
            fila = ensayo(f"{nombre}_{grados:+d}", dimensiones, np.deg2rad(grados), True)
            print(fila, flush=True)
            resultados.append(fila)
    with (SALIDA / "resumen.csv").open("w") as archivo:
        tabla = csv.writer(archivo)
        tabla.writerow(["ensayo", "terminacion", "subida_max_mm", "exito"])
        tabla.writerows(resultados)
