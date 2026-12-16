# G05 · Métricas y evidencias de agarre RGB-D

Banco de simulación con un SO-101, pinza paralela de 260 mm y cámara RGB-D cenital. MuJoCo proporciona color y profundidad. La percepción calcula la pose del agarre desde esos canales y la cinemática inversa genera las consignas del brazo.

## Métricas de aceptación

| Evaluación | Resultado | Criterio y alcance |
| --- | ---: | --- |
| Identificación RGB-D | 81/81 | Tres cajas conocidas, nueve posiciones y tres giros por pieza |
| Error máximo del centro RGB-D | 0,651 mm | Distancia XY frente a la pose nominal de MuJoCo |
| Levantamientos individuales | 81/81 | Contacto bilateral y al menos 50 mm durante 0,6 s |
| Depósitos continuos | 15/15 | Cinco ciclos de tres depósitos, con apoyo estable tras abrir y retirar la pinza |
| Contactos indebidos en los cinco ciclos | 0 | Muestreo de contactos habilitados cada 2 ms |
| Oclusión del objetivo | 1/1 rechazado | La cámara no validó la bandeja y el reloj permaneció en 0 s |

[CSV del barrido RGB-D](../evidencia/pinza-so101-rgbd/resumen.csv) · [Mapa por posición y giro](../evidencia/pinza-so101-rgbd/mapa.png) · [Registro de oclusión](../evidencia/rgbd-validacion-ampliada/escena-a-oclusion/resumen.csv)

## Gráficos

![Altura mínima sostenida en cada ciclo](../evidencia/publicacion/alturas-ciclos.png)

![Evolución de la altura durante el ciclo nominal, con el sostenimiento sombreado](../evidencia/publicacion/altura-durante-ciclo.png)

## Capturas y vídeos

| Evidencia | Contenido |
| --- | --- |
| [Vídeo del ciclo nominal](../evidencia/publicacion/g05-ciclo-continuo.mp4) | Las tres piezas en unos 36 s de simulación, con la detección RGB-D sobreimpresa por turno |
| [Vídeo de la disposición C](../evidencia/publicacion/g05-disposicion-c.mp4) | El mismo ciclo con cambios de posición y giro |
| [Bandeja](../evidencia/rgbd-deposito-continuo/bandeja/flujo.png) | Capturas desde la detección hasta el depósito y la retirada |
| [Carcasa](../evidencia/rgbd-deposito-continuo/carcasa/flujo.png) | Capturas desde la detección hasta el depósito y la retirada |
| [Bloque](../evidencia/rgbd-deposito-continuo/bloque/flujo.png) | Capturas desde la detección hasta el depósito y la retirada |
| [Oclusión](../evidencia/rgbd-validacion-ampliada/escena-a-oclusion/bandeja/flujo.png) | Imagen y profundidad con el objetivo ocluido |

## Reproducción de las evidencias

Con el entorno del [README](../README.md) y FFmpeg disponible, los gráficos se regeneran desde los CSV y los vídeos se graban fotograma a fotograma durante la simulación.

```bash
.venv/bin/python graficar_publicacion.py
MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py --video evidencia/publicacion/g05-ciclo-continuo.mp4
MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py --escena escena-c --video evidencia/publicacion/g05-disposicion-c.mp4
.venv/bin/python verificar_entrega.py
```
