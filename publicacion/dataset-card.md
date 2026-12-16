---
pretty_name: "G05 · Agarre y depósito RGB-D con SO-101 en MuJoCo"
task_categories:
  - robotics
language:
  - es
tags:
  - mujoco
  - so101
  - rgbd
  - simulation
  - manipulation
---

# G05 · Agarre y depósito RGB-D con SO-101 en MuJoCo

Datos sintéticos de la v1.1.0 de G05. El brazo SO-101 con pinza paralela de 260 mm detecta cajas desde RGB-D, calcula el agarre y las manipula en una bancada simulada.

| Ruta | Contenido |
| --- | --- |
| `data/barrido-rgbd.csv` | 81 ensayos individuales, con pieza, pose nominal, error de detección y resultado |
| `data/ciclos/` | Cinco ciclos completos con 15 depósitos y un intento de oclusión rechazado antes de mover el brazo |
| `media/` | Mapas y secuencias de percepción y manipulación |

Un levantamiento válido exige contacto bilateral y 50 mm de altura durante 0,6 s. Los registros de los ciclos miden contactos cada 2 ms. Las secuencias usan tres cajas nominales, una cámara calibrada y poses y trayectorias ajustadas para la bancada. Los perfiles de atenuación, ruido y oclusión se aplican a las observaciones simuladas.

## Código y reproducción

La entrega reproduce la evaluación en MuJoCo, sin datos de personas ni observaciones de un robot físico. Los CSV sirven para comparar variantes y las láminas muestran las etapas desde la detección hasta el depósito.

[Repositorio de David](https://github.com/david2526IA/g05-so101-agarre-3d-mujoco) · [Repositorio de Bravo Robots](https://github.com/Bravo-Robots/g05-so101-agarre-3d-mujoco)

## Métricas y demostración

El barrido individual obtuvo **81/81 identificaciones y levantamientos**. El error máximo de centro fue de **0,651 mm** en la escena nominal. La evaluación continua obtuvo **15/15 depósitos en cinco ciclos**, con cero contactos indebidos registrados. La oclusión impidió validar el objetivo y el brazo se quedó quieto.

![Altura mínima sostenida en los cinco ciclos](media/alturas-ciclos.png)

[Altura por fase](media/altura-durante-ciclo.png) · [Vídeo del ciclo nominal](media/g05-ciclo-continuo.mp4) · [Vídeo de la disposición C](media/g05-disposicion-c.mp4) · [Capturas de detección y depósito](media/rgbd-deposito-continuo/carcasa.png)
