# G05 · Agarre y depósito RGB-D con SO-101 en MuJoCo

## Resultados y demostración

**81 de 81 levantamientos individuales**, **15 depósitos en cinco ciclos continuos** y **un rechazo por oclusión antes de mover el brazo**. El error máximo del centro estimado por RGB-D fue de 0,651 mm en el barrido nominal. Estos resultados corresponden a cajas conocidas y a las escenas de simulación documentadas.

[Informe de métricas](publicacion/resultados.md) · [Vídeo del ciclo continuo](evidencia/publicacion/g05-ciclo-continuo.mp4) · [Vídeo con otra disposición](evidencia/publicacion/g05-disposicion-c.mp4) · [Capturas desde RGB-D hasta el depósito](evidencia/rgbd-deposito-continuo/carcasa/flujo.png)

![Altura mínima sostenida en cinco ciclos](evidencia/publicacion/alturas-ciclos.png)

## Entrega final de simulación · v1.1.0

G05 simula un SO-101 con pinza paralela de 260 mm y cámara RGB-D cenital. La cámara localiza las cajas por color, estima su pose y dimensiones a partir de la profundidad y calcula el centro y eje de cierre. El brazo recoge cada pieza, verifica el levantamiento, la deposita en la mesa y vuelve a observar para seleccionar la siguiente. La entrega se cierra íntegramente en MuJoCo.

### Para qué se puede usar

- **Comparar pinzas y montajes.** Reproduce el rechazo por apertura de la pinza original, compara una pinza amplia en un carro vertical y verifica qué cambia cuando la misma apertura se monta en el brazo articulado.
- **Evaluar trayectorias y contactos.** Identifica poses fuera de alcance y contactos durante descenso, cierre, elevación y depósito. El barrido permite comparar una trayectoria con choque y su corrección sobre la misma cuadrícula.
- **Demostrar y enseñar percepción y manipulación.** Las capturas muestran cómo el RGB-D se convierte en una pose de agarre; los registros permiten consultar la altura, el contacto bilateral y el apoyo en la mesa en cada paso.
- **Servir de referencia para nuevos experimentos simulados.** Permite comparar una modificación de cámara, posición, pinza o trayectoria con los resultados de esta versión, usando criterios de aceptación que pueden volver a ejecutarse.

### Qué quedó validado

| Prueba | Resultado |
| --- | --- |
| Barrido corregido con pose de referencia | 81 de 81 levantamientos |
| Barrido con pose estimada por RGB-D | 81 de 81 detecciones y levantamientos, 27 por pieza |
| Tres cajas presentes, dos disposiciones | Seis levantamientos, con retirada de cada caja a cargo del banco de pruebas |
| Tres cajas, recogida y depósito continuos | 15 depósitos en cinco ciclos, con cero contactos indebidos |
| Oclusión del objetivo | Rechazo antes de mover el brazo |

El criterio de levantamiento es mantener ambas mordazas en contacto y la pieza al menos 50 mm por encima de su altura inicial durante 0,6 s. Los contactos se comprueban cada 2 ms con las parejas de geometrías habilitadas por MuJoCo. La escena continua usa tres cajas nominales, iluminación y color controlados, cámara calibrada y puntos de paso configurados para las disposiciones probadas. La detección es geométrica y cromática. Su alcance validado comprende esas cajas y las poses recogidas en los ensayos. La integración con hardware queda fuera del alcance de esta entrega.

[Mapa de las 81 variantes RGB-D](evidencia/pinza-so101-rgbd/mapa.png) · [Registro RGB-D](evidencia/pinza-so101-rgbd/resumen.csv) · [Ciclo continuo](evidencia/rgbd-deposito-continuo/resumen.csv) · [Escena final](evidencia/rgbd-deposito-continuo/escena-final.png)

### Reproducción local

El ensayo de referencia se ejecutó en Linux con Python 3.11, MuJoCo 3.5.0, OSMesa y la fuente DejaVu Sans. En Ubuntu, los paquetes de sistema usados son `libosmesa6`, `fonts-dejavu-core` y el soporte de entornos virtuales de Python. El paquete incluye el modelo SO-101 y los módulos de simulación que antes se tomaban de G14. Sus avisos y licencias originales están en `dependencias/g10`. La nube nominal incluida procede de la escena simulada de G19.

Desde la carpeta del proyecto:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python verificar_entrega.py
MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py
.venv/bin/python verificar_entrega.py
```

Para recalcular el barrido completo y verificarlo:

```bash
MUJOCO_GL=osmesa .venv/bin/python barrer_rgbd.py
.venv/bin/python verificar_entrega.py
```

Las ejecuciones regeneran las salidas correspondientes en `evidencia/`. Las capturas y resultados incluidos permiten inspeccionar la entrega antes de volver a ejecutar la simulación.

### Publicación y licencias

El código propio de G05 se publica bajo [MIT](LICENSE). Los módulos de G10 conservan [su licencia MIT](dependencias/g10/LICENSE), y el modelo y las mallas del SO-101 conservan [Apache-2.0](dependencias/g10/modelos/so101/LICENSE) y su [referencia de autoría](dependencias/g10/modelos/so101/CITATION.cff).

[GitHub de David](https://github.com/david2526IA/g05-so101-agarre-3d-mujoco) · [GitHub de Bravo Robots](https://github.com/Bravo-Robots/g05-so101-agarre-3d-mujoco) · [Dataset de Hugging Face](https://huggingface.co/datasets/bravo-robots/g05-so101-agarre-3d-mujoco)

## Desarrollo y evidencias por etapa

Primer ensayo en simulación. A partir de la nube segmentada de la escena nominal de G19, se estima una dirección de cierre horizontal por etiqueta usando el eje de menor varianza. La anchura indicada abarca del percentil 2 al 98 de los puntos observados en esa dirección. La figura muestra tres propuestas geométricas.

![Cierres candidatos](evidencia/candidatos.png)

Para reproducir la figura con Python, NumPy y Matplotlib:

    python3 candidatos.py evidencia/nominal.ply evidencia/candidatos.png

La nube procede de G19, salidas/reserva/ejemplos/nominal/rgbd.ply. Las etapas siguientes verifican la apertura, el alcance, los contactos y el levantamiento.

## Resultado del ensayo de apertura del SO-101

El SO-101 de G14 usa dos almohadillas de contacto. Se evaluaron 2.001 posiciones de la articulación en MuJoCo, incluyendo ambos topes. Para el cierre cenital con el eje X de la almohadilla fija normal a las caras, se proyectaron todos los pares de vértices sobre ese eje. Se añadió el máximo desplazamiento posible hasta la muestra más cercana. Incluso esta cota generosa queda en 119,95 mm. Las anchuras de referencia proceden de las cajas nominales de G19 a escala original. Las estimaciones parciales de la cámara no se usan como dimensiones verdaderas.

| Pieza | Menor anchura horizontal entre caras | Decisión |
| --- | ---: | --- |
| Bandeja | 170 mm | Rechazo antes de mover |
| Carcasa | 135 mm | Rechazo antes de mover |
| Bloque | 125 mm | Rechazo antes de mover |

No hay candidato para ejecutar aproximación, contacto bilateral y levantamiento. El ensayo no mide colisiones de una trayectoria ni evalúa pinzamientos por esquinas, inclinación, asas o rebordes. G19 representa las tres piezas como cajas macizas.

[Flujo gráfico](evidencia/flujo-apertura.png) · [Barrido articular](evidencia/apertura.csv) · [Código del ensayo](verificar_apertura.py)

Reproducción desde esta carpeta con el entorno local de G05:

    .venv/bin/python verificar_apertura.py

## Ensayo dinámico de control y agarres de esquina

En la celda SO-101 de G14, el cubo de control de 30 mm subió 75,62 mm y se mantuvo al menos 50 mm por encima de su posición inicial durante 0,6 s, con contacto de ambas almohadillas. Se revisó cada paso de 2 ms. El apoyo de la pieza sobre la mesa y el contacto de cierre con las almohadillas son parte del ciclo.

Para las piezas originales se conservaron sus dimensiones y se recolocó cada caja por separado para situar una esquina en el punto del control. Se solicitaron tres giros de pinza, −20°, 0° y +20°. La bandeja y el bloque activaron la parada por contacto durante el descenso en los seis intentos. La carcasa quedó fuera de tolerancia de la cinemática inversa durante la planificación de las tres aproximaciones. Ninguna pieza original se levantó en estas nueve pruebas.

Los ensayos usan cajas macizas, las propiedades dinámicas simplificadas de la celda y sus filtros de colisión, que excluyen autocolisiones. Los resultados corresponden a las poses probadas.

[Capturas y registros por intento](evidencia/ensayos/) · [Resumen CSV](evidencia/ensayos/resumen.csv)

    MUJOCO_GL=osmesa .venv/bin/python ensayar_agarres.py

## Búsqueda de aproximaciones de esquina

Se ensayaron cinco giros de pinza, tres posiciones de la esquina respecto al centro de cierre, tres aperturas iniciales y dos profundidades bajo la cara superior. La aproximación empieza con la pinza 14 mm por encima del objeto y la elevación solicita 65 mm de recorrido. Se mantiene la escala original de cada caja de G19. El éxito requiere contacto bilateral y una subida de al menos 50 mm durante los 300 pasos del tramo sostenido, sin contactos indebidos detectados durante la trayectoria.

El registro distingue un rechazo de cinemática inversa de una parada por contacto. Las capturas muestran el último estado alcanzado en cada fase. Las posiciones evaluadas corresponden a agarres cenitales de esquina en esta bancada. Los filtros de colisión son los de la celda original y excluyen las autocolisiones. El robot físico queda reservado para la última versión.

[Resumen de las variantes](evidencia/busqueda/resumen.csv) · [Bandeja](evidencia/busqueda/flujo-bandeja.png) · [Carcasa](evidencia/busqueda/flujo-carcasa.png) · [Bloque](evidencia/busqueda/flujo-bloque.png)

    MUJOCO_GL=osmesa .venv/bin/python buscar_agarres.py
    .venv/bin/python resumir_busqueda.py

## Entradas laterales e inclinadas

Se prueban seis inclinaciones solicitadas de la pinza en el plano XZ, ±30°, ±55° y ±90°, con dos márgenes respecto a la esquina y dos aperturas iniciales. La pinza se prepara a 45 mm hacia el exterior de la caja. Las entradas a ±90° apuntan a media altura. Las oblicuas apuntan 12 mm por debajo de la cara superior. Se registran los contactos cada 2 ms y se detiene el ensayo ante el primer contacto indebido. Se exige el mismo levantamiento bilateral de 50 mm durante 0,6 s. Las capturas usan la cámara general de la celda para mostrar la inclinación.

[Resumen de los ensayos](evidencia/laterales/resumen.csv) · [Bandeja](evidencia/laterales/flujo-bandeja.png) · [Carcasa](evidencia/laterales/flujo-carcasa.png) · [Bloque](evidencia/laterales/flujo-bloque.png)

    MUJOCO_GL=osmesa .venv/bin/python buscar_laterales.py
    .venv/bin/python resumir_busqueda.py --laterales

En las 72 variantes, ocho entradas oblicuas se detuvieron por contacto y ocho completaron la trayectoria sin levantar la pieza. Las 56 restantes se descartaron al resolver la pose de preparación. Las entradas a ±90° quedaron en este último grupo. El criterio de éxito dio 0/24 para cada pieza. Se aplicaron los filtros de colisión originales de la celda, que excluyen autocolisiones.

## Pinza paralela simulada de 260 mm

Se evaluó una pinza paralela de 260 mm de luz nominal, montada sobre un carro vertical con actuadores de posición y fuerza limitada. Cada caja se orientó con su lado horizontal más corto entre los dedos. Se conservaron las dimensiones nominales de G19. La masa de las cajas se calculó con una densidad común de 350 kg/m³ y el contacto de las mordazas usó un coeficiente de fricción de 1,1. El montaje aísla el efecto de la apertura. Queda por comprobar su integración con el brazo y su alcance.

La primera bajada centrada en la bandeja tocó la mesa con ambos dedos. Se fijó un mínimo de 50 mm para la altura del centro de las mordazas y se repitieron las tres pruebas. Durante los 300 pasos del tramo sostenido cada pieza conservó el contacto bilateral y quedó al menos 50 mm por encima de su altura inicial. La revisión de contactos se hizo cada 2 ms. El apoyo inicial sobre la mesa y el contacto de cierre entre pieza y mordazas se contabilizan como contactos previstos.

| Pieza | Altura mínima sostenida | Contactos indebidos |
| --- | ---: | --- |
| Bandeja | 67,96 mm | 0 |
| Carcasa | 67,23 mm | 0 |
| Bloque | 71,01 mm | 0 |

[Primer descenso de la bandeja](evidencia/pinza-amplia/bandeja-descenso-inicial/flujo.png) · [Bandeja ajustada](evidencia/pinza-amplia/bandeja/flujo.png) · [Carcasa](evidencia/pinza-amplia/carcasa/flujo.png) · [Bloque](evidencia/pinza-amplia/bloque/flujo.png) · [Resultados](evidencia/pinza-amplia/resumen.csv)

    MUJOCO_GL=osmesa .venv/bin/python probar_pinza_amplia.py

## Pinza de 260 mm montada en el SO-101

Se sustituyó la mandíbula original por la pinza paralela con dos actuadores independientes de fuerza limitada y un adaptador de 40 mm entre la muñeca y el conjunto de agarre. El brazo conservó sus cinco articulaciones y los límites de par del modelo. Las piezas mantuvieron las dimensiones nominales y las propiedades de contacto del ensayo con carro vertical.

La celda baja de referencia, con la base a 18 mm y la pieza a x = 71 mm, rechazó las tres poses iniciales por cinemática inversa. En la configuración final se ensayó un pedestal fijo de 180 mm con la pieza centrada en x = 125 mm, y = 10 mm en el marco de la escena. El ciclo comienza en la preaproximación calculada, con la pinza abierta. Baja en vertical por puntos intermedios, cierra, eleva y sostiene. Los contactos se revisan cada 2 ms, incluidos los contactos entre geometrías del brazo que MuJoCo comprueba por defecto, la pinza, el pedestal, la mesa y la pieza. Se permiten el apoyo de la pieza en la mesa y los contactos previstos de ambas mordazas durante el cierre y el levantamiento.

| Pieza | Altura mínima sostenida durante 0,6 s |
| --- | ---: |
| Bandeja | 60,93 mm |
| Carcasa | 59,91 mm |
| Bloque | 66,96 mm |

Las tres pruebas finales conservaron el contacto bilateral y registraron cero contactos indebidos. Se ensayó una pieza por ciclo en la bancada. El robot físico queda reservado para la última versión.

[Resumen](evidencia/pinza-so101/resumen.csv) · [Bandeja](evidencia/pinza-so101/bandeja-pedestal/flujo.png) · [Carcasa](evidencia/pinza-so101/carcasa-pedestal/flujo.png) · [Bloque](evidencia/pinza-so101/bloque-pedestal/flujo.png)

    MUJOCO_GL=osmesa .venv/bin/python probar_pinza_so101.py

## Barrido de posiciones y orientaciones con la pinza de 260 mm

El SO-101 conserva el pedestal de 180 mm y el adaptador de la prueba integrada. Se prueban las nueve combinaciones de X = 100, 125 y 150 mm con Y = −35, 10 y 55 mm. En cada posición se rota la pieza −45°, 0° y +45° alrededor del eje vertical y se alinea el eje de cierre de la pinza con el lado corto. La pose se conoce desde MuJoCo. La prueba aísla el alcance y la manipulación con esa pose.

Cada ensayo comienza en la preaproximación calculada. Un levantamiento válido conserva el contacto bilateral y se mantiene al menos 50 mm por encima de la altura inicial durante 300 pasos consecutivos, equivalentes a 0,6 s. Se detiene la trayectoria al detectar el primer contacto indebido en las parejas de geometrías habilitadas por el modelo de colisión. Se ensayan las piezas de una en una y se reserva el SO-101 físico para la última versión.

[Mapa de resultados](evidencia/pinza-so101-poses/mapa.png) · [Registro de las 81 variantes](evidencia/pinza-so101-poses/resumen.csv)

    MUJOCO_GL=osmesa .venv/bin/python barrer_poses_so101.py
    .venv/bin/python verificar_barrido_so101.py

La bandeja y el bloque superaron las 27 poses cada uno. La carcasa superó 26 de 27. En X = 100 mm, Y = 10 mm y 0°, el travesaño tocó una geometría de colisión del brazo durante la elevación y se detuvo el movimiento tras subir 25,30 mm. Manteniendo esa posición, los giros de −45° y +45° cumplieron el criterio de levantamiento. El conjunto dio 80 levantamientos estables en 81 ensayos.

[Captura del contacto](evidencia/pinza-so101-poses/carcasa-x1-y2-g+0/flujo.png) · [Misma posición a +45°](evidencia/pinza-so101-poses/carcasa-x1-y2-g+45/flujo.png)

## Corrección de la trayectoria de la carcasa a 0°

Se conservan las 81 poses iniciales y el pedestal de 180 mm. Con la pinza cerrada, en la fila de X = 100 mm se añade un desplazamiento de 15 mm en X, alejando la pieza del brazo durante la primera mitad de la elevación. El sostenimiento se realiza en el extremo de ese desplazamiento. La aproximación y el cierre se hacen en la pose original. Las filas de X = 125 y 150 mm conservan su elevación vertical.

Se vuelven a comprobar los contactos cada 2 ms con las mismas geometrías y el mismo criterio de éxito. La pasada original se conserva en su carpeta para poder comparar la autocolisión con la corrección.

[Mapa de la pasada corregida](evidencia/pinza-so101-poses-corregidas/mapa.png) · [Registro de las 81 variantes](evidencia/pinza-so101-poses-corregidas/resumen.csv) · [Carcasa a 0° corregida](evidencia/pinza-so101-poses-corregidas/carcasa-x1-y2-g+0/flujo.png)

    MUJOCO_GL=osmesa .venv/bin/python barrer_poses_so101.py --corregido
    .venv/bin/python verificar_barrido_so101.py --corregido

La repetición corregida dio 81 levantamientos válidos de 81 y cero contactos indebidos registrados. La carcasa en X = 100 mm, Y = 10 mm y 0° mantuvo un mínimo de 59,69 mm durante el tramo sostenido. Las capturas de cada ensayo y los registros por paso están en los directorios identificados en el CSV.

## Detección RGB-D y cálculo automático del agarre

Una cámara cenital calibrada de MuJoCo captura RGB y profundidad, con el brazo apartado para la toma. El detector segmenta por color, retroproyecta los píxeles en metros y ajusta un rectángulo orientado a la superficie superior. La identificación compara las tres dimensiones medidas con el catálogo de G05. El centro, el eje corto, la anchura y la altura **medidos** determinan la pose y el cierre. La salida de elevación de 15 mm se selecciona según el X estimado. Las poses nominales se usan para colocar las cajas en el ensayo y calcular el error de detección.

Se repiten las nueve posiciones y los tres giros por pieza, una pieza por ensayo. La segmentación se ajusta al color de las cajas del simulador. La trayectoria de agarre comienza en la preaproximación calculada tras tomar la imagen desde la pose de observación. En cada carpeta quedan el RGB, la profundidad, el contorno y eje de cierre sobre la imagen, todas las fases de la maniobra y el registro de contactos. El físico queda reservado para la última versión.

[Mapa de resultados](evidencia/pinza-so101-rgbd/mapa.png) · [Registro de las 81 variantes](evidencia/pinza-so101-rgbd/resumen.csv)

    MUJOCO_GL=osmesa .venv/bin/python barrer_rgbd.py

La cámara identificó correctamente las tres clases en los 81 ensayos. El error máximo de centro fue de 0,651 mm en esta escena nominal. Los 27 ensayos de cada pieza cumplieron el sostenimiento bilateral de al menos 50 mm durante 0,6 s y registraron cero contactos indebidos.

## Tres piezas juntas y recogida por turnos

Se hicieron dos escenas con la bandeja, la carcasa y el bloque juntos a escala original. Las piezas cambian de posición y giro entre escenas. La cámara RGB-D usa un campo cenital más amplio, segmenta todos los componentes naranjas separados y clasifica cada caja por sus dimensiones estimadas. En cada turno selecciona la clase solicitada y calcula el agarre desde la observación.

El brazo simulado levanta la pieza objetivo con las otras presentes y registra todos los contactos habilitados por el modelo cada 2 ms. Tras verificar el sostenimiento, el banco de pruebas retira la pieza levantada y vuelve a colocar el brazo en observación para el turno siguiente, conservando el centro y la orientación medidos en el estado final de las otras piezas. La retirada y el retorno del brazo son pasos del banco de pruebas. El movimiento verificado empieza en la preaproximación y termina en el sostenimiento.

En las dos escenas se detectaron las tres cajas al comienzo y, sucesivamente, las dos y la última caja tras cada retirada. Las seis maniobras mantuvieron contacto bilateral durante 0,6 s y una subida mínima superior a 50 mm. Los registros no muestran contactos indebidos.

[Secuencia de la escena A](evidencia/rgbd-tres-piezas/escena-a-secuencia.png) · [Secuencia de la escena B](evidencia/rgbd-tres-piezas/escena-b-secuencia.png) · [Resumen](evidencia/rgbd-tres-piezas/resumen.csv)

    MUJOCO_GL=osmesa .venv/bin/python ensayar_escena_rgbd.py

## Recogida y depósito sin reiniciar MuJoCo

El ciclo continuo parte de la escena A y utiliza el mismo modelo y estado físico de MuJoCo desde la observación inicial hasta el último depósito. Las cajas conservan sus posiciones y orientaciones en el simulador mientras avanzan los actuadores. En cada turno, la cámara vuelve a capturar RGB y profundidad, detecta las cajas visibles y selecciona la siguiente clase de la secuencia bandeja, carcasa y bloque. Los puntos intermedios de aproximación están calibrados para esta bancada.

Cada caja se levanta, se sostiene durante 0,6 s y se deposita en la mesa con un desplazamiento objetivo de 22 mm en X. Tras abrir la pinza, el brazo se retira y comprueba el apoyo durante 0,4 s antes de observar de nuevo. La primera transición directa hacia la carcasa produjo un contacto entre una mordaza y la pieza. En la trayectoria final se añadieron puntos de paso con mayor altura para las transiciones entre piezas.

El registro de cada fase incluye el reloj continuo, la altura, el contacto bilateral, el apoyo en la mesa y cualquier contacto indebido. Se permite el apoyo de las cajas sobre la mesa y el contacto de las mordazas con la pieza objetivo durante la manipulación. El SO-101 físico queda reservado para la última versión.

[Flujo de la bandeja](evidencia/rgbd-deposito-continuo/bandeja/flujo.png) · [Flujo de la carcasa](evidencia/rgbd-deposito-continuo/carcasa/flujo.png) · [Flujo del bloque](evidencia/rgbd-deposito-continuo/bloque/flujo.png) · [Escena final](evidencia/rgbd-deposito-continuo/escena-final.png) · [Resumen](evidencia/rgbd-deposito-continuo/resumen.csv)

    MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py

## Validación ampliada · v1.1.0

Cada escena comienza con las tres cajas y mantiene el estado físico durante toda la secuencia de detección, agarre, traslado, depósito y nueva detección. Las escenas B y C cambian las posiciones y giros. Se ajustó el corredor elevado entre la carcasa y el bloque y se acortó el traslado de depósito en el borde lejano de la mesa. Cada ciclo conserva las capturas por pieza y los contactos a intervalos de 2 ms.

| Variante | Resultado | Evidencia |
| --- | --- | --- |
| Escena A nominal | Tres depósitos | [Ciclo original](evidencia/rgbd-deposito-continuo/resumen.csv) |
| Escena B nominal | Tres depósitos | [Resumen](evidencia/rgbd-validacion-ampliada/escena-b-nominal/resumen.csv) |
| Escena C nominal | Tres depósitos | [Resumen](evidencia/rgbd-validacion-ampliada/escena-c-nominal/resumen.csv) |
| Escena A con RGB atenuado | Tres depósitos | [Resumen](evidencia/rgbd-validacion-ampliada/escena-a-luz/resumen.csv) |
| Escena A con ruido de profundidad | Tres depósitos | [Resumen](evidencia/rgbd-validacion-ampliada/escena-a-ruido/resumen.csv) |
| Escena A con el objetivo ocluido | Rechazo en t = 0 s | [Captura](evidencia/rgbd-validacion-ampliada/escena-a-oclusion/bandeja/flujo.png) |

La atenuación RGB aplica factores 0,66, 0,69 y 0,74 a los tres canales recibidos por el detector. El ruido de profundidad es gaussiano con desviación estándar de 1 mm y semillas fijas. La oclusión enmascara una zona central de la observación. Estas perturbaciones afectan a los datos del sensor simulado. Las pruebas de perturbación corresponden a la escena A y el rechazo se verificó con la bandeja como primer objetivo.

```bash
MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py --escena escena-b
MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py --escena escena-c
MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py --perfil luz
MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py --perfil ruido
MUJOCO_GL=osmesa .venv/bin/python ciclo_continuo_rgbd.py --perfil oclusion
.venv/bin/python verificar_entrega.py
```
