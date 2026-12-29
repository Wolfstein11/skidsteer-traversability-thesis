# Iteración 5 — evaluación de trayectorias discretizadas con incertidumbre

**Estado:** módulo Python con CI. No se ha compilado ROS 2 ni probado
Gazebo, control, Nav2 ni contacto físico. Los indicadores NO garantizan
transitabilidad ni evitación de colisiones.

## Objetivo y dependencias

Esta iteración extiende el análisis de una pose a una secuencia de poses
de un robot skid-steering de cuatro ruedas, agregando los resultados
del evaluador geométrico con observaciones parciales.

- PR #2: escenarios con depresiones reproducibles.
- PR #3: geometría de apoyos, pendiente y despeje del chasis.
- PR #4: observabilidad sintética e incertidumbre de elevación.
- PR #5 (esta rama): muestreo y agregación de rutas.
- PR #1: modelo físico de robot/suspensión, independiente.

No fusionar esta rama directamente en main antes de resolver sus
dependencias de la cadena #2 -> #3 -> #4 -> #5.

## Contrato del código

Módulo: src/traversability_core/trajectory.py

- WaypointPath: nombre y mínimo dos Pose2D(x,y,theta) en metros/radianes.
- SamplingConfig: paso de centro máximo 0.08 m, incremento angular
  máximo 8 grados, movimiento máximo estimado de esquina 0.10 m,
  presupuesto máximo de 1000 poses. Valores configurables.
- sample_waypoint_path: interpolación x-y y giro angular más corto
  entre hitos, conservando cada extremo y punto de cambio.
- screen_route: llama screen_uncertain_pose para cada pose con el
  mismo mapa observado y las mismas hipótesis de incertidumbre.
- compare_routes: compara rutas sobre un MISMO proveedor de alturas
  observadas, sin escoger automáticamente ninguna alternativa.

Sea R la distancia del centro a la esquina más alejada:

    R = hypot(chassis_length/2, chassis_width/2)
    desplazamiento_esquina_entre_muestras
       <= delta_centro + R * abs(delta_theta)

Para un tramo de longitud D y giro mínimo A:

    N = max(1,
            ceil(D / max_translation_step_m),
            ceil(abs(deg(A)) / max_heading_step_deg),
            ceil((D + R * abs(A)) / max_corner_motion_m))

Se incluyen los hitos y se controla el presupuesto antes de generar
un gran número de poses. Un giro sobre el sitio no suma longitud de
traslación, pero sí es muestreado según el movimiento de las esquinas.

**N controla la granularidad, NO garantiza colisión continua.**
Obstáculos entre muestras, neumáticos y geometría real del chasis
requieren un sistema de colisión continua/adaptativa.

La interpolación lineal conjunta de x/y/theta tampoco garantiza
restricciones no holonómicas ni límites de velocidad/aceleración.
El ejemplo separa giros sobre el sitio y traslaciones rectas, pero
todavía no hay simulación física ni seguimiento de trayectoria.

## Estado agregado de la ruta

Por muestra se conserva:
- pose, tramo, fracción y desplazamiento acumulado;
- clasificación unsafe / unknown / caution / safe;
- peligros geométricos definidos y posibles;
- observaciones faltantes y cotas de despeje.

El resumen RouteScreening conserva distancia, giro acumulado, número
de muestras, conteos de estados, primer punto de alerta, primer punto
unsafe, motivos y cotas mínimas de holgura muestreada.

Precedencia de las categorías:

    unsafe > unknown > caution > safe

Una violación confirmada en una pose hace unsafe a toda la ruta
muestreada. En ausencia de peligro confirmado, si falta algún dato
se clasifica unknown. Si hay información completa pero un umbral
puede superarse dentro de bandas de incertidumbre se usa caution.
Solo si las muestras evaluadas cumplen todas las restricciones se
usa safe.

**safe es exclusivamente una categoría del cribado geométrico
discreto, nunca garantía de seguridad física.** k*sigma tampoco
es una probabilidad conjunta calibrada, y los errores pueden
estar correlacionados o sesgados.

## Prueba desde Windows sin ROS 2

Requiere Python 3.10+ desde la raíz del repositorio:

~~~powershell
python -m unittest discover -s tests -v
python scripts/compare_trajectories.py --cells 128 --mode both --output generated/trajectory_comparison.json
~~~

Comparación con mapa completo y sin ruido:

~~~powershell
python scripts/compare_trajectories.py --cells 64 --noise-sigma-m 0 --k-sigma 0 --dropout 0 --output generated/routes_nominal.json
~~~

Observaciones incompletas:

~~~powershell
python scripts/compare_trajectories.py --cells 64 --noise-sigma-m .015 --k-sigma 2 --dropout .20 --output generated/routes_partial.json
~~~

Datos completos por pose (JSON más grande):

~~~powershell
python scripts/compare_trajectories.py --cells 64 --include-poses --output generated/routes_full.json
~~~

Se comparan dos rutas diseñadas manualmente para un escenario fijo:
- direct: cruza una depresión central, radios 0.65 x 0.45 m
  y profundidad 0.40 m.
- north_detour: rodea la depresión mediante segmentos rectos y
  giros sobre el sitio, con franja superior y=1.15 m.

Las rutas se diseñan CON conocimiento del escenario: esto sirve
para probar el evaluador pero NO es una comparación justa de
algoritmos planificadores ni demuestra planificación autónoma.
El terreno verdadero solo se utiliza para sintetizar mediciones.
Las funciones de evaluación reciben ObservedGrid, no TerrainField
ni etiquetas verdaderas de baches.

El reporte JSON conserva la geometría del escenario para poder
repetir la prueba, pero incluye recommendation=null porque no se
selecciona ninguna ruta automáticamente.

Todos los productos quedan bajo generated/, excluida de Git.

## Pruebas de CI

- interpolación de extremos y giros entre +179 y -179 grados;
- límites de traslación, orientación y movimiento de esquina;
- presupuesto de muestreo y rechazo de parámetros inválidos;
- propagación de unsafe/caution/unknown en rutas completas;
- evaluación de trayectos con obstáculo entre dos extremos;
- comparación sobre el mismo mapa sin usar ground truth online;
- salida JSON reproducible y rechazo de ausencia completa de
  observaciones como condición segura.

No se ha probado ROS 2 ni Gazebo.

## Requisitos para Ubuntu e investigación posterior

1. Acoplar un proveedor de mapas LiDAR/Grid Map con alturas,
   varianzas y celdas no observadas.
2. Validar dinámica de suspensión, contactos y tracción
   de cuatro ruedas en Gazebo Harmonic.
3. Implementar evaluación de colisiones con malla real del
   chasis, bandas de rodadura y barrido continuo/adaptativo.
4. Generar primitivas de movimiento skid-steering ejecutables
   y verificar control y restricciones dinámicas.
5. Integrar el evaluador con un planificador Nav2 que preserve
   la orientación theta, sin asumir que un coste 2D es suficiente.
6. Comparar M0-M3 usando las mismas observaciones y referencias
   independientes para el cálculo de métricas, con repeticiones
   y análisis estadístico.

Esta entrega es un prototipo de investigación reproducible,
NO evidencia de transitabilidad física.


## Sensibilidad a la resolución del mapa

La misma depresión sintética de radios 0.65 x 0.45 m y profundidad
0.40 m puede producir clasificaciones distintas según la resolución
de la cuadrícula observada. Al pasar de 32 a 64 intervalos por lado
sobre una región de 8 m, la interpolación de alturas conserva mejor
la pendiente pronunciada próxima al borde.

La prueba automatizada compara expresamente ambas resoluciones,
manteniendo geometría real, muestreo de ruta, criterio de pendiente,
orientaciones y niveles de ruido fijos. El cribado puede dejar de
detectar una condición geométrica que sí aparece a mayor resolución.
No interpretar esto como un falso negativo físico cuantificado
sin disponer primero de un criterio independiente de contacto.

Esto plantea un parámetro experimental adicional: estudiar cómo
la discretización espacial del mapa, la precisión de elevación y
la densidad de muestras de trayectorias afectan simultáneamente
la sensibilidad y los costes computacionales.

En particular, un bache negativo no es automáticamente inseguro
ni queda siempre detectado por el modelo planar de cuatro puntos.
Una cavidad entre ruedas puede presentar un despeje de chasis
suficiente, una incompatibilidad de apoyo no capturada por el
modelo o sencillamente una condición fuera de las muestras.
La evaluación física con Gazebo y posteriormente evidencia
experimental es necesaria para interpretar correctamente cada caso.
