# Evaluación geométrica preliminar de transitabilidad

**Estado:** implementado en Python estándar; su integración en ROS 2,
Gazebo y sensores todavía no se ha validado. Es un filtro geométrico
experimental, NO una certificación de transitabilidad física.

## Objetivo

Evaluar cómo la orientación de un robot de cuatro ruedas modifica las
alturas de apoyo y la distancia entre la cara inferior del chasis y un
terreno irregular. Esta versión calcula umbrales geométricos, no fuerzas
normales, deslizamiento ni equilibrio de una suspensión real.

## Fórmulas de referencia

Las alturas puntuales de contacto se consultan en orden FL, FR, RL, RR.
Con a = semidistancia longitudinal y b = semiancho entre ruedas:

    h_mean = (h_FL+h_FR+h_RL+h_RR)/4
    g_x = (h_FL+h_FR-h_RL-h_RR)/(4a)
    g_y = (h_FL+h_RL-h_FR-h_RR)/(4b)
    h_fit(x_body,y_body) = h_mean + g_x*x_body + g_y*y_body
    mismatch = max_i abs(h_i - h_fit(x_i,y_i))

Es el plano vertical de mínimos cuadrados ajustado a cuatro puntos,
no una solución completa de contacto rueda-suelo. La pendiente
aproximada del apoyo es atan(hypot(g_x,g_y)).

Para cada punto muestreado dentro de la huella del chasis:

    h_bottom = h_fit(x_body,y_body) + belly_clearance
    local_clearance = h_bottom - h_terrain(world_x,world_y)
    min_clearance = min(local_clearance)

Una retícula finita no garantiza que no existan obstáculos entre muestras.

## Modos comparativos

- Rigid: el residual de los cuatro apoyos se compara con una tolerancia
  geométrica configurable (5 mm nominales).
- Suspended: a esa tolerancia se le añade un recorrido vertical
  simétrico provisional (30 mm nominales por rueda). NO resuelve
  las fuerzas de resorte, carga, contacto o equilibrio del robot.

El chasis del ejemplo tiene dimensiones 0.56 x 0.34 m, radio de rueda
0.09 m y semiejes a=0.22, b=0.19 m, siguiendo el prototipo Xacro
todavía no validado del PR #1. La holgura nominal de 0.16 m es
exploratoria, no medida experimental.

## Significado estricto del resultado

- safe: las muestras conocidas no superan los límites del filtro
  **únicamente**. No equivale a navegación físicamente segura.
- unsafe: existe al menos una violación geométrica conocida.
- unknown: faltan mediciones y no se ha observado ya una violación.

Razones posibles:
- unknown_wheel_elevation: elevación desconocida en alguna rueda.
- unknown_chassis_footprint: faltan muestras de elevación bajo el chasis.
- four_point_height_mismatch: residual de apoyos superior al tolerado.
- slope_exceeded: pendiente del plano ajustado superior a la admitida.
- low_belly_clearance: insuficiente holgura de chasis en alguna muestra.

Una celda no observada es unknown: NUNCA se reemplaza por terreno plano
ni se clasifica como segura. Una violación conocida prevalece sobre
zonas desconocidas restantes.

## Fuentes de elevación separadas

GroundTruthSurface: conecta directamente con el generador analítico de
depresiones del PR #2. Es un **ORÁCULO EXPERIMENTAL**, usado solo para
obtener un baseline matemático idealizado y generar referencias.

ElevationGrid: contrato para mapas de altura con interpolación bilineal
y soporte de valores None (celdas desconocidas). La interpolación no
inventa alturas cuando falta una muestra contribuyente. En el futuro,
los datos sensoriales ocuparán esta interfaz.

**Prevenir fuga de ground truth:** el evaluador cuya precisión se mida
no debe tener acceso a GroundTruthSurface, etiquetas verdaderas de
depresiones ni metadatos de escenarios de evaluación. El oráculo sirve
solo para evaluar referencias fuera de la tubería de percepción real.
No se debe comparar un algoritmo con otro si uno recibe acceso
privilegiado a la geometría verdadera y el otro no.

## Ejecutar en Windows (Python 3.10+ y sin ROS 2)

Desde la raíz del repositorio:

~~~powershell
python -m unittest discover -s tests -v
python scripts/screen_terrain.py --seed 42 --count 3 --headings "0,30,45,60,90" --mode both --output generated/screening_42.json
python scripts/screen_terrain.py --seed 42 --count 3 --first-basin --mode both
~~~

El JSON generado incluye semilla, geometría del robot, configuraciones
de las poses, distancias de despeje y razones codificadas. La carpeta
generated/ está excluida de Git. Los ángulos de entrada están en
grados; Pose2D almacena radianes.

## Limitaciones relevantes para la tesis

1. Los contactos son puntos nominales, sin banda de rodadura ni
   deformación de neumático.
2. El chasis se representa por una cara inferior plana estimada,
   no por un sólido completo con masa y centro de gravedad.
3. El filtro de apoyo de la suspensión NO modela resortes, normales
   ni equilibrio dinámico; superar un umbral no garantiza contacto.
4. La retícula podría omitir un obstáculo entre dos muestras.
5. No hay incertidumbre, varianza, covarianza ni oclusión sensorial.
6. Las pendientes son una aproximación local; la pose real de cuerpo
   exige estimación espacial 6D para terrenos tridimensionales.
7. Se evalúa una pose aislada; falta evaluar envolvente barrida y
   trayectoria continua.
8. No se ha validado la coincidencia geométrica entre datos
   analíticos y colisiones de Gazebo Harmonic.

## Siguientes hitos

- Integración de las alturas observadas por LiDAR/Depth/SLAM en ElevationGrid.
- Mapas con ruido, observabilidad y celdas desconocidas explícitas.
- Evaluación de rutas y maniobras con un planificador orientado a estados.
- Comparación controlada M0 ocupación, M1 pendiente/rugosidad,
  M2 geometría vehicular y M3 incertidumbre, con métricas reproducibles.
- Ensayos con robot rígido/suspendido y datos de contacto reales del
  simulador, manteniendo separados los resultados de oráculo y los
  producidos a partir de percepción.

Esta iteración depende del generador del PR #2. El robot y Gazebo siguen
en desarrollo independiente en el PR #1.
