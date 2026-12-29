# Generador reproducible de terrenos con obstáculos negativos

**Estado:** geometría sintética y exportación reproducible disponibles.
**No se ha probado todavía** la carga, orientación ni colisión física
del heightmap en Gazebo Harmonic.

## Fundamento científico

Se necesita una referencia geométrica conocida (*ground truth*) para medir
errores de detección de baches y de planificación. El generador emplea
depresiones elípticas con borde suave sobre un plano z=0 (z<0 en el bache).

Para cada depresión i:

    rho_i^2 = ((x-cx_i)/rx_i)^2 + ((y-cy_i)/ry_i)^2
    d_i(x,y) = depth_i * max(0,1-rho_i^2)^2
    z(x,y) = -max_i d_i(x,y)

La superficie analítica es continua y tiene pendiente cero en el borde.
No es un modelo geotécnico; tampoco representa vegetación, fricción,
oclusión o incertidumbre sensorial. Las depresiones generadas no se
solapan nominalmente y dejan un margen plano junto al borde del campo.

## Ejecutar desde Windows o Ubuntu (sin ROS 2)

Requisito: Python 3.10 o posterior. Desde la raíz del repositorio:

~~~powershell
python scripts/generate_terrain.py --output generated/terrain_42 --seed 42 --count 5 --cells 256 --size-m 12.8
python -m unittest discover -s tests -v
~~~

Escenario plano de referencia:

~~~powershell
python scripts/generate_terrain.py --output generated/flat --count 0 --cells 128
~~~

La opción --cells debe ser potencia de dos: 32, 64, 128, 256, etc. Una
configuración de 256 celdas produce una imagen de 257 x 257 píxeles.
Se pueden variar --min-depth-m, --max-depth-m, --min-radius-m,
--max-radius-m y --count. Con la misma semilla, configuración y versión
del algoritmo, el resultado es reproducible.

## Archivos de salida

    generated/terrain_42/
      metadata.json
      ground_truth.csv
      world.sdf
      thesis_terrain/
        heightmap.png
        model.sdf
        model.config

- metadata.json: configuración, posición, radio y profundidad de las
  depresiones, resolución del mapa y límites de cuantización.
- ground_truth.csv: fila, columna, x_m, y_m, z_m, depression_id. La etiqueta
  0 representa terreno plano; 1..N representa la depresión dominante.
- heightmap.png: escala de grises de 8 bits (cuantizada) para ensayar en
  Gazebo, **no** referencia métrica exacta.
- model.sdf, model.config y world.sdf: representación SDF candidata.

Coordenadas: x hacia la derecha, y hacia arriba, z hacia arriba. La
primera fila de imagen corresponde al borde +y, las columnas avanzan +x
y el origen está en el centro del campo. Los valores CSV se exportan
en metros con nueve decimales.

La cuantización de imagen tiene error ideal máximo de
max_depth/(2*255), documentado en metadata.json. Esta cota no
incluye interpolación, escala, orientación ni física de Gazebo.
La carpeta generated/ se mantiene fuera del control de versiones.

## Prueba de Gazebo Harmonic prevista en Ubuntu

Desde la raíz del repositorio:

~~~bash
python3 scripts/generate_terrain.py --output generated/terrain_42 --seed 42
export GZ_SIM_RESOURCE_PATH="$PWD/generated/terrain_42"
gz sdf -p generated/terrain_42/world.sdf > /tmp/terrain-expanded.sdf
gz sim -r generated/terrain_42/world.sdf
~~~

Comprobar de forma explícita:

1. Resolución del URI model://thesis_terrain y carga correcta del PNG.
2. Correspondencia de posición y profundidad con ground_truth.csv.
3. Presencia de colisiones donde hay terreno, no solo relieve visual.
4. Orientación de ejes del mapa y errores cerca de los bordes de un bache.
5. Integración con modelo rígido y suspendido de cuatro ruedas.

**No declarar equivalencia física SDF–CSV** hasta completar esta prueba.
Ver el protocolo del robot en docs/ubuntu-validation.md (PR separado).

## Escenarios de evaluación

- M0: terreno plano, calibración.
- M1: una depresión, detección y error de profundidad.
- M2: múltiples depresiones, planificación.
- M3: oclusión e incertidumbre, **todavía no implementadas**.

El ground truth se usará para medición independiente, nunca como
información privilegiada de entrada al algoritmo evaluado.
