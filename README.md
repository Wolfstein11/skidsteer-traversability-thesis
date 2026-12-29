# Skid-Steer Terrain Traversability — tesis de maestría

> **Estado:** esqueleto inicial. Sin integración ROS 2 probada ni validación física. Repositorio previsto: `Wolfstein11/skidsteer-traversability-thesis`.

Investigación sobre **evaluación de transitabilidad dependiente de pose e incertidumbre** para un robot móvil de **cuatro ruedas fijas, skid-steering**, ante depresiones y terreno irregular. Construye sobre nuestra formulación cinemática publicada, sin confundir un modelo matemático nominal con comportamiento físico rueda-suelo.

## Principio de diseño

- **Reutilizar** ROS 2 Jazzy, Navigation2, Gazebo Harmonic, Grid Map y Elevation Mapping donde sea posible.
- **Aportación propia candidata:** evaluar obstáculos negativos, contacto/despeje de ruedas y chasis, pose `(x,y,theta)` e incertidumbre; novedad aún pendiente de contrastar bibliográficamente.
- **Comparar** con baselines de ocupación y de transitabilidad geométrica. No interpretar `unknown` como seguro.
- **No mezclar** licencias ni copiar fuentes externas dentro del historial del repo.

## Estructura

```text
config/                       manifiestos vcstool de dependencias externas
src/traversability_core/      prototipo matemático puro Python (sin ROS)
tests/                        comprobaciones geométricas básicas
docs/                         arquitectura, hoja de ruta y decisiones
scripts/                      importación de dependencias y publicación en GitHub
ros2_ws/src/                  espacio reservado para paquetes ROS 2 propios
.github/workflows/            CI para la parte Python
```

## Prueba inicial (sin ROS)

```bash
python -m unittest discover -s tests -v
```

Se incluyen únicamente transformaciones geométricas de las cuatro posiciones de rueda: **no** constituyen todavía un evaluador de seguridad ni un modelo de suspensión.

## Preparar ROS 2 en Ubuntu 24.04

Instalar primero ROS 2 Jazzy y herramientas de compilación siguiendo las guías oficiales. Después:

```bash
sudo apt install python3-vcstool python3-colcon-common-extensions
./scripts/import_dependencies.sh
```

El script importa código externo al árbol local `ros2_ws/src/`, pero estas carpetas están ignoradas por Git. Las versiones y ramas deben fijarse tras el primer ensayo de compatibilidad. **Elevation Mapping CuPy** requiere estudio específico de CUDA/CuPy; no ejecutar toda la pila simultáneamente sin resolver dependencias.

Para estudiar robots y generadores de escenarios sin incorporarlos como código propio:

```bash
./scripts/import_dependencies.sh references
```

### Dependencias iniciales

| Uso | Proyecto | Incorporación prevista |
|---|---|---|
| Navegación | [Navigation2](https://github.com/ros-navigation/navigation2) | preferentemente paquetes apt de Jazzy; fuentes bajo demanda |
| Mapas multicapa | [ANYbotics/grid_map](https://github.com/ANYbotics/grid_map) | `config/external.repos` |
| Elevación | [leggedrobotics/elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy) | `config/external.repos`, requiere validar GPU |
| Capa de transitabilidad Nav2 | [SirErico/nav2_gridmap_traversability_layer](https://github.com/SirErico/nav2_gridmap_traversability_layer) | `config/external.repos`, baseline |
| Robot skid-steering | [KroNton/skidbot-robot](https://github.com/KroNton/skidbot-robot) | referencia, no base copiada automáticamente |
| Escenarios | [ricardodeazambuja/WildSeed](https://github.com/ricardodeazambuja/WildSeed) | referencia, revisar AGPL-3.0 |

Los proyectos anteriores **no se han probado juntos**. No vendorizamos ni declaramos autoría del código ajeno.

## Publicación en el repositorio YA CREADO

El repositorio público existe en [`Wolfstein11/skidsteer-traversability-thesis`](https://github.com/Wolfstein11/skidsteer-traversability-thesis). Se prepararon dos scripts de publicación que **comprueban la identidad `Wolfstein11`**, clonan la rama principal y no modifican un repositorio que contenga archivos diferentes del `README.md` inicial.

- **Windows / PowerShell:** `./scripts/publish_existing_repo.ps1`
- **Ubuntu / Bash:** `bash ./scripts/publish_existing_repo.sh`

Antes de ejecutarlos, instalar Git y GitHub CLI y autenticar `gh auth login` como `Wolfstein11`. Verificar con `gh api user --jq .login`. Las herramientas clonan temporalmente el repo, incorporan este scaffold, generan un commit y hacen `git push` a `main`; los scripts se interrumpen ante permisos insuficientes o cambios inesperados.

Los scripts antiguos `create_public_repo.*` se han descartado de este paquete: **no hay que crear un repositorio nuevo**. Las dependencias externas siguen definidas con `vcstool` y no se incluyen como forks ni como código redistribuido.

## Publicación científica y ética

- Mantener citas y atribución de métodos/paquetes.
- No subir PDF editorial del artículo ni material institucional de terceros sin comprobar derechos.
- Resultados y cifras de ejemplo deben etiquetarse como hipotéticos hasta realizar ensayos.
- **Licencia del código propio: pendiente de decisión del titular.** La visibilidad pública no equivale a una licencia de reutilización.


## Escenarios de terreno con ground truth (rama feature)

El generador Python en src/traversability_core/terrain.py permite crear
terrenos sintéticos reproducibles con baches elípticos y su referencia
geométrica métrica sin depender de ROS 2. Para ejecutarlo desde Windows:

~~~powershell
python scripts/generate_terrain.py --output generated/terrain_42 --seed 42 --cells 256 --count 5
python -m unittest discover -s tests -v
~~~

La salida incluye ground_truth.csv, metadata.json, heightmap.png y una
plantilla SDF. La carga de Gazebo y la concordancia física de su heightmap
**siguen pendientes de prueba en Ubuntu**. Consulte
[docs/terrain-generator.md](docs/terrain-generator.md).


## Baseline geométrico de transitabilidad (PR encadenado)

La rama feature/geometric-traversability-baseline incorpora el filtro
experimental de cuatro apoyos, holgura bajo chasis, orientación y
regiones desconocidas mediante el módulo Python
src/traversability_core/screening.py. Usa los escenarios generados
por el PR #2, pero también admite una cuadrícula de elevación con
celdas desconocidas sin acceder al ground truth.

Prueba reproducible desde Windows, sin ROS 2:

~~~powershell
python -m unittest discover -s tests -v
python scripts/screen_terrain.py --seed 42 --count 3 --mode both --headings "0,30,45,60,90"
~~~

Consultar docs/geometric-screening.md. **IMPORTANTE:** la categoría
safe solo indica que no se superaron los umbrales geométricos en los
puntos consultados; no garantiza navegación segura. La suspensión
sigue siendo aproximada y Gazebo no está validado.


## Iteración M3 — mediciones incompletas e incertidumbre (rama feature)

La rama feature/terrain-uncertainty-observability incorpora un primer
prototipo de observabilidad y márgenes de incertidumbre. Genera una
cuadrícula de elevaciones con rango, campo de visión, pérdidas de
lecturas y ruido reproducibles; el cribado usa esa cuadrícula observada
y **no** recibe directamente el ground truth del escenario.

Distingue cuatro resultados: unsafe (violación geométrica definida
en las bandas), caution (violación posible), unknown (faltan datos)
y safe (solo pasa los umbrales muestreados bajo las bandas asumidas,
NO equivale a desplazamiento físicamente seguro).

Experimento reproducible desde Windows:

~~~powershell
python -m unittest discover -s tests -v
python scripts/simulate_uncertainty.py --terrain-seed 42 --sensor-seed 1337 --cells 128 --mode both
~~~

Leer [docs/uncertainty-observability.md](docs/uncertainty-observability.md).
Las bandas k*sigma son hipótesis exploratorias, **no** intervalos
con confianza probabilística calibrada. Todavía NO hay raycasting,
oclusiones reales, navegación ni pruebas ROS 2/Gazebo. Esta rama
depende de los PR #2 y #3; el PR #1 permanece independiente.


## Iteración 5 — rutas discretizadas (rama feature)

El módulo src/traversability_core/trajectory.py interpola hitos Pose2D
del robot skid-steering, controla el desplazamiento traslacional y
angular entre muestras y agrega los resultados geométricos con
incertidumbre para una ruta completa.

- Resultados por tramo y ruta: safe/caution/unknown/unsafe, peligros,
  posiciones con falta de observación y cotas de holgura.
- Se mantiene el mismo mapa de observaciones para comparar rutas
  predefinidas, sin dar al evaluador acceso al ground truth.
- No se selecciona ninguna ruta automáticamente ni se declara que un
  resultado safe garantice una maniobra físicamente ejecutable.
- El muestreo discreto NO reemplaza un chequeo continuo de colisiones.

Desde Windows, sin ROS 2:

~~~powershell
python -m unittest discover -s tests -v
python scripts/compare_trajectories.py --cells 64 --mode both
~~~

Guía: [docs/trajectory-screening.md](docs/trajectory-screening.md).
La rama feature/trajectory-geometric-screening depende de los
PR #2 -> #3 -> #4; PR #1 sigue aislado hasta Gazebo.
