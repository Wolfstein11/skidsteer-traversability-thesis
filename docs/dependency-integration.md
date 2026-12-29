# Dependencias externas y estrategia de integración

| Manifiesto | Proyectos | Función | Estado |
|---|---|---|---|
| `config/external.repos` | ANYbotics/grid_map (jazzy), leggedrobotics/elevation_mapping_cupy (ros2), SirErico/nav2_gridmap_traversability_layer (main) | Mapas y baseline de transitabilidad | Preparados, sin compilar |
| `config/navigation2-source.repos` | ros-navigation/navigation2 (jazzy) | Nav2 desde fuentes, bajo demanda | Opcional |
| `config/reference.repos` | KroNton/skidbot-robot (master), ricardodeazambuja/WildSeed (main) | Modelos y escenarios de referencia | Preparados, sin evaluar |

Para empezar en Ubuntu, instalar Nav2 desde paquetes binarios Jazzy cuando sea posible; compilar fuentes solo si se necesita modificar un paquete.

Las versiones de los manifiestos son nombres de ramas, por lo que **no son reproducibles de forma estricta hasta fijar SHAs concretos**. Registrar `git rev-parse HEAD` de cada dependencia después de validar su integración.

No copiar código de otros proyectos sin revisar licencias. WildSeed declara licencia AGPL-3.0: analizar obligaciones si se integra su código. Verificar licencia de Skidbot antes de reutilizar fuentes. CuPy requiere una revisión separada de GPU/CUDA.
