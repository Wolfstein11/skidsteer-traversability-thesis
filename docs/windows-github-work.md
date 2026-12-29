# Trabajo preparado desde Windows y GitHub

Desde Windows se puede avanzar en control de versiones, documentación, geometría pura Python, pruebas CI, diseño de paquetes ROS 2 y archivos Xacro/SDF.

Se ha escrito el paquete `ros2_ws/src/skidsteer_description`, con un mundo plano, un lanzamiento Gazebo y dos variantes controladas mediante `suspension:=false|true`. Los parámetros de masa, geometría y suspensión son **provisionales**.

El código no implica que se haya instalado ROS 2 ni que los modelos se hayan ejecutado. El ciclo de validación en Ubuntu está detallado en [ubuntu-validation.md](ubuntu-validation.md).

## Manifiestos externos ya preparados

- `config/external.repos`: Grid Map, Elevation Mapping CuPy, capa de transitabilidad Nav2.
- `config/navigation2-source.repos`: fuentes de Navigation2 Jazzy, opcionales.
- `config/reference.repos`: Skidbot y WildSeed como repositorios de consulta.

No se importarán dependencias externas al repositorio principal: se mantienen fuera del seguimiento de Git.

## Próximas contribuciones de código independientes de ROS

- Extender pruebas de transformaciones de ruedas a pose 3D.
- Describir formalmente grados de libertad de los apoyos.
- Preparar generadores deterministas de baches con ground truth.
- Definir interfaces para mapa de elevación, incertidumbre y evaluador de transitabilidad.
- Escribir pruebas de comparación rígido/suspendido con criterios de éxito.

Se revisará primero la integridad del Xacro con una instalación de Jazzy antes de afirmar comportamiento dinámico correcto.
