# Hoja de ruta — actualización de diciembre de 2026

## Fase 0: repositorio e investigación base
- [x] Repositorio público Wolfstein11/skidsteer-traversability-thesis.
- [x] Acceso de escritura desde la conexión GitHub de Wolfstein11.
- [x] Manifiestos vcstool separados y rastreados en Git.
- [x] Geometría Python plana y pruebas iniciales en GitHub Actions.
- [ ] Elegir licencia para código propio.

## Fase 1: robot y simulación inicial
- [x] Preparar paquete ROS 2 `skidsteer_description` en rama de trabajo.
- [x] Escribir modelo Xacro con variantes rígida y suspensión vertical pasiva.
- [x] Escribir mundo SDF plano y lanzamiento para Gazebo.
- [x] Documentar protocolo de validación para Ubuntu.
- [ ] Ejecutar Xacro y verificar conversión SDF en ROS 2 Jazzy.
- [ ] Compilar paquete y ejecutar Gazebo Harmonic.
- [ ] Verificar giro, odometría, suspensión, contacto y estabilidad.
- [ ] Ajustar parámetros físicos y definir mecánica de suspensión definitiva.

## Fase 2: percepción y navegación
- [ ] Sensores LiDAR/IMU/encoders, puentes ROS-Gazebo.
- [ ] Nav2 y localización sobre terreno plano.
- [ ] Depresiones de geometría conocida.
- [ ] Integrar Grid Map y Elevation Mapping CuPy.
- [ ] Baseline geométrico de transitabilidad.

## Fase 3: contribución científica
- [ ] Modelo propio de apoyo, despeje, pose e incertidumbre.
- [ ] Detección y observabilidad de obstáculos negativos.
- [ ] Comparativas M0-M3 y rígido/suspendido.
- [ ] Experimentos reproducibles y análisis estadístico.

**Nota:** archivos escritos no equivalen a compilación ni validación física.
