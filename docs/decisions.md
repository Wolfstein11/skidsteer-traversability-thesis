# Registro de decisiones

| Fecha | Decisión | Justificación | Estado |
|---|---|---|---|
| 2026-12-26 | Repo público solicitado bajo Wolfstein11 | Desarrollo abierto de tesis | Pendiente de conexión y publicación |
| 2026-12-26 | Reutilizar ROS 2 Jazzy + Gazebo Harmonic | Compatibilidad con Ubuntu 24.04 | Candidato, no probado |
| 2026-12-26 | Dependencias externas por vcs manifests | Evita forks innecesarios y facilita actualizaciones | Preparado |
| 2026-12-26 | Mantener modelo planar como baseline | Continúa el artículo publicado | Acordado conceptualmente |
| 2026-12-26 | Estudiar suspensión pasiva 1GDL/rueda | Uso futuro en terrenos irregulares | Propuesto; mecánica por definir |


## Decisiones de la iteración geométrica (2026-12-29)

- Desarrollar una referencia geométrica pura Python sobre el PR #2,
  manteniendo la rama del robot PR #1 independiente.
- Reportar unknown de manera explícita cuando falta elevación bajo
  rueda o chasis, sin imputar suelo plano.
- Mantener tres categorías: safe = no violación detectada en el
  muestreo; unsafe = violación conocida; unknown = evidencia insuficiente.
- No equiparar el margen vertical de la suspensión a contacto físico
  comprobado. Las fuerzas y la compatibilidad con Gazebo siguen pendientes.
- Separar GroundTruthSurface (oráculo de evaluación experimental)
  de ElevationGrid (adaptador para datos percibidos).
- No fusionar o reportar seguridad operativa basándose exclusivamente
  en las pruebas geométricas Python.
