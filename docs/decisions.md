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


## Decisiones sobre observabilidad (2026-12-29)

- M3 se construye a partir de la rama geométrica del PR #3,
  preservando la trazabilidad de los PR #2 y #1.
- Se introduce HeightEstimate(mean,sigma) y None para
  observaciones ausentes; no se imputa terreno plano.
- El generador puede utilizar ground truth solo para
  SIMULAR mediciones; el evaluador consume ObservedGrid.
- Un margen k*sigma no se presenta como intervalo de confianza
  conjunto o probabilidad calibrada de seguridad.
- Se distinguen peligro geométrico definido, posible,
  información insuficiente y umbrales no violados en muestras.
- La cobertura rango/FoV + dropout es sintética; la oclusión real
  por raycasting y la dinámica rueda-suelo siguen pendientes.


## Decisiones de evaluación de trayectorias (2026-12-29)

- Mantener PR #5 encadenado a PR #4 y la cadena #2/#3.
- Admitir movimientos por waypoints y giros in-place, sin declarar que
  interpolación lineal SE2 garantice factibilidad dinámica.
- Limitar el desplazamiento entre poses incluyendo una cota
  de movimiento del borde exterior del chasis.
- Mantener la precedencia unsafe > unknown > caution > safe; una
  violación conocida en cualquier punto invalida la ruta muestreada.
- No elegir ruta de manera automática: falta comprobación continua
  de colisiones, localización, control y calibración de la incertidumbre.
- Comparar rutas contra exactamente el mismo mapa de observaciones,
  sin filtrar ground truth al evaluador.
