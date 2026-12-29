# Roadmap propuesto

- [ ] Confirmar la cuenta `Wolfstein11` y crear repo público.
- [ ] Seleccionar licencia para código propio; registrar licencias de dependencias.
- [ ] Prueba Python de geometría (incluida, sin ROS).
- [ ] Modelo skid-steering rigid en Gazebo Harmonic.
- [ ] Baseline ROS 2 Jazzy + Nav2 en terreno plano.
- [ ] Terreno con depresiones de geometría conocida y sensor 3D.
- [ ] Mapas de elevación y desconocido (Grid Map / CuPy).
- [ ] Baseline transitabilidad pendiente/rugosidad.
- [ ] Modelo propio de apoyos, despeje, pose e incertidumbre.
- [ ] Comparación M0 ocupación / M1 geométrica / M2 vehículo / M3 incertidumbre.
- [ ] Comparación rígido vs. suspensión pasiva, sin sobre-interpretar física.
- [ ] Ensayos reproducibles, ablation, análisis estadístico y trabajo académico.


## Iteración paralela: generador de terrenos (diciembre 2026)

- [x] Generación determinista de depresiones elípticas con semilla y cotas configurables.
- [x] Elevación analítica z(x,y), etiquetado de baches y CSV ground truth.
- [x] Imagen PNG grayscale 8 bits y plantillas de mundo/modelo SDF.
- [x] Pruebas Python independientes de ROS 2 y documentación de ejecución en Windows.
- [ ] Validar visual, escala, orientación y colisiones del heightmap en Gazebo Harmonic.
- [ ] Integrar mundos sintéticos con robot rígido y suspendido.
- [ ] Añadir oclusiones simuladas y percepción para evaluar incertidumbre.

Este trabajo está en la rama feature/procedural-terrain-ground-truth,
independiente de la rama del modelo robótico.


## Iteración: primer filtro geométrico de transitabilidad

- [x] Plano de apoyo mínimo-cuadrático para cuatro ruedas fijas.
- [x] Medición del residuo de no coplanaridad.
- [x] Aproximación del despeje del chasis mediante puntos muestreados.
- [x] Comparación de orientaciones, modo rígido y margen de recorrido suspendido.
- [x] Adaptadores de oráculo analítico y cuadrícula de elevación con celdas unknown.
- [x] Pruebas unitarias y comando reproducible en Python sin ROS 2.
- [ ] Verificar el resultado contra contactos y alturas reales de Gazebo.
- [ ] Sustituir oráculo por mapas obtenidos de sensores.
- [ ] Añadir incertidumbre, probabilidades y límites de observación.
- [ ] Evaluar trayectorias completas, no solo una pose.
- [ ] Contrastar el filtro geométrico con el estado del arte y los baselines M0-M3.

El desarrollo está encadenado a la rama del generador de terreno:
feature/geometric-traversability-baseline depende de
feature/procedural-terrain-ground-truth. La documentación completa se
encuentra en docs/geometric-screening.md.


## Iteración 4: incertidumbre y observabilidad sintéticas (diciembre 2026)

- [x] Contrato de elevación con media, dispersión y estado no observado.
- [x] Cuadrícula parcial con interpolación que no inventa mediciones faltantes.
- [x] Cobertura sintética de sensor mediante rango y campo de visión.
- [x] Ruido gaussiano reproducible y pérdida independiente de lecturas.
- [x] Bandas exploratorias k*sigma y acotación geométrica por intervalos.
- [x] Cribado con unsafe / caution / unknown / safe y razones.
- [x] Comparación de modos rígido/suspendido desde una CLI reproducible.
- [x] Pruebas unitarias y documentación sin dependencia de ROS 2.
- [ ] Añadir oclusión física basada en raycasting; NO implementada.
- [ ] Incorporar modelos de sesgo y errores de sensor correlacionados.
- [ ] Calibrar estadísticamente sigma y evaluar cobertura real de las bandas.
- [ ] Integrar mediciones de LiDAR y Grid Map desde ROS 2.
- [ ] Evaluar trayectorias completas con incertidumbre y Nav2.
- [ ] Contrastar umbrales geométricos con contactos y dinámica de Gazebo.

**Dependencia de ramas:** PR #2 -> PR #3 -> PR #4. Los
resultados existentes son geométricos y exploratorios, no
validación física ni prueba de seguridad.


## Iteración 5 — evaluación geométrica de trayectorias

- [x] Definir trayectorias por waypoints Pose2D con nombres únicos.
- [x] Muestrear traslación, giro más corto y movimiento máximo de esquina.
- [x] Incluir giros sobre el sitio y limitar presupuesto de muestras.
- [x] Evaluar cada pose sobre el mismo mapa observado y k*sigma.
- [x] Agregar unsafe/unknown/caution/safe, causas, distancias y despejes.
- [x] Comparar rutas predefinidas y ambas variantes geométricas del robot.
- [x] CLI reproducible JSON y pruebas Python de rutas/semántica.
- [ ] Verificar colisiones continuas y recorrido de volúmenes reales.
- [ ] Validar factibilidad diferencial/skid-steering y dinámica de giros.
- [ ] Integrar planificador Nav2 consciente de orientación.
- [ ] Validar SLAM/percepción, contacto y suspensión en Gazebo.
- [ ] Comparar M0-M3 con estadísticas sobre datos independientes.

**Dependencias Git:** PR #2 -> #3 -> #4 -> #5.
El PR #1 modela robot y suspensión independientemente.
Categoría safe es solamente cribado geométrico discreto.
