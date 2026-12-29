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
