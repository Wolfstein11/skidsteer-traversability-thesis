# Arquitectura conceptual

```text
Gazebo Harmonic (robot de cuatro ruedas, sensores, terreno)
       | LiDAR / IMU / cámara / encoders
       v
Localización / SLAM  -----> pose y covarianza
       |
       v
Elevation Mapping + Grid Map ---> elevación, varianza y regiones desconocidas
       |
       v
NÚCLEO PROPIO: evaluación de transitabilidad dependiente de pose
  - contacto y despeje rueda/chasis
  - obstáculos negativos y oclusión
  - penalizaciones e incertidumbre
  - restricciones críticas no compensables
       |
       v
Nav2 (baseline 2D; posteriormente planificador consciente de orientación)
       |
       v
Control diferencial nominal (skid-steering) + supervisión
```

## Decisiones aún abiertas

1. **Base robótica:** usar Skidbot únicamente como referencia mientras comprobamos licencia, estado y adecuación. Modelo propio conforme a la geometría necesaria.
2. **Suspensión:** simular configuración rígida como baseline y opcional suspensión pasiva por rueda (1 GDL), inicialmente prismática. La amortiguación es dinámica, no parte del modelo cinemático publicado.
3. **Mapa:** grid 2.5D, incluyendo estado desconocido, no inventar puntos al ocultarse el fondo de un bache.
4. **Dependencia de orientación:** una capa 2D de Nav2 es baseline, no representa en general `C(x,y,theta)`; estudiar evaluación por primitivas de State Lattice.
5. **Validación:** medir cobertura, precision/recall, misiones exitosas y incidentes; SLAM / integración numérica no es validación física de deslizamiento.
