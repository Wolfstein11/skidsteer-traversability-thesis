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


## Implementación Python desacoplada (iteración de geometría)

La evolución inicial se mantiene separada de ROS 2:

    TerrainField (analítico) -- solo laboratorio --> GroundTruthSurface
    ElevationGrid (altura + unknown) -------------> ElevationSurface
                                                     |
    Pose2D + RobotGeometry + ScreeningConfig --------+
                                                     |
                                              screen_pose
                                              sweep_headings
                                                     |
                          safe/unsafe/unknown + razones + métricas

La futura tubería perceptual deberá producir ElevationGrid u otro
proveedor que implemente height_at(x,y)->float|None y no consultar
directamente TerrainField. Esto evita filtrar ground truth al
algoritmo que se pretende evaluar.

El evaluador solo es un cribado geométrico (puntos de contacto +
holgura de un plano inferior aproximado). No calcula fuerzas,
adhesión, slip, masa distribuida ni equilibrio de suspensión;
separar estos fenómenos de la cinemática del artículo es obligatorio.


## Iteración M3: datos observados vs oráculo

    TerrainField (solo simulador de medidas / ground truth offline)
             |
             v
    make_synthetic_observations(configuracion de sensor)
             |
             v
    ObservedGrid[HeightEstimate(mean,sigma) | None]
             |
             v
    screen_uncertain_pose(pose, geometria, screening, k_sigma)
             |
             v
    unsafe / caution / unknown / safe + métricas y razones

En la evaluación futura con sensores reales, la entrada ObservedGrid
se obtendrá del procesamiento de nube de puntos/mapas de elevación.
El evaluador no debe tener acceso a TerrainField ni a las
etiquetas de obstáculos usadas para medir el desempeño.

Las bandas son aproximaciones marginales y su acotación se limita a
los puntos muestreados. La transición de intervalos a inferencia
probabilística calibrada necesita estudiar correlaciones, sesgos,
oclusiones verdaderas y error de localización. Consultar
docs/uncertainty-observability.md.


## Iteración 5 — cribado de rutas

    ObservedGrid(mean,sigma,None) ---> screen_uncertain_pose
                                              ^
    WaypointPath(x,y,theta) -> sample_waypoint_path
                                              |
                                              v
                        screen_route (lista de evaluaciones por pose)
                                              |
                                              v
                RouteScreening: unsafe/unknown/caution/safe, razones

compare_routes utiliza exactamente el mismo proveedor de elevaciones
para todas las rutas comparadas; no ofrece una clasificación estadística
calibrada ni decide rutas óptimas. Las trayectorias discretas se
muestrean por traslación, variación angular y desplazamiento nominal
de la esquina más distante del chasis. Aún hacen falta
continuidad geométrica y verificación de restricciones dinámicas.

Consultar docs/trajectory-screening.md.
