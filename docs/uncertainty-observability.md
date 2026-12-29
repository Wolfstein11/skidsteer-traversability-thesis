# Incertidumbre y observabilidad — iteración M3 preparatoria

**Estado:** prototipo reproducible en Python estándar. No utiliza
LiDAR real ni imágenes de profundidad, no implementa oclusión por
raycasting y todavía NO se ha validado en ROS 2 / Gazebo Harmonic.

El objetivo es estudiar cómo la ausencia de observaciones y una
dispersión hipotética de elevación modifican la clasificación de
configuraciones del vehículo. Los resultados son **cribados
geométricos**, no decisiones de seguridad operacional.

## Contratos y separación de información

El módulo src/traversability_core/uncertainty.py proporciona:

- HeightEstimate(mean_m, sigma_m): estimación de altura y desviación
  típica no negativa en metros.
- ObservedGrid: matriz de HeightEstimate o None por celda. None
  significa estrictamente *no observada* o fuera de cobertura.
- SyntheticObservationConfig y make_synthetic_observations: generador
  de mapas de observación a partir del escenario analítico, SOLO
  para experimentos sintéticos controlados.
- EnvelopeConfig(k_sigma): define un margen por celda de
  mean +/- k_sigma * sigma, con k_sigma=2 por defecto.
- screen_uncertain_pose: calcula límites inferiores y superiores
  de indicadores geométricos sobre las observaciones disponibles.

La simulación sintética accede al escenario verdadero únicamente
para **generar mediciones artificiales**. El evaluador recibe
ObservedGrid y no recibe TerrainField, centros de baches ni etiquetas
de referencia. El programa experimental conserva la configuración
del escenario en su reporte para trazabilidad, no como dato que
pueda consultar el evaluador.

## Modelo de observación (simplificado)

1. Se toma la rejilla uniforme del generador del PR #2.
2. Se seleccionan puntos dentro de un círculo de alcance R,
   con posición del sensor y ángulo horizontal de visión FoV.
3. Cada punto elegible se descarta de forma independiente con
   probabilidad dropout_probability.
4. A cada altura restante se suma ruido gaussiano independiente
   con desviación típica noise_sigma_m, y se guarda ese sigma.

Los generadores aleatorios utilizan semillas separadas para la
geometría y el sensor, de modo que se pueden aislar sus efectos.

**Esto NO simula oclusión física**: un punto dentro del cono
de observación permanece geométricamente visible aunque otro
obstáculo pudiera bloquearlo. Tampoco incorpora error de distancia
sistemático, resolución angular de rayos, retorno sobre superficies
reflectantes, correlaciones espaciales, dinámica del sensor ni
pérdida de registro/pose. Estos modelos requieren futuras
pruebas en Gazebo y datos experimentales.

## Interpolación espacial y tratamiento de unknown

La rejilla se interpola bilinealmente. Para pesos no nulos wi:

    mean = sum(wi * mean_i)
    sigma_conservative = sum(wi * sigma_i)

La combinación lineal de desviaciones típicas se usa como
**margen conservador**, sin suponer que los errores de celdas
vecinas sean independientes. La desviación resultante no es
necesariamente la desviación típica exacta de la interpolación.

Si una de las celdas con peso no nulo es None, la muestra
interpolada es None. En un borde exacto, las celdas de peso
cero no vuelven desconocida una observación válida.

No se sustituye nunca None por z=0 ni por elevación inferida.

## Bandas de incertidumbre y criterios geométricos

Para cada altura observada, el intervalo es:

    [h_i - k*sigma_i, h_i + k*sigma_i]

El ajuste lineal de plano por cuatro ruedas y su residual
de no coplanaridad (véase docs/geometric-screening.md)
son funciones lineales de esas alturas. Mediante aritmética
de intervalos se estiman límites del residual absoluto.

La pendiente de soporte se acota por intervalos de los
gradientes longitudinal y lateral; se emplea atan(hypot(...)).
La cota superior puede ser conservadora al ignorar
correlaciones entre gradientes.

La altura del plano inferior del chasis se expresa como
combinación lineal de las cuatro alturas de rueda.
Para cada punto muestreado bajo el chasis se resta el
intervalo de elevación de terreno y se obtiene un intervalo
de despeje. La mínima holgura discreta está acotada
por el mínimo de los límites de los intervalos individuales.

El modo rigid/suspended reutiliza las **tolerancias puramente
geométricas** del PR #3. NO calcula fuerzas de suspensión,
contacto, deslizamiento ni equilibrio del cuerpo en 3D.

## Interpretación precisa de las cuatro categorías

- **unsafe**: al menos un umbral geométrico es violado para
  TODOS los valores dentro de los intervalos considerados.
- **caution**: con todas las muestras requeridas disponibles,
  existe al menos una violación POSIBLE dentro de las bandas,
  pero ninguna se ha confirmado para todos sus valores.
- **unknown**: falta una altura de rueda o parte de la huella
  del chasis y NO se ha confirmado un peligro geométrico.
- **safe**: todas las muestras requeridas están disponibles
  y las bandas definidas no violan los umbrales del cribado.

La precedencia es: peligro geométrico confirmado > región
no observada > peligro posible > sin incumplimiento detectado.

**Estas etiquetas no son probabilidades calibradas.**
En particular, k=2 no implica que la configuración sea segura
con un 95 % de confianza. La cobertura conjunta de múltiples
muestras puede ser mucho menor, el modelo puede estar
sesgado y ni siquiera se conocen necesariamente las
distribuciones reales de errores. Además, las cotas solo
incluyen puntos de la retícula y el modelo de chasis es
aproximado. No interpretar safe como autorización de marcha.

## Ejecutar desde Windows (sin ROS 2)

Requisito: Python 3.10+ y repositorio situado en la rama de este PR.

~~~powershell
python -m unittest discover -s tests -v
python scripts/simulate_uncertainty.py --terrain-seed 42 --sensor-seed 1337 --cells 128 --count 3 --mode both --output generated/m3_42.json
~~~

Para comprobar el efecto de perder observaciones:

~~~powershell
python scripts/simulate_uncertainty.py --count 0 --fov-deg 360 --range-m 20 --dropout 0 --noise-sigma-m 0 --mode both --output generated/m3_full.json
python scripts/simulate_uncertainty.py --count 0 --fov-deg 360 --range-m 20 --dropout 1 --noise-sigma-m 0 --mode both --output generated/m3_unknown.json
~~~

Para variar solamente el margen de incertidumbre:

~~~powershell
python scripts/simulate_uncertainty.py --k-sigma 0 --output generated/m3_k0.json
python scripts/simulate_uncertainty.py --k-sigma 2 --output generated/m3_k2.json
~~~

Para ensayar junto a una depresión con los mismos datos del terreno:

~~~powershell
python scripts/simulate_uncertainty.py --first-basin --range-m 10 --fov-deg 360 --dropout 0 --output generated/m3_first_basin.json
~~~

El JSON incluye semillas, configuración, porcentaje de cobertura
de la rejilla, poses y razones geométricas de cada categoría.
La carpeta generated/ está excluida de Git.

## Matriz propuesta para trabajos científicos posteriores

| Eje | Valores iniciales exploratorios | Nota |
|---|---|---|
| Repetición | 20 semillas por escenario | No hay resultados aún |
| Error de altura | 0, 0.005, 0.01, 0.02 m | Hipótesis, no calibración |
| Dropout | 0, 0.05, 0.20, 0.50 | Independiente por celda |
| FoV | 90, 180, 360 grados | Sin oclusión real |
| Modo | rigid, suspended | Solo tolerancia geométrica |
| Margen | k=0,1,2,3 | No equivale a probabilidad |

Indicadores a registrar cuando haya evidencia:
tasa de resultados unknown/caution/unsafe, falsos negativos,
error en elevación, error de clasificación frente a un
criterio independiente, cobertura y tiempo de cómputo.

Para resultados publicables, la referencia de seguridad debe
apoyarse en simulación/contacto supervisado o datos
experimentales; no basta con comparar un cribado con el mismo
oráculo analítico que lo genera. Se requieren además análisis
de sensibilidad, intervalos de confianza empíricos y revisión
bibliográfica de soluciones comparables.

## Qué requiere Ubuntu

- Gazebo Harmonic con LiDAR 3D y cámaras de profundidad.
- Raycasting y geometría de oclusiones físicas reales.
- Conversión de ROS 2/Grid Map a alturas, varianzas y unknown.
- Estimación y calibración de sesgos, ruido y correlaciones.
- Validación con los modelos rígido y suspendido sobre los
  mismos terrenos y rutas, incluyendo colisiones/contactos.
- Integración con Nav2 de costes/estados desconocidos.

**Dependencias entre PR:** PR #2 -> PR #3 -> este PR.
El PR #1 del robot permanece independiente.
