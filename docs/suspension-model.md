# Suspensión pasiva: formulación conceptual

## Modelos iniciales

- **Rígido:** cuatro ruedas con articulaciones de giro; el eje de cada rueda tiene posición fija respecto al chasis.
- **Suspendido:** cuatro articulaciones prismáticas verticales (una por rueda), cada una con portador y rueda giratoria.

En la variante suspendida el centro de rueda `i`, expresado en el chasis, tiene posición nominal:

```text
p_i = (signo_x * a, signo_y * b, -d + q_i)
```

con `a=0.22 m`, `b=0.19 m`, `d=0.12 m`, `|q_i|<=0.03 m` como valores ilustrativos. La cinemática espacial debe emplear además la orientación 3D del chasis.

## Resorte y amortiguador

Modelo idealizado: `F_i=-k(q_i-q_ref)-c*dq_i/dt`. Parámetros de partida en Xacro: `k=1500 N/m`, `c=35 N s/m`, `q_ref=0`.

**No son parámetros calibrados.** El modelo publicado de cinemática planar no modela apoyo dinámico ni deslizamiento rueda-suelo. La simulación SDF debe confirmar que los resortes se convierten correctamente y que existe estabilidad física del sistema.

Esta suspensión prismática es un primer modelo computacional; podría sustituirse por un brazo oscilante en el diseño real, sin cambiar necesariamente el número de grados de libertad.
