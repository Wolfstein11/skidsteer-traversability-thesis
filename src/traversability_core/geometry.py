"""Geometría nominal planar de cuatro ruedas fijas (artículo de referencia).

Sistema móvil: +x hacia delante, +y hacia la izquierda.
Orden: 1 delantero-izquierdo; 2 delantero-derecho;
       3 trasero-izquierdo;   4 trasero-derecho.

No incorpora suspensión, pérdida de apoyo ni contacto físico.
"""
from dataclasses import dataclass
from math import cos, sin, isfinite

@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    theta: float  # radianes

@dataclass(frozen=True)
class RobotGeometry:
    a: float   # semidistancia longitudinal entre ejes [m]
    b: float   # semiancho entre ruedas [m]
    r: float   # radio nominal [m]

    def __post_init__(self) -> None:
        if any(not isfinite(v) or v <= 0.0 for v in (self.a, self.b, self.r)):
            raise ValueError("a, b y r deben ser números reales finitos y positivos")

    @property
    def wheel_centers_body(self) -> tuple[tuple[float, float], ...]:
        return ((self.a, self.b), (self.a, -self.b), (-self.a, self.b), (-self.a, -self.b))


def wheel_centers_world(geom: RobotGeometry, pose: Pose2D) -> tuple[tuple[float, float], ...]:
    """Proyecta posiciones (nominales) de rueda en el plano global."""
    if any(not isfinite(v) for v in (pose.x, pose.y, pose.theta)):
        raise ValueError("La pose debe contener números reales finitos")
    c, s = cos(pose.theta), sin(pose.theta)
    return tuple((pose.x + c * x - s * y, pose.y + s * x + c * y)
                 for x, y in geom.wheel_centers_body)
