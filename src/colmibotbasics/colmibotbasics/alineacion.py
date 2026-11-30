"""Geometría para alinear el robot frente a un marcador ArUco (sin ROS)."""
import math
from dataclasses import dataclass


@dataclass
class Plan:
    goal_f: float      # m: a dónde debe ir base_link (adelante)
    goal_l: float      # m: a dónde debe ir base_link (izquierda)
    goal_yaw: float    # rad: orientación final (relativa a la actual)
    distance: float    # m: distancia horizontal cámara-marcador medida
    facing: float      # rad: ángulo entre la cámara y la cara del marcador (0 = de frente)
    bearing: float     # rad: dirección del marcador desde la cámara (+ = izquierda)

    @property
    def offset(self):
        """Distancia que le falta recorrer a base_link."""
        return math.hypot(self.goal_f, self.goal_l)


def quaternion_axis_z(qx, qy, qz, qw):
    """Eje z (normal de la cara) de un marcador dado su cuaternión."""
    return (2 * (qx * qz + qy * qw),
            2 * (qy * qz - qx * qw),
            1 - 2 * (qx * qx + qy * qy))


def optical_to_base(x, y, z, camera_pitch):
    """Vector del frame óptico al plano horizontal del robot (F, L).

    camera_pitch: inclinación de la cámara hacia abajo (rad).
    """
    c, s = math.cos(camera_pitch), math.sin(camera_pitch)
    return z * c - y * s, -x


def plan_alignment(position, orientation, target_distance, camera_offset, camera_pitch):
    """Calcula a dónde ir para quedar de frente al marcador.

    position: (x, y, z) del marcador en el frame óptico (m).
    orientation: cuaternión (x, y, z, w) del marcador en el frame óptico.
    target_distance: distancia cámara-marcador deseada (m).
    camera_offset: distancia de base_link a la cámara, hacia adelante (m).
    camera_pitch: inclinación de la cámara hacia abajo (rad).
    """
    # Marcador (M) y normal de su cara (N, apunta hacia el robot) en base_link.
    mf, ml = optical_to_base(*position, camera_pitch)
    mf += camera_offset
    nf, nl = optical_to_base(*quaternion_axis_z(*orientation), camera_pitch)
    norm = math.hypot(nf, nl)
    nf, nl = nf / norm, nl / norm

    # Meta: sobre la línea que sale del marcador por su normal, a la distancia
    # deseada (más el desfase cámara-base_link), mirando hacia el marcador.
    reach = target_distance + camera_offset
    return Plan(
        goal_f=mf + nf * reach,
        goal_l=ml + nl * reach,
        goal_yaw=math.atan2(-nl, -nf),
        distance=mf - camera_offset,
        facing=math.atan2(-nl, -nf),
        bearing=math.atan2(ml, mf - camera_offset),
    )


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))
