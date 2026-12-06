"""Modèle géométrique du pantographe à 5 barres.

Convention (schéma cinématique) : A1 = origine, A5 = (l0, 0).
Tous les angles sont en radians, mesurés depuis l'axe x0.
q1 et q4 sont les angles moteurs, q2 et q3 les angles des barres l2 et l3.
Longueurs en mm.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Params:
    l0: float = 137.98
    l1: float = 80.0
    l2: float = 157.0
    l3: float = 147.0
    l4: float = 79.0
    # Décalage du crayon dans le repère de la barre l2 (À MESURER sur la maquette)
    pen_x: float = 0.0
    pen_y: float = 0.0


PARAMS = Params()


def _u(q):
    """Vecteur unitaire d'angle q."""
    return np.array([np.cos(q), np.sin(q)])


def _circle_intersection(c1, r1, c2, r2, sign):
    """Intersection de deux cercles ; sign = +1 / -1 choisit l'une des deux solutions.

    Le point est à gauche (+1) ou à droite (-1) de la direction c1 -> c2.
    """
    v = np.asarray(c2, float) - np.asarray(c1, float)
    d = np.linalg.norm(v)
    if d > r1 + r2 or d < abs(r1 - r2):
        raise ValueError("Configuration inatteignable (cercles sans intersection)")
    a = (r1**2 - r2**2 + d**2) / (2 * d)
    h = np.sqrt(max(r1**2 - a**2, 0.0))
    u = v / d
    return np.asarray(c1, float) + a * u + sign * h * np.array([-u[1], u[0]])


def mgd(q1, q4, p: Params = PARAMS, elbow: int = +1):
    """Modèle géométrique direct : (q1, q4) -> (A2, A3, A4).

    ``elbow=+1`` : A3 au-dessus de la droite A2-A4 (configuration du schéma).
    """
    A1 = np.zeros(2)
    A5 = np.array([p.l0, 0.0])
    A2 = A1 + p.l1 * _u(q1)
    A4 = A5 + p.l4 * _u(q4)
    A3 = _circle_intersection(A2, p.l2, A4, p.l3, elbow)
    return A2, A3, A4


def passive_angles(q1, q4, p: Params = PARAMS, elbow: int = +1):
    """Angles passifs (q2, q3) : directions de A2->A3 et A3->A4."""
    A2, A3, A4 = mgd(q1, q4, p, elbow)
    q2 = np.arctan2(*(A3 - A2)[::-1])
    q3 = np.arctan2(*(A4 - A3)[::-1])
    return q2, q3


def pen_position(q1, q4, p: Params = PARAMS, elbow: int = +1):
    """Position du crayon (solidaire de la barre l2, décalé par rapport à A3)."""
    _, A3, _ = mgd(q1, q4, p, elbow)
    q2, _ = passive_angles(q1, q4, p, elbow)
    R = np.array([[np.cos(q2), -np.sin(q2)], [np.sin(q2), np.cos(q2)]])
    return A3 + R @ np.array([p.pen_x, p.pen_y])


def mgi(A3, p: Params = PARAMS):
    """Modèle géométrique inverse du point A3 : A3 -> (q1, q4)."""
    A3 = np.asarray(A3, float)
    A1 = np.zeros(2)
    A5 = np.array([p.l0, 0.0])
    A2 = _circle_intersection(A1, p.l1, A3, p.l2, +1)
    A4 = _circle_intersection(A5, p.l4, A3, p.l3, -1)
    q1 = np.arctan2(*(A2 - A1)[::-1])
    q4 = np.arctan2(*(A4 - A5)[::-1])
    return q1, q4


def loop_residual(q1, q2, q3, q4, p: Params = PARAMS):
    """Équivalent de ``FonctionF`` MATLAB : fermeture de la boucle A1-A2-A3-A4-A5.

    Vaut [0, 0] si la configuration est géométriquement cohérente.
    """
    return np.array([
        p.l1*np.cos(q1) + p.l2*np.cos(q2) + p.l3*np.cos(q3) - p.l4*np.cos(q4) - p.l0,
        p.l1*np.sin(q1) + p.l2*np.sin(q2) + p.l3*np.sin(q3) - p.l4*np.sin(q4),
    ])