import numpy as np
import pytest

from pantograph.kinematics import (PARAMS as P, loop_residual, mgd, mgi,
                                   passive_angles)

Q1 = np.radians(np.linspace(95, 125, 7))
Q4 = np.radians(np.linspace(55, 75, 7))


@pytest.mark.parametrize("q1", Q1)
@pytest.mark.parametrize("q4", Q4)
def test_bar_lengths_preserved(q1, q4):
    A2, A3, A4 = mgd(q1, q4)
    assert np.isclose(np.linalg.norm(A3 - A2), P.l2)
    assert np.isclose(np.linalg.norm(A4 - A3), P.l3)


@pytest.mark.parametrize("q1", Q1)
@pytest.mark.parametrize("q4", Q4)
def test_loop_closure(q1, q4):
    """Les équations de fermeture de boucle sont satisfaites."""
    q2, q3 = passive_angles(q1, q4)
    assert np.allclose(loop_residual(q1, q2, q3, q4), 0, atol=1e-9)


@pytest.mark.parametrize("q1", Q1)
@pytest.mark.parametrize("q4", Q4)
def test_mgi_inverts_mgd(q1, q4):
    _, A3, _ = mgd(q1, q4)
    r1, r4 = mgi(A3)
    assert np.isclose(r1, q1) and np.isclose(r4, q4)


def test_unreachable_raises():
    with pytest.raises(ValueError):
        mgi([1000.0, 1000.0])