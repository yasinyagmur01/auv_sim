"""Ek kütle: M_A ve C_A (SIM_SPEC 4.3, 4.4)."""

from __future__ import annotations

import numpy as np

from uwsim.physics.rigid_body import coriolis


def added_mass_matrix(diag) -> np.ndarray:
    """Köşegen ek kütle matrisi M_A (6×6).

    Args:
        diag: 6 elemanlı köşegen; ilk üçü kg, son üçü kg·m².

    Varsayım (ilk aşama): ek kütle matrisi köşegendir, yani eksenler arası
    kuplaj yoktur. Simetrisi bozuk gövdelerde bu kabul hatalıdır; o durumda
    tam 6×6 simetrik matris verilmelidir.
    """
    diag = np.asarray(diag, dtype=float).reshape(6)
    if np.any(diag < 0):
        raise ValueError("ek kütle köşegeni negatif olamaz")
    return np.diag(diag)


def coriolis_added(m_a, nu_r) -> np.ndarray:
    """C_A(ν_r) · — ek kütlenin Coriolis terimi, **bağıl** hızla hesaplanır."""
    return coriolis(m_a, nu_r)
