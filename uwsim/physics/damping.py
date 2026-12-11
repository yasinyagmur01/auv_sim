"""Sönüm: D(ν_r) = D_lin + diag(d_quad ⊙ |ν_r|)  (SIM_SPEC 4.5)."""

from __future__ import annotations

import numpy as np


def quadratic_from_cd_area(rho: float, cd: float, area: float) -> float:
    """d_quad = ½·ρ·Cd·A (öteleme eksenleri için)."""
    return 0.5 * float(rho) * float(cd) * float(area)


def damping_matrix(d_lin, d_quad, nu_r) -> np.ndarray:
    """D(ν_r) (6×6, köşegen).

    Args:
        d_lin: 6 elemanlı lineer sönüm köşegeni (N·s/m ve N·m·s/rad).
        d_quad: 6 elemanlı kuadratik sönüm köşegeni (N·s²/m² ve N·m·s²/rad²).
        nu_r: Suya göre bağıl hız ν_r (gövde çerçevesi).

    Varsayımlar:
        * Sönüm köşegendir (eksenler arası kuplaj yok) -- ilk aşama kabulü.
        * Kuvvet daima harekete karşıdır: terim `d_quad · |ν_r| · ν_r` olarak
          kurulur, bu yüzden işaret ν_r ile birlikte döner.
        * Sönüm hızın dışında bir şeye (derinlik, serbest yüzey) bağlı değildir.
    """
    d_lin = np.asarray(d_lin, dtype=float).reshape(6)
    d_quad = np.asarray(d_quad, dtype=float).reshape(6)
    nu_r = np.asarray(nu_r, dtype=float).reshape(6)
    return np.diag(d_lin + d_quad * np.abs(nu_r))


def damping_force(d_lin, d_quad, nu_r) -> np.ndarray:
    """D(ν_r)·ν_r'yi köşegen matris kurmadan hesaplar (hızlı yol).

    `damping_matrix(...) @ nu_r` ile birebir aynı sonucu verir.
    """
    d_lin = np.asarray(d_lin, dtype=float).reshape(6)
    d_quad = np.asarray(d_quad, dtype=float).reshape(6)
    nu_r = np.asarray(nu_r, dtype=float).reshape(6)
    return (d_lin + d_quad * np.abs(nu_r)) * nu_r
