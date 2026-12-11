"""Sabit adımlı RK4 (SIM_SPEC 6, varsayılan dt = 1e-3 s).

Kuaterniyon normalizasyonu adım **sonrasında** yapılır; RK4 ara aşamalarında
norm bir miktar sapabilir, bu standart uygulamadır.
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np

#: SIM_SPEC Bölüm 9'daki varsayılan adım.
DEFAULT_DT = 1e-3


def rk4_step(f: Callable[[float, np.ndarray], np.ndarray], t: float, x, dt: float) -> np.ndarray:
    """Klasik dördüncü mertebe Runge-Kutta ile bir adım.

    Args:
        f: Türev fonksiyonu `f(t, x) -> dx/dt`.
        t: Şimdiki zaman (s).
        x: Şimdiki durum vektörü.
        dt: Adım (s).

    Varsayım: `f` adım içinde düzgündür. Süreksizlik (ör. zemine çarpma,
    itici doyması) adım sınırına denk gelmezse mertebe düşer.
    """
    x = np.asarray(x, dtype=float)
    k1 = np.asarray(f(t, x), dtype=float)
    k2 = np.asarray(f(t + 0.5 * dt, x + 0.5 * dt * k1), dtype=float)
    k3 = np.asarray(f(t + 0.5 * dt, x + 0.5 * dt * k2), dtype=float)
    k4 = np.asarray(f(t + dt, x + dt * k3), dtype=float)
    return x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
