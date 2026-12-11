"""Rijit gövde terimleri: M_RB ve Coriolis-merkezcil matris C(M, ν).

SIM_SPEC 4.3 ve 4.4. Bütün büyüklükler gövde çerçevesinde ve SI'dır.
"""

from __future__ import annotations

import numpy as np

from uwsim.core.frames import cross3, skew


def inertia_to_origin(i_cog, mass: float, r_g) -> np.ndarray:
    """Ağırlık merkezine göre atalet tensörünü referans noktasına taşır.

    Paralel eksen teoremi: I_o = I_g − m·S(r_g)·S(r_g).
    """
    i_cog = np.asarray(i_cog, dtype=float).reshape(3, 3)
    s = skew(r_g)
    return i_cog - float(mass) * (s @ s)


def check_inertia(i_tensor, atol: float = 1e-9) -> None:
    """Atalet tensörünün fiziksel olup olmadığını doğrular.

    İki koşul aranır:
        * simetrik ve pozitif tanımlı,
        * asal eylemsizlik momentleri üçgen eşitsizliğini sağlar
          (I₁ + I₂ ≥ I₃ -- hiçbir rijit cisim bunu ihlal edemez).

    Raises:
        ValueError: koşullardan biri sağlanmazsa.
    """
    i_tensor = np.asarray(i_tensor, dtype=float).reshape(3, 3)
    scale = max(1.0, float(np.max(np.abs(i_tensor))))
    if not np.allclose(i_tensor, i_tensor.T, atol=atol * scale, rtol=0.0):
        raise ValueError("atalet tensörü simetrik olmalı")
    principal = np.linalg.eigvalsh(i_tensor)
    if np.min(principal) <= 0.0:
        raise ValueError(f"atalet tensörü pozitif tanımlı olmalı; asal momentler {principal}")
    a, b, c = np.sort(principal)
    if a + b < c * (1.0 - 1e-9):
        raise ValueError(
            f"atalet tensörü üçgen eşitsizliğini ihlal ediyor: asal momentler "
            f"{np.sort(principal)}; hiçbir rijit cisim böyle olamaz"
        )


def mass_matrix_rb(mass: float, i_o, r_g) -> np.ndarray:
    """M_RB (6×6), referans noktasına göre (SIM_SPEC 4.3).

        M_RB = [[ m·I₃,      −m·S(r_g) ],
                [ m·S(r_g),   I_o      ]]

    Args:
        mass: Kütle (kg).
        i_o: **Referans noktasına** göre atalet tensörü (kg·m²). Ağırlık
            merkezine göre verilmişse önce `inertia_to_origin` uygula.
        r_g: Referans noktasından ağırlık merkezine vektör (m).

    Varsayım: gövde rijittir, kütle dağılımı zamanla değişmez.
    """
    m = float(mass)
    i_o = np.asarray(i_o, dtype=float).reshape(3, 3)
    s = skew(r_g)
    out = np.zeros((6, 6))
    out[0:3, 0:3] = m * np.eye(3)
    out[0:3, 3:6] = -m * s
    out[3:6, 0:3] = m * s
    out[3:6, 3:6] = i_o
    return out


def coriolis(m_matrix, nu, check: bool = True) -> np.ndarray:
    """C(M, ν): herhangi bir simetrik M için Coriolis-merkezcil matris.

    Fossen Teorem 3.2 (SIM_SPEC 4.4):

        C(M, ν) = [[ 0₃,   −S(M11·ν1 + M12·ν2) ],
                   [ −S(M11·ν1 + M12·ν2),  −S(M21·ν1 + M22·ν2) ]]

    Aynı fonksiyon hem C_RB (M = M_RB, ν mutlak hız) hem C_A (M = M_A,
    ν = ν_r bağıl hız) için kullanılır. Sonuç çarpık simetriktir, bu yüzden
    νᵀ·C·ν = 0 olur ve enerji korunumu testi (T4) geçer. Uzun gövdelerdeki
    Munk momenti C_A içinden kendiliğinden çıkar.

    Varsayım: M simetriktir. Simetrik değilse sonuç fiziksel değildir;
    simetri `np.allclose` ile doğrulanır.
    """
    m_matrix = np.asarray(m_matrix, dtype=float).reshape(6, 6)
    if check:
        check_symmetric(m_matrix)
    nu = np.asarray(nu, dtype=float).reshape(6)
    nu1, nu2 = nu[0:3], nu[3:6]

    a = m_matrix[0:3, 0:3] @ nu1 + m_matrix[0:3, 3:6] @ nu2
    b = m_matrix[3:6, 0:3] @ nu1 + m_matrix[3:6, 3:6] @ nu2

    out = np.zeros((6, 6))
    out[0:3, 3:6] = -skew(a)
    out[3:6, 0:3] = -skew(a)
    out[3:6, 3:6] = -skew(b)
    return out


def coriolis_force(m_matrix, nu, check: bool = False) -> np.ndarray:
    """C(M, ν)·ν'yi 6×6 matris kurmadan hesaplar (adım döngüsü için hızlı yol).

        C(M,ν)·ν = [ −a × ν₂ ;  −a × ν₁ − b × ν₂ ]

    `a = M11·ν1 + M12·ν2`, `b = M21·ν1 + M22·ν2`. `coriolis(M, ν) @ ν` ile
    birebir aynı sonucu verir; eşitliği T4 yanındaki testler doğrular.
    """
    m_matrix = np.asarray(m_matrix, dtype=float).reshape(6, 6)
    if check:
        check_symmetric(m_matrix)
    nu = np.asarray(nu, dtype=float).reshape(6)
    nu1, nu2 = nu[0:3], nu[3:6]

    a = m_matrix[0:3, 0:3] @ nu1 + m_matrix[0:3, 3:6] @ nu2
    b = m_matrix[3:6, 0:3] @ nu1 + m_matrix[3:6, 3:6] @ nu2

    out = np.empty(6)
    out[0:3] = -cross3(a, nu2)
    out[3:6] = -cross3(a, nu1) - cross3(b, nu2)
    return out


def check_symmetric(m_matrix, atol: float = 1e-9) -> None:
    """Matrisin simetrisini göreli ölçeğe duyarlı biçimde doğrular."""
    m_matrix = np.asarray(m_matrix, dtype=float)
    scale = max(1.0, float(np.max(np.abs(m_matrix))))
    if not np.allclose(m_matrix, m_matrix.T, atol=atol * scale, rtol=0.0):
        raise ValueError("C(M, nu): M simetrik olmalı")


#: SIM_SPEC'teki kısa ad.
C = coriolis
