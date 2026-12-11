"""Enerji ve güç dengesi denetimi.

Üç bağımsız özdeşlik sınanır:

1. **Güç dengesi.** M sabit olduğundan `d(KE)/dt = νᵀ·M·ν̇ = νᵀ·τ_toplam`.
   Loglanan kinetik enerjinin sayısal türevi ile `νᵀτ` uyuşmalıdır. Bu,
   kuvvet dökümünün toplamının gerçekten ivmeyi üreten kuvvet olduğunu ve
   integrasyonun tutarlı olduğunu aynı anda sınar.
2. **Coriolis iş yapmaz.** C skew-simetrik olduğu için `νᵀ·C(ν)·ν ≡ 0`;
   rijit gövde Coriolis'inin gücü makine hassasiyetinde sıfır olmalıdır.
   (Eklenmiş kütle Coriolis'i akıntı varken `ν_r ≠ ν` olduğundan sıfır
   olmak zorunda değildir; su çerçevesinde iş yapmaz, yer çerçevesinde
   yapabilir.)
3. **Toplam mekanik enerji korunumu.** Yalnızca hidrostatik ve Coriolis
   etkiyorsa `KE + U_hs` sabit kalmalıdır. Bu, hidrostatik kuvvet **ve**
   moment kollarını (r_g, r_b) birlikte denetler: yanlış bir moment kolu
   enerjiyi korumaz.

**Serbestlik maskesi varken güç dengesi beklendiği gibi sıfır çıkmaz.**
`dof_mask` ile kilitlenen serbestliklerde ν̇ sıfırlanır ama ν sıfır
olmayabilir; farkı kapatan şey kısıt kuvvetidir ve o iş yapar. Dolayısıyla
`νᵀMν̇ − νᵀτ` artığı, kilitli serbestlikteki **kısıt gücüne** eşittir, hata
değildir. Enerji denetimi tam 6-DOF koşularla yapılmalıdır.

`U_hs` yalnızca **tam batmış, sabit hacimli** cisim için geçerlidir. Batmış
hacim tablosu bağlıysa kaldırma kuvveti derinliğe bağlıdır ve potansiyel bu
basit formda yazılamaz; o durumda `hydrostatic_potential` hata verir.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from uwsim.core.frames import rotation_matrix


def kinetic_energy(nu, m_total) -> np.ndarray | float:
    """KE = ½·νᵀ·M·ν. `nu` (6,) ya da (N, 6) olabilir."""
    v = np.atleast_2d(np.asarray(nu, dtype=float))
    m = np.asarray(m_total, dtype=float)
    out = 0.5 * np.einsum("ij,jk,ik->i", v, m, v)
    return float(out[0]) if np.ndim(nu) == 1 else out


def hydrostatic_potential(p_n, q, vehicle, env) -> np.ndarray | float:
    """U_hs = (B − W)·z − W·(R·r_g)_z + B·(R·r_b)_z.

    NED'de z aşağı pozitiftir; ağırlık `+z`, kaldırma `−z` yönündedir.
    Potansiyel, kuvvetlerin uygulandığı noktaların (CoG ve CoB) NED
    yüksekliğinden gelir, bu yüzden dönüş de potansiyele girer -- doğrultma
    momentinin enerjisi buradadır.

    Raises:
        ValueError: Araçta batmış hacim tablosu varsa (hacim derinliğe bağlı
            olduğu için bu kapalı form geçerli değildir).
    """
    if vehicle.submerged_table is not None:
        raise ValueError(
            "batmış hacim tablosu varken hidrostatik potansiyel bu kapalı formda "
            "yazılamaz (kaldırma kuvveti derinliğe bağlı); enerji korunumu testi "
            "tam batmış, sabit hacimli kurulumla yapılmalı"
        )
    p = np.atleast_2d(np.asarray(p_n, dtype=float))
    quats = np.atleast_2d(np.asarray(q, dtype=float))

    w = vehicle.weight(env.g)
    b = vehicle.buoyancy(env.rho, env.g)
    out = np.zeros(len(p))
    for i in range(len(p)):
        r_mat = rotation_matrix(quats[i])
        out[i] = (b - w) * p[i, 2] - w * (r_mat @ vehicle.r_g)[2] + b * (r_mat @ vehicle.r_b)[2]
    return float(out[0]) if np.ndim(p_n) == 1 else out


def power_by_source(result) -> dict[str, np.ndarray]:
    """Her kuvvet kaynağının anlık gücü: `P_i = νᵀ·τ_i` (W)."""
    nu = result.nu
    out = {name: np.einsum("ij,ij->i", nu, wrench) for name, wrench in result.forces.items()}
    out["TOTAL"] = np.einsum("ij,ij->i", nu, result.total)
    return out


@dataclass(frozen=True)
class EnergyAudit:
    """Güç dengesi denetiminin sonucu.

    Attributes:
        t: Zaman (s).
        kinetic: Kinetik enerji (J).
        potential: Hidrostatik potansiyel (J); hesaplanamadıysa boş.
        power: Kaynak bazında güç (W), `TOTAL` dahil.
        dke_dt: Kinetik enerjinin **sayısal** türevi (W), merkezi farklarla.
        dke_dt_exact: `νᵀ·M·ν̇`, loglanan ivmeden **tam** olarak (W).
        residual: `dke_dt − P_TOTAL` (W) -- sayısal türev kaynaklı kesme
            hatası taşır, `log_interval²` ile küçülür.
        residual_exact: `dke_dt_exact − P_TOTAL` (W) -- makine hassasiyetinde
            sıfır olmalı; `M·ν̇ = τ` lineer çözümünü denetler.
        scale: Göreli hata için ölçek (W); gücün tipik büyüklüğü.
    """

    t: np.ndarray
    kinetic: np.ndarray
    potential: np.ndarray
    power: dict[str, np.ndarray]
    dke_dt: np.ndarray
    dke_dt_exact: np.ndarray
    residual: np.ndarray
    residual_exact: np.ndarray
    scale: float

    def _relative(self, residual) -> float:
        if self.scale == 0.0:
            return float(np.max(np.abs(residual)))
        return float(np.max(np.abs(residual)) / self.scale)

    @property
    def relative_residual(self) -> float:
        """Sayısal türevli güç dengesi artığı, ölçeğe göre."""
        return self._relative(self.residual)

    @property
    def relative_residual_exact(self) -> float:
        """Tam (νᵀMν̇) güç dengesi artığı, ölçeğe göre; ~1e-15 olmalı."""
        return self._relative(self.residual_exact)

    @property
    def mechanical_energy(self) -> np.ndarray:
        """KE + U_hs; potansiyel hesaplanamadıysa yalnızca KE."""
        if self.potential.size == 0:
            return self.kinetic
        return self.kinetic + self.potential

    @property
    def energy_drift(self) -> float:
        """Toplam mekanik enerjinin baştan sona göreli sapması."""
        e = self.mechanical_energy
        span = float(np.max(e) - np.min(e))
        ref = max(abs(float(e[0])), float(np.max(np.abs(e))), 1e-30)
        return span / ref

    def summary(self) -> str:
        lines = [
            f"güç dengesi, tam    (göreli) : {self.relative_residual_exact:.3e}",
            f"güç dengesi, sayısal(göreli) : {self.relative_residual:.3e}",
            f"enerji sapması      (göreli) : {self.energy_drift:.3e}",
            "kaynak bazında ortalama güç (W):",
        ]
        for name in sorted(self.power):
            lines.append(f"  {name:<16} {np.mean(self.power[name]):+.6e}")
        return "\n".join(lines)


def energy_audit(result, vehicle, env) -> EnergyAudit:
    """Bir koşunun enerji/güç dengesini denetler.

    `result` en az üç kayıt içermeli; türev merkezi farklarla alınır.
    """
    if len(result.t) < 3:
        raise ValueError("güç dengesi için en az üç kayıt gerekir (log_interval'ı küçült)")

    ke = np.asarray(result.kinetic_energy(vehicle.m_total), dtype=float)
    power = power_by_source(result)
    dke = np.gradient(ke, result.t)
    # d(KE)/dt = νᵀ·M·ν̇ -- türev almadan, loglanan ivmeden tam olarak.
    dke_exact = np.einsum("ij,jk,ik->i", result.nu, vehicle.m_total, result.nu_dot)

    try:
        potential = np.asarray(
            hydrostatic_potential(result.p_n, result.q, vehicle, env), dtype=float
        )
    except ValueError:
        potential = np.zeros(0)

    scale = float(np.max(np.abs(np.concatenate([[v.max(), -v.min()] for v in power.values()]))))
    return EnergyAudit(
        t=result.t.copy(),
        kinetic=ke,
        potential=potential,
        power=power,
        dke_dt=dke,
        dke_dt_exact=dke_exact,
        residual=dke - power["TOTAL"],
        residual_exact=dke_exact - power["TOTAL"],
        scale=scale,
    )
