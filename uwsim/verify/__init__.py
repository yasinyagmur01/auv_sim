"""Doğrulama altyapısı (M5) — simülasyonun doğruluğunu bağımsız yollarla sınar.

Buradaki her modül simülatörün **dışında** durur ve onu bir kara kutu gibi
kullanır. Amaç çift doğrulama: aynı fiziği ikinci bir yoldan hesaplayıp iki
sonucun uyuşmasını ölçmek.

* `reference`    — bağımsız integratör (`scipy.integrate.solve_ivp`, DOP853).
* `convergence`  — gözlenen yakınsama mertebesi (RK4 için 4 olmalı).
* `energy`       — enerji/güç dengesi denetimi (νᵀτ = d(KE)/dt, P_damping ≤ 0).
* `benchmarks`   — kapalı formu bilinen referans problemler.
* `sensitivity`  — Monte Carlo + parametre duyarlılığı (SIM_SPEC 8.3 sıralaması).
* `report`       — `docs/VALIDATION.md` üretir.
* `linearize`    — denge noktasında sayısal A, B; özdeğerler ve marjlar (M8).
* `filter_consistency` — NEES/NIS χ² tutarlılık testleri (M9).
* `campaign`     — puan dağılımı ve **puan üzerinde** duyarlılık (M11).
"""

from uwsim.verify.convergence import ConvergenceResult, convergence_study
from uwsim.verify.energy import (
    EnergyAudit,
    energy_audit,
    hydrostatic_potential,
    kinetic_energy,
    power_by_source,
)
from uwsim.verify.reference import ReferenceComparison, compare_with_reference, solve_reference

__all__ = [
    "ConvergenceResult",
    "EnergyAudit",
    "ReferenceComparison",
    "compare_with_reference",
    "convergence_study",
    "energy_audit",
    "hydrostatic_potential",
    "kinetic_energy",
    "power_by_source",
    "solve_reference",
]
