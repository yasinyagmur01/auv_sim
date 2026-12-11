"""Birim katmanı: YAML'daki değerleri pint ile SI'ya çevirir ve boyut doğrular.

Tasarım kuralı (SIM_SPEC Bölüm 0.3): kodun içinde her değer SI'dır. Bu modül
tek birim dönüşüm noktasıdır; başka hiçbir modül pint kullanmaz.
"""

from __future__ import annotations

from collections.abc import Sequence
from functools import lru_cache
from typing import Any

import numpy as np

# Sık kullanılan boyut ifadeleri. `expected=None` -> boyut doğrulaması yapılmaz
# (karışık birimli vektörler için; bkz. docs/DECISIONS.md).
DIM_LENGTH = "[length]"
DIM_MASS = "[mass]"
DIM_TIME = "[time]"
DIM_AREA = "[length] ** 2"
DIM_VOLUME = "[length] ** 3"
DIM_INERTIA = "[mass] * [length] ** 2"
DIM_DENSITY = "[mass] / [length] ** 3"
DIM_VELOCITY = "[length] / [time]"
DIM_ACCELERATION = "[length] / [time] ** 2"
DIM_FORCE = "[mass] * [length] / [time] ** 2"
DIM_ANGLE = "[]"  # pint'te radyan boyutsuzdur
DIM_VOLTAGE = "V"  # boyut ifadesi yerine birimden türetilir
DIM_DIMENSIONLESS = "[]"


class UnitError(ValueError):
    """Birim eksik, tanımsız ya da beklenen boyutla uyuşmuyor."""


@lru_cache(maxsize=1)
def registry():
    """Süreç boyunca tek pint UnitRegistry (oluşturulması pahalıdır)."""
    import pint

    return pint.UnitRegistry(autoconvert_offset_to_baseunit=False)


@lru_cache(maxsize=256)
def _dimensionality(expr: str):
    """Bir boyut ifadesini ('[length]') veya birimi ('V') boyutluluğa çevirir."""
    ureg = registry()
    try:
        return ureg.get_dimensionality(expr)
    except Exception:
        pass
    try:
        return ureg.Quantity(1.0, expr).dimensionality
    except Exception as exc:  # pragma: no cover - yalnızca kod hatasında olur
        raise UnitError(f"beklenen boyut ifadesi anlaşılamadı: {expr!r}") from exc


@lru_cache(maxsize=512)
def _factor(unit: str, expected: str | None) -> float:
    """`unit` -> SI çarpanı. Boyut uyuşmazlığında UnitError fırlatır.

    Varsayım: bütün desteklenen birimler çarpımsaldır (ofsetli sıcaklık
    birimleri -- degC, degF -- bilinçli olarak reddedilir).
    """
    ureg = registry()
    try:
        q = ureg.Quantity(1.0, unit)
    except Exception as exc:
        raise UnitError(f"tanımsız birim: {unit!r}") from exc

    if expected is not None and q.dimensionality != _dimensionality(expected):
        raise UnitError(
            f"boyut uyuşmazlığı: birim {unit!r} -> {q.dimensionality}, "
            f"beklenen {_dimensionality(expected)} ({expected})"
        )
    try:
        base = q.to_base_units()
    except Exception as exc:
        raise UnitError(f"birim SI'ya çevrilemedi: {unit!r}") from exc
    if base.units != ureg.Quantity(1.0, unit).to_base_units().units:  # pragma: no cover
        raise UnitError(f"birim çarpımsal değil: {unit!r}")
    return float(base.magnitude)


def si_factor(unit: str, expected: str | None = None) -> float:
    """`unit` cinsinden 1 birimin SI karşılığı."""
    return _factor(unit, expected)


def to_si(
    value: Any,
    unit: str | Sequence[str],
    expected: str | None = None,
) -> float | np.ndarray:
    """Bir skaler/vektör/matris değeri SI'ya çevirir.

    `unit` bir birim dizgesi ya da -- karışık birimli vektörler için -- değerin
    son ekseni kadar uzunlukta birim dizgesi listesi olabilir.

    Skaler girdi için `float`, diğer hâllerde `np.ndarray` döner.
    """
    if unit is None:
        raise UnitError("birim (unit) alanı zorunludur")

    arr = np.asarray(value, dtype=float)

    if isinstance(unit, str):
        return (
            (arr * _factor(unit, expected)).item()
            if arr.ndim == 0
            else arr * _factor(unit, expected)
        )

    units = list(unit)
    if arr.ndim == 0:
        raise UnitError("skaler değere birim listesi verilemez")
    if arr.shape[-1] != len(units):
        raise UnitError(
            f"birim listesi uzunluğu ({len(units)}) değerin son eksenine ({arr.shape[-1]}) uymuyor"
        )
    factors = np.array([_factor(u, expected) for u in units], dtype=float)
    return arr * factors
