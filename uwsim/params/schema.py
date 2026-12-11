"""Parametre tipleri: değer + birim + kaynak + belirsizlik.

Her parametre SI'ya çevrilmiş hâlde tutulur (bkz. `uwsim.params.units`).
Belirsizlik olarak `sigma` (mutlak std), `sigma_pct` (yüzde std) veya `range`
(düzgün dağılım) verilebilir; en fazla biri. Hiçbiri yoksa parametre sabittir.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np


class ParamError(ValueError):
    """Parametre bloğu eksik ya da tutarsız (birim hataları: `units.UnitError`)."""


def _frozen(a: Any) -> np.ndarray:
    arr = np.array(a, dtype=float)
    arr.setflags(write=False)
    return arr


@dataclass(frozen=True, eq=False)
class Param:
    """Tek bir parametre. `value` SI birimindedir ve salt okunurdur.

    Attributes:
        name: Nokta ile ayrılmış tam ad (ör. "damping.linear_diag").
        value: SI değer; skaler için 0-boyutlu dizi.
        unit: Dosyada yazan birim (dönüşüm izlenebilirliği için saklanır).
        source: Değerin nereden geldiği (zorunlu alan).
        sigma: Mutlak standart sapma (SI) veya None.
        sigma_pct: Yüzde standart sapma veya None.
        range: Düzgün dağılım sınırları [alt, üst] (SI) veya None.
        positive: Örneklemede pozitif tarafta kırpılacak mı.
        distribution: "normal" (varsayılan), "lognormal" ya da "uniform".
            Lognormal, pozitif olması gereken ve belirsizliği büyük olan
            parametreler için doğru seçim: normalden çekip negatifi
            kırpmak dağılımı yanlı yapar (karar 66 ve 195).
    """

    name: str
    value: np.ndarray
    unit: str | tuple[str, ...]
    source: str
    sigma: np.ndarray | None = None
    sigma_pct: float | None = None
    range: np.ndarray | None = None
    positive: bool = False
    distribution: str = "normal"

    def __post_init__(self) -> None:
        object.__setattr__(self, "value", _frozen(self.value))
        if self.sigma is not None:
            object.__setattr__(self, "sigma", _frozen(self.sigma))
            if np.any(np.asarray(self.sigma) < 0):
                raise ParamError(f"{self.name}: sigma negatif olamaz")
        if self.sigma_pct is not None:
            if self.sigma_pct < 0:
                raise ParamError(f"{self.name}: sigma_pct negatif olamaz")
        if self.range is not None:
            r = _frozen(self.range)
            object.__setattr__(self, "range", r)
            if r.shape != (2,):
                raise ParamError(f"{self.name}: range [alt, üst] biçiminde olmalı")
            if r[0] > r[1]:
                raise ParamError(f"{self.name}: range alt sınırı üst sınırdan büyük")
        n_unc = sum(x is not None for x in (self.sigma, self.sigma_pct, self.range))
        if n_unc > 1:
            raise ParamError(
                f"{self.name}: en fazla bir belirsizlik tanımı olabilir (sigma / sigma_pct / range)"
            )
        if isinstance(self.unit, list):
            object.__setattr__(self, "unit", tuple(self.unit))

    @property
    def is_scalar(self) -> bool:
        return self.value.ndim == 0

    @property
    def has_uncertainty(self) -> bool:
        if self.range is not None:
            return True
        if self.sigma is not None:
            return bool(np.any(np.asarray(self.sigma) > 0.0))
        if self.sigma_pct is not None:
            return self.sigma_pct > 0.0
        return False

    def as_float(self) -> float:
        if not self.is_scalar:
            raise ParamError(f"{self.name}: skaler beklenirken {self.value.shape} geldi")
        return float(self.value)

    def __repr__(self) -> str:  # pragma: no cover - hata ayıklama kolaylığı
        v = self.value
        shown = f"{float(v):g}" if v.ndim == 0 else f"shape{v.shape}"
        return f"Param({self.name}={shown} [SI], unit={self.unit!r})"


@dataclass(frozen=True)
class ParamSpec:
    """Bir YAML dosyasından yüklenmiş, SI'ya çevrilmiş parametre ağacı.

    `params` düz (nokta ile ayrılmış) adlardan `Param`'a eşlemedir; örnekleme
    ve raporlama bu düz görünümü kullanır. `raw`, hash ve izlenebilirlik için
    saklanan ham YAML sözlüğüdür.
    """

    name: str
    params: Mapping[str, Param]
    raw: Mapping[str, Any]
    path: Path | None = None
    config_hash: str = ""
    extra: Mapping[str, Any] = field(default_factory=dict)

    def __getitem__(self, key: str) -> Param:
        try:
            return self.params[key]
        except KeyError as exc:
            raise ParamError(f"parametre yok: {key}") from exc

    def get(self, key: str, default: Param | None = None) -> Param | None:
        return self.params.get(key, default)

    def __contains__(self, key: str) -> bool:
        return key in self.params

    def names(self) -> list[str]:
        """Deterministik (alfabetik) parametre adı listesi."""
        return sorted(self.params)
