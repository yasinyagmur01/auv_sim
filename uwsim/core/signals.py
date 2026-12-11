"""Ayrık sinyal kanalları ve olay kayıtları (SIM_SPEC_2 1.4, 1.5).

`SimResult` sürekli zamanlı durumu, ivmeyi ve kuvvet dökümünü taşır. Ayrık
katmanlar (sensörler, kestirim, kontrol, görev) **kendi oranlarında** kendi
sinyallerini üretir; tek bir tabloya sığmazlar. Bu yüzden her sinyal kendi
zaman dizisiyle birlikte ayrı bir kanal olarak saklanır.

Karar: kanal başına ayrı zaman dizisi (ileri-doldurma **yapılmaz**).
Gerekçe: ileri-doldurma, gerçek örnek ile tekrarlanmış değeri birbirine
karıştırır; 1 Hz'lik bir GPS ölçümünü 50 Hz'e doldurmak, grafikte 50 kat
daha fazla bilgi varmış gibi görünür ve RMSE hesabını sessizce bozar.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True, eq=False)
class Channel:
    """Kendi zaman dizisi olan ayrık sinyal.

    Attributes:
        t: (N,) örnek anları (s).
        values: (N, k) değerler.
        columns: k sütun adı.
    """

    t: np.ndarray
    values: np.ndarray
    columns: tuple[str, ...]

    def __post_init__(self) -> None:
        t = np.asarray(self.t, dtype=float).reshape(-1)
        v = np.atleast_2d(np.asarray(self.values, dtype=float))
        if v.shape[0] != t.size and v.size == t.size:
            v = v.reshape(t.size, 1)
        if v.shape[0] != t.size:
            raise ValueError(f"kanal: {t.size} zaman, {v.shape[0]} satır")
        if len(self.columns) != v.shape[1]:
            raise ValueError(f"kanal: {len(self.columns)} sütun adı, {v.shape[1]} sütun")
        t.setflags(write=False)
        v.setflags(write=False)
        object.__setattr__(self, "t", t)
        object.__setattr__(self, "values", v)
        object.__setattr__(self, "columns", tuple(self.columns))

    def __len__(self) -> int:
        return int(self.t.size)

    @property
    def rate_hz(self) -> float:
        """Ortalama örnekleme oranı (s); tek örnek varsa 0."""
        if self.t.size < 2:
            return 0.0
        return float((self.t.size - 1) / (self.t[-1] - self.t[0]))

    def column(self, name: str) -> np.ndarray:
        """Adıyla tek sütun (N,)."""
        return self.values[:, self.columns.index(name)]

    def at(self, t_query) -> np.ndarray:
        """Sorgulanan anlarda **sıfır mertebeden tutma** ile değer.

        Son geçerli örnek taşınır; sorgulanan an ilk örnekten önceyse ilk
        örnek kullanılır. İnterpolasyon **yapılmaz**: ayrık bir sinyali
        interpole etmek, hiç ölçülmemiş ara değerler uydurmaktır.
        """
        q = np.atleast_1d(np.asarray(t_query, dtype=float))
        idx = np.searchsorted(self.t, q, side="right") - 1
        return self.values[np.clip(idx, 0, self.t.size - 1)]


@dataclass(frozen=True)
class Event:
    """Koşu sırasında saptanan olay (SIM_SPEC_2 1.5).

    Olay zamanı sabit adımlı integrasyonda `O(dt)` hatalıdır; 1 ms adımda
    1 ms. Görev fazı geçişleri için bu yeterlidir.
    """

    t: float
    kind: str
    detail: str = ""

    def __str__(self) -> str:
        return f"t={self.t:.4f}s {self.kind}" + (f" ({self.detail})" if self.detail else "")


class ChannelRecorder:
    """Ad -> (zamanlar, değerler) biriktirir ve `Channel` sözlüğü üretir."""

    __slots__ = ("_t", "_v", "_cols")

    def __init__(self) -> None:
        self._t: dict[str, list[float]] = {}
        self._v: dict[str, list[np.ndarray]] = {}
        self._cols: dict[str, tuple[str, ...]] = {}

    def record(self, name: str, t: float, value, columns=None) -> None:
        arr = np.atleast_1d(np.asarray(value, dtype=float).reshape(-1)).copy()
        if name not in self._t:
            self._t[name] = []
            self._v[name] = []
            self._cols[name] = (
                tuple(columns)
                if columns is not None
                else (name,)
                if arr.size == 1
                else tuple(f"{name}[{i}]" for i in range(arr.size))
            )
        elif arr.size != len(self._cols[name]):
            raise ValueError(
                f"kanal {name}: {len(self._cols[name])} elemanlı başladı, {arr.size} geldi"
            )
        self._t[name].append(float(t))
        self._v[name].append(arr)

    def finish(self) -> dict[str, Channel]:
        return {
            name: Channel(np.asarray(ts), np.asarray(self._v[name]), self._cols[name])
            for name, ts in self._t.items()
        }
