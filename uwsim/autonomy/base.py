"""Otonomi yığınının temel bileşenleri (SIM_SPEC_2 1.2).

Bir otonomi, `step(t, bus) -> AutonomyOutput` sözleşmesini yerine getiren
herhangi bir nesnedir. İmzada gerçek `State` **yoktur**: yığın dünyayı
yalnızca `MeasurementBus` üzerinden görür ve bu T16 ile sınanır.

Buradaki iki bileşen, kapalı döngü omurgasını kontrolcü olmadan sınamak
içindir: `ConstantCommand` sabit komut verir, `ScriptedCommand` zamanın
fonksiyonu olan bir komut verir. İkisi de veri yolunu okumaz; omurganın
kendi davranışını (ZOH, determinizm, kayıt) izole eder.
"""

from __future__ import annotations

from collections.abc import Callable

import numpy as np

from uwsim.core.bus import MeasurementBus
from uwsim.core.scheduler import AutonomyOutput


class ConstantCommand:
    """Her periyotta aynı komutu veren otonomi.

    Veri yolunu hiç okumaz. Omurga testleri (T13, T14) bunu kullanır: komut
    sabit olduğu için ZOH sayaçlarındaki ve çıktıdaki her değişiklik
    omurganın kendisinden gelir.
    """

    def __init__(self, command, n: int | None = None) -> None:
        cmd = np.atleast_1d(np.asarray(command, dtype=float).reshape(-1))
        if cmd.size == 1 and n is not None:
            cmd = np.full(int(n), float(cmd[0]))
        cmd.setflags(write=False)
        self._cmd = cmd
        self.n_steps = 0

    def step(self, t: float, bus: MeasurementBus) -> AutonomyOutput:
        self.n_steps += 1
        return AutonomyOutput(command=self._cmd)


class ScriptedCommand:
    """Komutu zamanın fonksiyonu olarak veren otonomi.

    Açık döngü senaryoları (ör. basamak komutu) için. Gerçek bir kontrolcü
    **değildir**: geri besleme yok.
    """

    def __init__(self, fn: Callable[[float], np.ndarray], n: int | None = None) -> None:
        self._fn = fn
        self._n = n
        self.n_steps = 0

    def step(self, t: float, bus: MeasurementBus) -> AutonomyOutput:
        self.n_steps += 1
        cmd = np.atleast_1d(np.asarray(self._fn(t), dtype=float).reshape(-1))
        if cmd.size == 1 and self._n is not None:
            cmd = np.full(int(self._n), float(cmd[0]))
        return AutonomyOutput(command=cmd)


class RecordingAutonomy:
    """Bir otonomiyi sarar ve her periyottaki (t, komut) çiftini kaydeder.

    Testlerde kullanılır: ZOH'un periyot başına **tam bir kez** güncellendiği
    ve komutun periyot boyunca sabit kaldığı buradan doğrulanır.
    """

    def __init__(self, inner) -> None:
        self.inner = inner
        self.calls: list[tuple[float, np.ndarray]] = []

    def step(self, t: float, bus: MeasurementBus) -> AutonomyOutput:
        out = self.inner.step(t, bus)
        self.calls.append((float(t), np.array(out.command, dtype=float)))
        return out

    @property
    def n_steps(self) -> int:
        return len(self.calls)


class BusProbe:
    """Veri yolunu her kontrol periyodunda okuyup kaydeden otonomi.

    Komut sabittir; amacı karar vermek değil, **ne zaman neyi gördüğünü**
    kaydetmektir. Gecikme, jitter ve geçerlilik davranışının hata ayıklama
    ve test aracı budur: sensörün ürettiği an (`t_sample`) ile yığının o
    ölçümü gördüğü an (`t`) arasındaki fark burada görünür.

    Her periyot için `(t, t_sample, value, valid)` kaydedilir; kanal o anda
    veri yolunda yoksa `t_sample=nan`, `valid=False`.
    """

    def __init__(self, channel: str, command=None, n: int | None = None) -> None:
        self.channel = str(channel)
        self.log: list[tuple[float, float, np.ndarray, bool]] = []
        cmd = np.zeros(1) if command is None else np.atleast_1d(np.asarray(command, dtype=float))
        if cmd.size == 1 and n is not None:
            cmd = np.full(int(n), float(cmd[0]))
        self._cmd = cmd

    def step(self, t: float, bus: MeasurementBus) -> AutonomyOutput:
        if self.channel in bus:
            m = bus[self.channel]
            self.log.append((float(t), float(m.t_sample), np.array(m.value), bool(m.valid)))
        else:
            self.log.append((float(t), float("nan"), np.zeros(0), False))
        return AutonomyOutput(command=self._cmd)

    @property
    def n_steps(self) -> int:
        return len(self.log)

    def times(self) -> np.ndarray:
        """Kontrol anları (N,)."""
        return np.array([row[0] for row in self.log])

    def sample_times(self) -> np.ndarray:
        """Görülen ölçümün alınma anları (N,); yoksa nan."""
        return np.array([row[1] for row in self.log])

    def values(self) -> np.ndarray:
        """Görülen değerler (N, k); hiç ölçüm yoksa boş."""
        rows = [row[2] for row in self.log if row[2].size]
        return np.array(rows) if rows else np.zeros((0, 0))

    def valid_flags(self) -> np.ndarray:
        return np.array([row[3] for row in self.log], dtype=bool)

    def first_time_where(self, predicate) -> float | None:
        """`predicate(value)` ilk kez doğru olduğu kontrol anı."""
        for t, _, value, valid in self.log:
            if valid and value.size and predicate(value):
                return t
        return None
