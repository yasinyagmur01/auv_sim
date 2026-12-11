"""Ölçüm veri yolu (SIM_SPEC_2 1.3).

Otonomi yığınının dünyayı gördüğü **tek** pencere. Gerçek `State` nesnesi
buraya hiç girmez; sensörler gerçek durumu okur, veri yoluna yalnızca
`Measurement` koyar. Bu ayrımın yapısal olduğu `tests/test_t16_truth.py`
ile kanıtlanır (T16).

Ölçümün **alındığı** an (`t_sample`) ile **teslim edildiği** an ayrıdır:
gecikmeli bir sensörün ölçümü kuyrukta bekler ve `t_sample + τ_lat`
anında veri yoluna düşer. Kestirimcinin `t_sample`'ı kullanıp kullanmaması
(sıra dışı ölçüm işleme) kendi tasarım kararıdır.

`sigma` alanı sensörün **beyan ettiği** belirsizliktir, gerçek gürültü
değil. İkisini bilinçli olarak ayırıyoruz: kestirimci beyanı kullanır ve
beyan yanlışken filtre tutarlılığının bozulduğu T29 ile gösterilir.
"""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from dataclasses import dataclass, field

import numpy as np


def _frozen(value, name: str) -> np.ndarray:
    """Değeri salt okunur bir **kopyaya** çevirir.

    Kopya olması T16 için zorunludur: ölçüm dizisi gerçek durum vektörüne
    bakan bir görünüm (view) olsa, otonomi yığını `base` üzerinden gerçek
    duruma ulaşabilirdi.
    """
    arr = np.array(np.asarray(value, dtype=float).reshape(-1))
    if not np.isfinite(arr).all():
        raise ValueError(f"{name} sonlu olmalı, {arr} geldi")
    arr.setflags(write=False)
    return arr


@dataclass(frozen=True, eq=False)
class Measurement:
    """Tek bir sensör ölçümü.

    Attributes:
        name: Kanal adı, `"<sensör>.<büyüklük>"` biçiminde (ör. `"imu.gyro"`).
        t_sample: Ölçümün **alındığı** an (s). Teslim anı değildir.
        value: Ölçülen büyüklük (SI).
        valid: `False` ise ölçüm yok sayılmalıdır (kilit kaybı, yüzey altı
            GPS, menzil dışı altimetre). Değer yine taşınır ama kullanılamaz.
        sigma: Sensörün **beyan ettiği** standart sapma, `value` ile aynı
            uzunlukta. Kestirimci bunu kullanır.
    """

    name: str
    t_sample: float
    value: np.ndarray
    valid: bool = True
    sigma: np.ndarray = field(default_factory=lambda: np.zeros(0))

    def __post_init__(self) -> None:
        object.__setattr__(self, "t_sample", float(self.t_sample))
        object.__setattr__(self, "valid", bool(self.valid))
        object.__setattr__(self, "value", _frozen(self.value, f"{self.name} value"))
        sigma = _frozen(self.sigma, f"{self.name} sigma")
        if sigma.size == 0:
            sigma = _frozen(np.zeros(self.value.size), "sigma")
        if sigma.size != self.value.size:
            raise ValueError(
                f"{self.name}: sigma {sigma.size} eleman, value {self.value.size} eleman"
            )
        if np.any(sigma < 0.0):
            raise ValueError(f"{self.name}: sigma negatif olamaz")
        object.__setattr__(self, "sigma", sigma)

    @property
    def size(self) -> int:
        return int(self.value.size)


class MeasurementBus(Mapping):
    """Ada göre **en son teslim edilmiş** ölçümü tutan salt okunur eşleme.

    Otonomi yığını yalnızca bunu görür. Sözlük arayüzü sunar:

        if "depth" in bus:
            z = bus["depth"].value[0]

    `publish` yalnızca zamanlayıcı tarafından çağrılır; otonomi tarafı için
    veri yolu salt okunurdur (yazma denemesi `TypeError`).
    """

    __slots__ = ("_latest", "_counts", "_t")

    def __init__(self) -> None:
        self._latest: dict[str, Measurement] = {}
        self._counts: dict[str, int] = {}
        self._t: float = 0.0

    # --- zamanlayıcı tarafı (otonomi bunları çağırmaz) ---
    def publish(self, m: Measurement) -> None:
        """Ölçümü veri yoluna koyar (son değeri değiştirir)."""
        self._latest[m.name] = m
        self._counts[m.name] = self._counts.get(m.name, 0) + 1

    def set_time(self, t: float) -> None:
        """Veri yolunun 'şimdi'si; `age()` bunu kullanır."""
        self._t = float(t)

    # --- otonomi tarafı ---
    def __getitem__(self, name: str) -> Measurement:
        return self._latest[name]

    def __iter__(self) -> Iterator[str]:
        return iter(self._latest)

    def __len__(self) -> int:
        return len(self._latest)

    def __setitem__(self, name, value):  # pragma: no cover - kasten engelli
        raise TypeError("MeasurementBus salt okunurdur; publish yalnızca zamanlayıcıya aittir")

    @property
    def now(self) -> float:
        """Veri yolunun son güncellendiği an (s)."""
        return self._t

    def count(self, name: str) -> int:
        """O kanalda kaç ölçüm teslim edildi."""
        return self._counts.get(name, 0)

    def age(self, name: str) -> float:
        """Ölçümün yaşı (s) = şimdi − `t_sample`. Kanal yoksa `inf`."""
        m = self._latest.get(name)
        return float("inf") if m is None else self._t - m.t_sample

    def valid(self, name: str, max_age: float = float("inf")) -> bool:
        """Kanal var, geçerli ve `max_age`'den taze mi."""
        m = self._latest.get(name)
        return m is not None and m.valid and (self._t - m.t_sample) <= max_age

    def value(self, name: str, default=None, max_age: float = float("inf")):
        """Geçerli ve taze ise değeri, değilse `default`.

        Kontrolcüler bunu kullanır: geçersiz bir ölçümü sessizce son değerle
        sürdürmek (sticky) en sinsi hata kaynağıdır, o yüzden varsayılan
        açıkça verilmek zorundadır.
        """
        if not self.valid(name, max_age):
            return default
        return self._latest[name].value
