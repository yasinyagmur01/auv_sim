"""Tespit vekili (surrogate) — **kamera modeli değildir**.

Kamera ve görüntü yok. Bu modülün amacı görev zamanlamasının tespit
süresine duyarlılığını ölçmek: "nesneyi 3 saniyede değil 15 saniyede
bulursam kaç puan kaybederim". Bir algılama başarımı iddiası
**içermez** ve rapora öyle girmez (SIM_SPEC_2 §8.2).

Tespit bir **oran** olarak modellenir, olasılık olarak değil:

    λ(r, ψ, V) = λ_max · g_menzil(r, V) · g_kerteriz(ψ)
    P(bir adımda tespit) = 1 − exp(−λ·Δt)

Bunun nedeni adım boyutundan bağımsızlık: doğrudan "her adımda p
olasılıkla tespit" dersek, 1 kHz'de çalışan bir koşu 50 Hz'de çalışandan
20 kat hızlı tespit eder ve sonuç integrasyon adımına bağlı hale gelir.
Oran biçiminde beklenen tespit süresi `1/λ`dır ve Δt'den bağımsızdır.

**Faz 2 eki.** `uwsim.perception.optics.OpticalDetectionModel` bu
vekilin yerine geçebilen bir **optik** modeldir: sönüm -> görünür
kontrast -> piksel boyu -> olasılık. Aynı arayüzü taşır
(`rate`/`probability`/`expected_time`/`half_fov`/`confirm_time`), yani
`MissionGuidance(detection=...)`e doğrudan verilebilir. Eski model
**silinmedi**: iki modelin aynı koşuda kıyaslanabilmesi, optik modelin
getirdiği değişikliğin ölçülebilmesinin tek yoludur (karar 403).

Seçim `DETECTION_MODE` ile yapılır ve `make_detection_model()` onu
okur::

    import uwsim.mission.detection as det
    det.DETECTION_MODE = "optical"
    model = det.make_detection_model()

shortcut: anahtar yalnız `make_detection_model()` çağrılan yerde
geçerli. `uwsim/mission/run.py:289` hâlâ doğrudan `DetectionModel()`
kuruyor ve o dosya Faz 2 boyunca başka bir ajanın elindeydi, yani
`run_mission` anahtarı **görmez**. Doğru düzeltme `MissionSetup`e
`detection: str = "surrogate"` alanı eklemek ve o satırı
`make_detection_model(setup.detection)` yapmaktır; o yapılana kadar
ölçüm betikleri `uwsim.mission.run.DetectionModel`i geçici olarak
değiştiriyor (`docs/VALIDATION_FAZ2_EK.md` §0).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

#: Hangi tespit modeli kullanılacak: `"surrogate"` (zamanlama vekili,
#: karar 149-152) ya da `"optical"` (optik olasılık modeli, karar 400).
#: Varsayılan **eski davranış**: bu dosyayı okuyan hiçbir mevcut test
#: ve hiçbir mevcut ölçüm değişmez.
DETECTION_MODE = "surrogate"


@dataclass(frozen=True)
class DetectionModel:
    """Olasılıksal tespit vekili.

    Args:
        rate_max: En iyi koşulda tespit oranı (1/s). `1/rate_max`
            en kısa beklenen tespit süresidir.
        half_fov: Yarım görüş açısı (rad). Dışında tespit olmaz.
        visibility: Görüş mesafesi (m) -- suyun berraklığı. Menzil
            sönümü `exp(−r/V)` biçiminde.
        min_range: Bu mesafenin altında tespit olmaz (çok yakında nesne
            kadraja girmez / odaklanmaz).
        confirm_time: İlk tespitten sonra hedefin **görüş alanında
            kalması** gereken süre (s). Tek bir anlık tespit görev kararı
            için yeterli sayılmaz.
    """

    rate_max: float = 0.8
    half_fov: float = math.radians(30.0)
    visibility: float = 8.0
    min_range: float = 0.3
    confirm_time: float = 1.0

    def __post_init__(self) -> None:
        if self.rate_max <= 0.0:
            raise ValueError("rate_max pozitif olmalı")
        if not 0.0 < self.half_fov <= math.pi:
            raise ValueError("half_fov (0, π] aralığında olmalı")
        if self.visibility <= 0.0:
            raise ValueError("görüş mesafesi pozitif olmalı")

    def rate(self, distance: float, bearing: float) -> float:
        """Anlık tespit oranı (1/s)."""
        r = float(distance)
        if r < self.min_range:
            return 0.0
        psi = abs(math.remainder(float(bearing), 2.0 * math.pi))
        if psi > self.half_fov:
            return 0.0
        # Kerteriz ağırlığı: merkezde 1, görüş açısı kenarında 0.
        # Kosinüs biçimi kenarda türevi de sıfırlar, yani kenarda
        # titreyen bir kerteriz tespit oranını zıplatmaz.
        bearing_gain = 0.5 * (1.0 + math.cos(math.pi * psi / self.half_fov))
        return float(self.rate_max * math.exp(-r / self.visibility) * bearing_gain)

    def probability(self, distance: float, bearing: float, dt: float) -> float:
        """Bir `dt` adımında tespit olasılığı; Δt'den bağımsız orandan."""
        lam = self.rate(distance, bearing)
        if lam <= 0.0 or dt <= 0.0:
            return 0.0
        return float(-math.expm1(-lam * float(dt)))

    def expected_time(self, distance: float, bearing: float) -> float:
        """Beklenen tespit süresi (s); tespit imkânsızsa `inf`."""
        lam = self.rate(distance, bearing)
        return math.inf if lam <= 0.0 else 1.0 / lam


def make_detection_model(mode: str | None = None, **kwargs):
    """Tespit modelini anahtara göre kurar.

    Args:
        mode: `"surrogate"` (eski zamanlama vekili) ya da `"optical"`
            (optik olasılık modeli). `None` ise modül düzeyindeki
            `DETECTION_MODE` okunur.
        **kwargs: Seçilen modelin kurucusuna geçirilir.

    Returns:
        `DetectionModel` ya da `OpticalDetectionModel`. İkisi de aynı
        arayüzü taşır; `DetectionTracker` ikisiyle de çalışır.

    Raises:
        ValueError: Tanınmayan kip.

    `uwsim.perception` yalnız `optical` istendiğinde içe aktarılır:
    görev katmanı algılama katmanına **koşulsuz** bağımlı olmamalı,
    yoksa eski ölçümler yeni bir paketin varlığına bağlanır.
    """
    name = DETECTION_MODE if mode is None else str(mode)
    if name == "surrogate":
        return DetectionModel(**kwargs)
    if name == "optical":
        from uwsim.perception.optics import OpticalDetectionModel

        return OpticalDetectionModel(**kwargs)
    raise ValueError(f"bilinmeyen tespit kipi: {name!r}")


def relative_geometry(position, yaw: float, target) -> tuple[float, float]:
    """Hedefin `(mesafe, kerteriz)` değerleri; kerteriz gövdeye göre."""
    rel = np.asarray(target, dtype=float)[:2] - np.asarray(position, dtype=float)[:2]
    distance = float(np.linalg.norm(rel))
    bearing = math.remainder(math.atan2(rel[1], rel[0]) - float(yaw), 2.0 * math.pi)
    return distance, float(bearing)


@dataclass
class DetectionTracker:
    """Bir hedef için tespit durumunu izler.

    `detected` ilk anlık tespiti, `confirmed` `confirm_time` boyunca
    kesintisiz süren tespiti gösterir. Görev durum makinesi
    `confirmed`'e bakar.

    `model` iki modelden biri olabilir (`DetectionModel` ya da
    `OpticalDetectionModel`); takipçinin ikisinden de istediği yalnız
    `rate`, `probability` ve `confirm_time`dır. Tür ipucu bu yüzden
    gevşek: bir protokol tanımlamak, tek yöntem çağıran bir
    `dataclass` için fazladan soyutlama olurdu.
    """

    model: object
    detected: bool = False
    confirmed: bool = False
    first_detection_t: float | None = None
    confirm_t: float | None = None
    held: float = 0.0
    last_rate: float = 0.0

    def reset(self) -> None:
        self.detected = False
        self.confirmed = False
        self.first_detection_t = None
        self.confirm_t = None
        self.held = 0.0
        self.last_rate = 0.0

    def step(self, t: float, dt: float, distance: float, bearing: float, rng) -> bool:
        """Bir adım ilerletir; `confirmed` döner.

        `rng` çağıran tarafından verilir (SIM_SPEC 2.3: her rastgelelik
        kaynağı tohumdan türetilir ve kayıtlıdır).

        Onay ölçütü **ilk tespitten sonra hedefin görüşte kalma
        süresidir**, ardışık isabet dizisi değil. İlk yazımda her kaçan
        Bernoulli denemesi sayacı sıfırlıyordu; adım başına olasılık
        0.02 s'de yalnızca %1 olduğu için (oran 0.55/s) 50 adım üst üste
        isabet beklemek pratikte imkânsızdı ve 120 saniyelik kare
        fazlarının ikisi de tespitsiz zaman aşımına düştü. Oran modeli
        doğruydu, onay ölçütü yanlıştı: gerçek bir takipçi de nesneyi
        her karede görmek zorunda değildir, görüş alanında tutmak
        zorundadır.
        """
        rate = self.model.rate(distance, bearing)
        self.last_rate = rate
        if rate <= 0.0:
            # Hedef görüş alanından çıktı: onay sayacı sıfırlanır.
            # Onaylanmış bir tespit geri alınmaz.
            self.held = 0.0
            return self.confirmed

        if not self.detected and rng.random() < self.model.probability(distance, bearing, dt):
            self.detected = True
            self.first_detection_t = float(t)

        if self.detected:
            self.held += float(dt)
            if not self.confirmed and self.held >= self.model.confirm_time:
                self.confirmed = True
                self.confirm_t = float(t)
        return self.confirmed
