"""Hız yardımı -- DVL'nin yerine konabilecek yer referanslı hız kaynağı.

**Neden ayrı bir sınıf, neden tek bir sınıf.** Projenin aracında DVL
yok (bütçe kararı) ve ölçüldü ki DVL'siz tam görev koşusu 600 saniyede
~10 km sürüklenip sıfır puan veriyor. Yerine konabilecek üç aday var ve
üçü de **aynı** büyüklüğü ölçer (gövde çerçevesinde yere göre hız),
yalnızca hatanın **nereden geldiği** farklıdır:

* **Stereo görsel odometri** (ZED 2i + Jetson). Ölçeği stereo tabandan
  alır, irtifaya bağlı değildir. Hatası optik eksen boyunca enine göre
  belirgin kötüdür ve düz pencerede kırılma (n ≈ 1.33) fabrika
  kalibrasyonunu sistematik olarak bozar.
* **Optik akış + irtifa** ("el yapımı görsel DVL"): aşağı bakan kamera
  açısal akışı ölçer, hız = akış × irtifa. Yani **gürültüsü irtifayla
  doğru orantılı büyür** ve irtifa ölçümünün (Ping) hatası doğrudan
  hıza geçer. Ayırt edici parametre budur.
* **Düşük maliyetli DVL** (Cerulean DVL-75, Water Linked A50): bunun
  için zaten `uwsim.sensors.dvl.Dvl` var; huzme geometrisi
  modellenmiş. Bu sınıf onun yerini almaz.

Üçünü tek sınıfta toplamanın gerekçesi karşılaştırılabilirlik: aynı
görev, aynı tohum, aynı filtre, tek fark parametre seti. Üç ayrı sınıf
yazmak, aralarındaki farkı parametre değil **kod** yapardı ve
karşılaştırma kodun kendisine bağımlı olurdu.

**Hata beyaz değildir ve bu modelin asıl noktası budur.** Görsel
odometrinin hatası ilintilidir: aynı sahneye aynı yanlış ölçek, aynı
dokuya aynı yanlış eşleşme. Beyaz gürültüyle modellemek kestirimciye
"yeterince uzun ortalarsan hata sıfırlanır" demek olur ve bu yanlıştır
-- ölü hesap sürüklenmesini belirleyen tam olarak ilintili bileşendir.
Bu yüzden ölçüm

    v_ölçüm = (1 + k_ölçek) · (v_b + ω × r) + b(t) + n,
    ḃ = −b/τ + w   (birinci mertebe Gauss-Markov)

biçiminde kurulur. `k_ölçek` kalibrasyon/kırılma hatası (sabit),
`b(t)` ilintili sürüklenme, `n` beyaz kısım.

**Kilit penceresi görüştür, menzil değil.** Akustik bir DVL'nin üst
sınırı akustik menzildir (50 m); kameranınki **görüş mesafesidir** ve
liman suyunda 0,5-2 m olabilir. `max_altitude` bu yüzden "görüş" olarak
okunmalıdır ve görev profilini belirler: 20 m dipte 5 m derinlikte
seyreden bir araç 15 m irtifadadır, yani hiçbir kamera tabanlı yardım
kilitlenemez. Model bunu sessizce başarmaz, kilidi kaybeder.

Eski metin "2-4 m" diyordu ve bu **ölçülmüş biçimde iyimserdi**: liman /
haliç suyu 4-8 NTU, Secchi 0,5-1 m, klasik kameranın kullanılabilir
menzili ~1 m (16 NTU'lu kanalda ~1 m, Secchi 2 m'lik nehirde 3 m --
*Sensors* 18(12):4476; i2s liman ölçümü "görüş sıklıkla 50 cm'e
düşer"). `docs/ARASTIRMA_FAZ1.md` Eksen 8 ve §4.1. Varsayılan bu yüzden
4,0 m yerine **2,0 m**; 1,0 m "kötü gün" senaryosu ayrı dosyada koşulur.

**Ölçek hatasının mesafeye bağlı kısmı (`scale_error_per_meter`).** Düz
pencerede perspektif (pinhole) model kırılmayı odak uzaklığına
yutturur; artık hata **sahne mesafesiyle büyür**: 4 m'de 300 mm
üçgenleme hatası (Jordt-Sedlazeck & Koch, ECCV, Şekil 7), yani ~%7,5.
Sabit `scale_error` bunu yakalayamaz, çünkü 1,5 m'de aynı oran geçerli
değildir. Toplam ölçek hatası bu yüzden

    k = scale_error + scale_error_per_meter · irtifa

olarak kurulur. Kırılma modeliyle (calibmar) kalibre edilmişse ikinci
terim sıfıra yakındır; havada kalibre edilmişse sabit terim 0,33'tür
(f_etkin = n·f, n = 1,334) ve mesafeye bağlı kısım onun yanında küçük
kalır.

Yayınlanan kanal adı `<ad>.ground`: `EskfFilter.update_dvl` zaten
"gövde çerçevesinde hız" güncellemesidir, adı tarihseldir. Böylece
`NavigationFilter`in hız yolu değişmeden aynı yere takılır.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.core.frames import cross3
from uwsim.environment.seabed import seabed_from_env


@dataclass
class VelocityAid:
    """Yer referanslı hız yardımı (görsel odometri / optik akış).

    Attributes:
        sigma: Eksen başına beyaz gürültü σ'sı (m/s), irtifadan bağımsız
            kısım. Stereo VIO için tek terim budur.
        sigma_per_meter: Eksen başına, **irtifayla orantılı** σ
            ((m/s)/m). Optik akışın ayırt edici terimi; stereo VIO'da 0.
        scale_error: Sistematik ölçek hatası (oran), **irtifadan
            bağımsız** kısım. Düz pencere kırılması kalibre
            edilmemişse ~0.33 mertebesinde olabilir (havada kalibre,
            f_etkin = n·f); suda perspektif kalibrasyonuyla ~0.075;
            kırılma modeliyle ~0.002.
        scale_error_per_meter: Ölçek hatasının **sahne mesafesiyle**
            büyüyen kısmı (1/m). Perspektif modelin kırılma artığı
            mesafeye bağlıdır (ECCV Şekil 7: 4 m'de %7,5). Toplam
            `k = scale_error + scale_error_per_meter · irtifa`.
        bias_sigma: İlintili hata bileşeninin kararlı hâl σ'sı (m/s).
        bias_tau: O bileşenin ilinti zaman sabiti (s).
        min_altitude: Altında kilit yok (odak / çok yakın).
        max_altitude: Üstünde kilit yok. Kamera için bu **görüş
            mesafesidir**, akustik menzil değil.
        dropout: Örnek başına kilit kaybı olasılığı (dokusuz zemin,
            bulanıklık, hızlı dönüş).
        position: Sensörün gövde çerçevesindeki konumu (kol etkisi).
    """

    name: str = "vio"
    rate_hz: float = 15.0
    sigma: np.ndarray = field(default_factory=lambda: np.full(3, 0.02))
    sigma_per_meter: np.ndarray = field(default_factory=lambda: np.zeros(3))
    scale_error: float = 0.0
    scale_error_per_meter: float = 0.0
    bias_sigma: float = 0.0
    bias_tau: float = 60.0
    min_altitude: float = 0.2
    # Görüş mesafesi, akustik menzil değil: liman suyunda 0,5-2 m
    # (docs/ARASTIRMA_FAZ1.md Eksen 8). Eski 4,0 dört kat iyimserdi.
    max_altitude: float = 2.0
    dropout: float = 0.0
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    latency: float = 0.0
    jitter: float = 0.0

    def __post_init__(self) -> None:
        self.sigma = np.atleast_1d(np.asarray(self.sigma, dtype=float)).reshape(3)
        self.sigma_per_meter = np.atleast_1d(np.asarray(self.sigma_per_meter, dtype=float)).reshape(
            3
        )
        self.position = np.asarray(self.position, dtype=float).reshape(3)
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")
        if np.any(self.sigma < 0.0) or np.any(self.sigma_per_meter < 0.0):
            raise ValueError("σ negatif olamaz")
        if self.bias_sigma > 0.0 and self.bias_tau <= 0.0:
            raise ValueError("bias_sigma verildiyse bias_tau pozitif olmalı")
        if self.max_altitude <= self.min_altitude:
            raise ValueError("max_altitude, min_altitude'dan büyük olmalı")
        if not 0.0 <= self.dropout <= 1.0:
            raise ValueError("dropout [0, 1] aralığında olmalı")
        self._bias = np.zeros(3)
        self._last_t: float | None = None

    def altitude(self, truth, env) -> float:
        """Zemine dik mesafe (m); zemin tanımsızsa `inf`."""
        seabed = seabed_from_env(env)
        if seabed is None:
            return float("inf")
        origin = np.asarray(truth.p_n, dtype=float) + truth.rotation @ self.position
        return float(seabed.altitude(origin))

    def _advance_bias(self, t: float, rng) -> np.ndarray:
        """Gauss-Markov bias'ı örnekler arasında ilerletir.

        Kararlı hâl σ'sı `bias_sigma` olacak şekilde ölçeklenir:
        `b ← a·b + √(1−a²)·σ·w`, `a = exp(−Δt/τ)`. Bu ayrıklaştırma
        örnekleme oranından bağımsızdır; `σ·√Δt` yazmak olmazdı, o
        rastgele yürüyüştür ve sınırsız büyür.
        """
        if self.bias_sigma <= 0.0:
            return self._bias
        dt = 0.0 if self._last_t is None else max(0.0, float(t) - self._last_t)
        self._last_t = float(t)
        if dt <= 0.0:
            if not self._bias.any():
                self._bias = rng.normal(0.0, self.bias_sigma, 3)
            return self._bias
        a = float(np.exp(-dt / self.bias_tau))
        self._bias = a * self._bias + np.sqrt(max(0.0, 1.0 - a * a)) * rng.normal(
            0.0, self.bias_sigma, 3
        )
        return self._bias

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        altitude = self.altitude(truth, env)
        bias = self._advance_bias(t, rng)

        locked = np.isfinite(altitude) and self.min_altitude <= altitude <= self.max_altitude
        if locked and self.dropout > 0.0:
            locked = bool(rng.random() >= self.dropout)

        if not locked:
            return [
                Measurement(f"{self.name}.ground", t, np.zeros(3), valid=False, sigma=np.zeros(3)),
                Measurement(f"{self.name}.lock", t, [0.0], sigma=[0.0]),
                Measurement(f"{self.name}.altitude", t, [altitude], sigma=[0.0]),
            ]

        lever = cross3(np.asarray(truth.omega_b, dtype=float), self.position)
        v_true = np.asarray(truth.v_b, dtype=float) + lever

        sigma = self.sigma + self.sigma_per_meter * float(altitude)
        noise = rng.normal(0.0, 1.0, 3) * sigma
        # Ölçek hatası iki parçalıdır: kalibrasyondan gelen sabit kısım
        # ve perspektif modelin **mesafeye bağlı** kırılma artığı.
        scale = self.scale_error + self.scale_error_per_meter * float(altitude)
        v_meas = (1.0 + scale) * v_true + bias + noise

        return [
            Measurement(f"{self.name}.ground", t, v_meas, valid=True, sigma=sigma),
            Measurement(f"{self.name}.lock", t, [1.0], sigma=[0.0]),
            Measurement(f"{self.name}.altitude", t, [altitude], sigma=[0.0]),
        ]
