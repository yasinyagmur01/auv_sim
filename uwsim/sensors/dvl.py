"""DVL -- dört huzmeli Doppler hız günlüğü (SIM_SPEC_2 2.4).

**Çoğu simülasyonun atladığı ayrım burada.** DVL iki farklı büyüklükten
birini ölçer ve hangisini ölçtüğü zemine kilitlenip kilitlenmediğine bağlıdır:

* **Bottom lock** (zemine kilitli): **yere göre** hız. Gövde çerçevesinde bu
  tam olarak `v_b`'dir, çünkü `ṗ_n = R·v_b` ve `Rᵀ·ṗ_n = v_b`.
* **Water track** (zemin menzil dışı): **suya göre** hız, yani `ν_r`'nin
  öteleme kısmı.

Akıntı varken bu ikisi farklıdır ve kestirimci hangisini aldığını bilmezse
konum hatası `akıntı × süre` kadar birikir: 0.3 m/s akıntıda 10 dakikada
180 m. Bu yüzden iki durum **ayrı ölçüm adlarıyla** yayınlanır
(`<ad>.ground`, `<ad>.water`) -- tek bir "hız" kanalı yayınlamak,
kestirimcinin bu ayrımı görmesini imkânsız kılardı.

**Huzme geometrisi hatayı yönsel yapar.** Janus düzeni: dört huzme, gövde
z ekseninden `beam_angle` kadar eğik, azimutlar 45°/135°/225°/315°. Her
huzme yalnızca kendi yönündeki hız bileşenini ölçer:

    v_i = d_i · (v_ref + ω × r_i) + n_i

Üç bilinmeyen, dört denklem: en küçük kareler. Hata kovaryansı
`σ² · (DᵀD)⁻¹` olur ve dikey bileşenin belirsizliği yataydan **farklıdır**.
Köşegen bir σ ile taklit etmek bu anizotropiyi yok eder; burada huzme
bazında gürültü üretilip geometriden geri çözülür, yani anizotropi
kendiliğinden doğar ve beyan edilen `sigma` da ondan türetilir.

**Eğim zarfı (`max_tilt`) satın alma kararını değiştiren kalemdir.**
Üreticiler kilidin geçerli olduğu bir eğim aralığı veriyor ve bu
aralık dar: Cerulean Tracker 650 **0-10°**, DVL-75 0-20° (dikeyden).
Ölçülen görev koşusunda eğim p95'i 4,5°, maksimumu 6,2° -- yani
manevra sırasında Tracker 650 zarfın kenarında dolaşıyor.
`half_angle` koni modeli bunu yakalamaz: huzmeler hâlâ zemini görür,
ama üreticinin doğruluk iddiası o açıda geçerli değildir. Varsayılan
`inf` (zarf yok) çünkü eski dosyalar bir zarf beyan etmiyor; beyan
edilmemiş bir sınırı sessizce uygulamak eski ölçümleri geçersiz
kılardı. Kaynak: `docs/ARASTIRMA_FAZ1.md` §4.2, Cerulean genel
özellikler.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.core.frames import cross3
from uwsim.core.simulator import relative_velocity
from uwsim.environment.seabed import seabed_from_env
from uwsim.environment.waves import fluid_velocity_n

#: Janus düzeninde dört huzmenin azimutları (rad).
JANUS_AZIMUTHS = (math.pi / 4.0, 3 * math.pi / 4.0, 5 * math.pi / 4.0, 7 * math.pi / 4.0)


def beam_directions(beam_angle: float, azimuths=JANUS_AZIMUTHS) -> np.ndarray:
    """(n, 3) huzme birim yönleri, gövde çerçevesinde (z aşağı).

    `beam_angle` gövde z ekseninden sapmadır; 0 bütün huzmeleri dikey yapar
    ve o durumda yatay hız **gözlemlenemez** (matris tekil olur).
    """
    beta = float(beam_angle)
    s, c = math.sin(beta), math.cos(beta)
    return np.array([[s * math.cos(a), s * math.sin(a), c] for a in azimuths])


@dataclass
class Dvl:
    """Dört huzmeli DVL.

    Attributes:
        beam_angle: Huzmelerin gövde z ekseninden sapması (rad). Tipik 20-30°.
        min_range, max_range: Huzme başına menzil kapısı (m).
        beam_sigma: Huzme başına radyal hız gürültüsü (m/s).
        beam_dropout: Huzme başına kayıp olasılığı.
        min_beams: Çözüm için gereken en az huzme sayısı (3).
        position: DVL'nin gövde çerçevesindeki konumu (m).
        allow_water_track: Zemin menzil dışındayken suya göre hız ölçülsün mü.
        max_tilt: Kilidin geçerli olduğu en büyük eğim (rad, dikeyden).
            Üstünde ölçüm **yoktur** (`valid=False`), çünkü üreticinin
            doğruluk iddiası o açıda geçerli değildir. `inf` = zarf
            beyan edilmemiş.
    """

    name: str = "dvl"
    rate_hz: float = 8.0
    beam_angle: float = math.radians(30.0)
    min_range: float = 0.3
    max_range: float = 60.0
    beam_sigma: float = 0.0
    beam_dropout: float = 0.0
    min_beams: int = 3
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    allow_water_track: bool = True
    max_tilt: float = float("inf")
    latency: float = 0.0
    jitter: float = 0.0

    def __post_init__(self) -> None:
        self.position = np.asarray(self.position, dtype=float).reshape(3)
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")
        if not 0.0 < self.beam_angle < math.pi / 2.0:
            raise ValueError("beam_angle (0, 90°) aralığında olmalı; 0'da yatay hız gözlemlenemez")
        if self.min_beams < 3:
            raise ValueError("üç bilinmeyen için en az 3 huzme gerekir")
        if not 0.0 <= self.beam_dropout <= 1.0:
            raise ValueError("beam_dropout [0, 1] aralığında olmalı")
        if self.max_tilt <= 0.0:
            raise ValueError("max_tilt pozitif olmalı (zarf yoksa inf)")
        self._beams = beam_directions(self.beam_angle)
        self._beams.setflags(write=False)

    @property
    def beams(self) -> np.ndarray:
        """(4, 3) huzme yönleri, gövde çerçevesi."""
        return self._beams

    def beam_ranges(self, truth, env) -> np.ndarray:
        """Huzme başına zemine mesafe (m); dönüş yoksa `inf`."""
        seabed = seabed_from_env(env)
        if seabed is None:
            return np.full(len(self._beams), np.inf)
        origin = np.asarray(truth.p_n, dtype=float) + truth.rotation @ self.position
        return np.array([float(seabed.ray_range(origin, truth.rotation @ d)) for d in self._beams])

    def _solve(self, dirs: np.ndarray, radial: np.ndarray, sigma: float):
        """En küçük karelerle hız ve beyan edilen σ.

        Returns:
            (v_est (3,), sigma_est (3,)). σ, `σ_beam² · (DᵀD)⁻¹`'in köşegen
            karekökü -- huzme geometrisinden doğan anizotropi dahil.
        """
        gram = dirs.T @ dirs
        cond = float(np.linalg.cond(gram))
        if not np.isfinite(cond) or cond > 1e10:
            return None, None
        inv = np.linalg.inv(gram)
        v = inv @ (dirs.T @ radial)
        var = (sigma**2) * np.diag(inv) if sigma > 0.0 else np.zeros(3)
        return v, np.sqrt(np.maximum(var, 0.0))

    def tilt(self, truth) -> float:
        """Janus ekseninin (gövde +z) dikeyden sapması (rad).

        Dört huzme gövde z ekseni etrafında simetriktir, yani zarfın
        baktığı eksen gövde +z'dir; eğim gövdenin eğimidir.
        """
        axis_n = truth.rotation @ np.array([0.0, 0.0, 1.0])
        return float(np.arccos(np.clip(abs(float(axis_n[2])), 0.0, 1.0)))

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        if np.isfinite(self.max_tilt) and self.tilt(truth) > self.max_tilt:
            # Eğim zarfının dışı: huzmeler zemini görse bile üreticinin
            # doğruluk iddiası geçerli değil. Sessizce ölçüm üretmek,
            # olmayan bir doğruluğu filtreye beyan etmek olurdu.
            return [
                Measurement(f"{self.name}.ground", t, np.zeros(3), valid=False, sigma=np.zeros(3)),
                Measurement(f"{self.name}.water", t, np.zeros(3), valid=False, sigma=np.zeros(3)),
                Measurement(f"{self.name}.lock", t, [0.0], sigma=[0.0]),
            ]
        ranges = self.beam_ranges(truth, env)
        in_gate = (ranges >= self.min_range) & (ranges <= self.max_range) & np.isfinite(ranges)
        if self.beam_dropout > 0.0:
            in_gate &= rng.random(len(ranges)) >= self.beam_dropout

        omega = np.asarray(truth.omega_b, dtype=float)
        lever = cross3(omega, self.position) if self.position.any() else np.zeros(3)

        locked = int(in_gate.sum()) >= self.min_beams
        if locked:
            v_ref = np.asarray(truth.v_b, dtype=float) + lever
            kind = "ground"
            used = in_gate
        elif self.allow_water_track:
            # Su kilidi suya göre hız okur: akıntı **ve** dalganın
            # yörüngesel hızı birlikte (fluid_velocity_n). Dalgasız
            # ortamda bu birebir env.current_n'dir.
            fluid = fluid_velocity_n(env, t, truth.p_n)
            nu_r = relative_velocity(truth.nu, truth.q, fluid, r_mat=truth.rotation)
            v_ref = nu_r[0:3] + lever
            kind = "water"
            used = np.ones(len(ranges), dtype=bool)
        else:
            return [
                Measurement(f"{self.name}.ground", t, np.zeros(3), valid=False, sigma=np.zeros(3)),
                Measurement(f"{self.name}.lock", t, [0.0], sigma=[0.0]),
            ]

        dirs = self._beams[used]
        radial = dirs @ v_ref
        if self.beam_sigma > 0.0:
            radial = radial + rng.normal(0.0, self.beam_sigma, dirs.shape[0])
        v_est, sigma_est = self._solve(dirs, radial, self.beam_sigma)

        if v_est is None:
            return [
                Measurement(f"{self.name}.{kind}", t, np.zeros(3), valid=False, sigma=np.zeros(3)),
                Measurement(f"{self.name}.lock", t, [0.0], sigma=[0.0]),
            ]

        other = "water" if kind == "ground" else "ground"
        return [
            Measurement(f"{self.name}.{kind}", t, v_est, valid=True, sigma=sigma_est),
            # Diğer kanal açıkça geçersiz yayınlanır: kestirimci "hız ölçümü
            # geldi" diye alıp yanlış referansı kullanmasın.
            Measurement(f"{self.name}.{other}", t, np.zeros(3), valid=False, sigma=np.zeros(3)),
            Measurement(f"{self.name}.lock", t, [1.0 if locked else 0.0], sigma=[0.0]),
            Measurement(f"{self.name}.n_beams", t, [float(int(used.sum()))], sigma=[0.0]),
        ]
