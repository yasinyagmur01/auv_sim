"""GPS/GNSS -- yalnızca anten su üstündeyken (SIM_SPEC_2 2.5).

Görevin omurgası budur: araç su altında **konumunu bilemez**, yalnızca ölü
hesapla yürür; yüzeye çıktığında GPS fix'i hatayı sıfırlar. Fix'in bedava
olmaması (TTFF) doğrudan puana yazılır, çünkü `SP = GP × (kalan/600)`.

Üç gerçekçilik kaynağı:

1. **Yüzey kapısı.** Anten gövdede `position` kadar ötedeyse

       z_anten = (p_n + R(q)·r_gps)[2]

   ve fix ancak `z_anten < −η(t, x, y)` iken mümkündür: NED'de negatif z
   su üstüdür ama "su üstü"nün sınırı **o andaki serbest yüzeydir**,
   ortalama seviye değil. Dalga yoksa η = 0 ve kapı birebir eski
   `z_anten < 0` koşuluna iner. Araç yatıkken anten suya girebilir:
   kapı yönelime de bağlıdır.

   Dalganın buradaki sonucu bir **kesinti**dir: tepe geçerken anten
   ıslanır, fix düşer ve yüzeyde kalma süresi sayacı (TTFF) sıfırlanır
   (karar 223). Yarım metrelik bir deniz, 0.35 m'lik yüzeye çıkış
   eşiğiyle birlikte tam bu yüzden puana yazılır.
2. **TTFF (fix süresi).** Yüzeye çıktıktan sonra `ttff` saniye boyunca fix
   yoktur. Suya girince sayaç sıfırlanır: her yüzeye çıkış bedeli yeniden
   öder. `warm_ttff` sıcak başlatma için kullanılır (kısa süre su altında
   kalındıysa).
3. **Hata beyaz değildir.** Gerçek GNSS hatası dakikalar mertebesinde
   **ilintilidir** (iyonosfer, çoklu yol, uydu geometrisi). Gauss-Markov
   birinci derece süreç + beyaz bileşen:

       e ← e·exp(−Δt/τ) + σ_corr·√(1 − exp(−2Δt/τ))·N(0,1)

   Beyaz varsayımı kestirimciyi **iyimser** yapar: filtre art arda gelen
   ölçümleri bağımsız sanıp kovaryansını fazla düşürür. T29 (NEES) tam
   olarak bu hatayı yakalar.

Yayınlanan ölçümler: `<ad>` (yatay konum, NED x-y) ve `<ad>.fix` (0/1).
Dikey bileşen yayınlanmaz: GNSS'in dikey hatası yatayın 2-3 katıdır ve
araçta zaten basınç sensörü var -- dikeyi GNSS'ten almak kötü mühendisliktir.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.environment.waves import surface_depth


@dataclass
class Gnss:
    """Yüzeyde çalışan GNSS alıcısı.

    Attributes:
        ttff: Soğuk fix süresi (s) -- yüzeye çıkıştan ilk fix'e.
        warm_ttff: Sıcak fix süresi (s); su altında `warm_hold`dan az
            kalındıysa bu kullanılır.
        warm_hold: Sıcak başlatmanın geçerli olduğu en uzun su altı süresi (s).
        sigma_white: Beyaz yatay hata (m).
        sigma_corr: İlintili yatay hata genliği (m).
        tau_corr: İlinti zaman sabiti (s).
        position: Antenin gövde çerçevesindeki konumu (m).
    """

    name: str = "gnss"
    rate_hz: float = 1.0
    ttff: float = 0.0
    warm_ttff: float = 0.0
    warm_hold: float = 0.0
    sigma_white: float = 0.0
    sigma_corr: float = 0.0
    tau_corr: float = 60.0
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    latency: float = 0.0
    jitter: float = 0.0
    _error: np.ndarray = field(init=False, repr=False)
    _surface_since: float | None = field(init=False, repr=False, default=None)
    _submerged_since: float | None = field(init=False, repr=False, default=None)
    _last_t: float | None = field(init=False, repr=False, default=None)

    def __post_init__(self) -> None:
        self.position = np.asarray(self.position, dtype=float).reshape(3)
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")
        if self.tau_corr <= 0.0:
            raise ValueError("tau_corr pozitif olmalı")
        self.reset()

    def reset(self) -> None:
        self._error = np.zeros(2)
        self._surface_since = None
        self._submerged_since = None
        self._last_t = None

    @property
    def dt(self) -> float:
        return 1.0 / float(self.rate_hz)

    def antenna_position(self, truth) -> np.ndarray:
        """Antenin NED konumu (m). Dalga yükselmesi yatay konuma bağlı."""
        p_n = np.asarray(truth.p_n, dtype=float).reshape(3)
        if not self.position.any():
            return p_n
        return p_n + truth.rotation @ self.position

    def antenna_depth(self, truth) -> float:
        """Antenin derinliği (m, NED +z). Negatifse ortalama seviyenin üstünde."""
        if not self.position.any():
            return float(truth.depth)
        return float(self.antenna_position(truth)[2])

    def is_dry(self, t: float, truth, env) -> bool:
        """Anten o anda sudan çıkmış mı? Kapı serbest yüzeye göredir."""
        p_ant = self.antenna_position(truth)
        return bool(float(p_ant[2]) < surface_depth(env, t, p_ant))

    def _advance_error(self, dt: float, rng) -> np.ndarray:
        """Gauss-Markov ilintili hatayı bir adım ilerletir."""
        if self.sigma_corr > 0.0 and dt > 0.0:
            decay = math.exp(-dt / float(self.tau_corr))
            drive = self.sigma_corr * math.sqrt(max(1.0 - decay * decay, 0.0))
            self._error = decay * self._error + drive * rng.normal(0.0, 1.0, 2)
        return self._error

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        dt = self.dt if self._last_t is None else max(float(t) - self._last_t, 0.0)
        self._last_t = float(t)

        above = self.is_dry(t, truth, env)
        if above:
            if self._surface_since is None:
                # Yeni yüzeye çıkış: su altında ne kadar kalındığına göre
                # soğuk ya da sıcak fix süresi geçerli olur.
                submerged_for = (
                    float("inf")
                    if self._submerged_since is None
                    else float(t) - self._submerged_since
                )
                self._surface_since = float(t)
                self._required = (
                    float(self.warm_ttff) if submerged_for <= self.warm_hold else float(self.ttff)
                )
            self._submerged_since = None
            elapsed = float(t) - self._surface_since
            has_fix = elapsed >= getattr(self, "_required", float(self.ttff))
        else:
            if self._submerged_since is None:
                self._submerged_since = float(t)
            self._surface_since = None
            has_fix = False

        error = self._advance_error(dt, rng).copy()
        if not has_fix:
            return [
                Measurement(self.name, t, np.zeros(2), valid=False, sigma=np.zeros(2)),
                Measurement(f"{self.name}.fix", t, [0.0], sigma=[0.0]),
            ]

        pos = np.asarray(truth.p_n, dtype=float)[0:2] + error
        if self.sigma_white > 0.0:
            pos = pos + rng.normal(0.0, self.sigma_white, 2)
        # Beyan edilen σ, iki bileşenin bileşkesi. İlintili kısmı beyaz gibi
        # beyan etmek kestirimciyi iyimser yapar -- T29'un aradığı hata.
        sigma = float(math.hypot(self.sigma_white, self.sigma_corr))
        return [
            Measurement(self.name, t, pos, valid=True, sigma=np.full(2, sigma)),
            Measurement(f"{self.name}.fix", t, [1.0], sigma=[0.0]),
        ]
