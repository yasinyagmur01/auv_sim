"""Filtre tutarlılığı: NEES ve NIS (T29).

Bir kestirimcinin **ortalama hatası** küçük olabilir ve filtre yine de
yanlış olabilir: kovaryansı olduğundan küçük raporlayan bir filtre, hatası
makul görünse bile "nerede olduğumu ±0.1 m biliyorum" diye yalan söyler ve
görev kararını bozar. Doğru soru, hatanın **beyan edilen belirsizlikle
tutarlı** olup olmadığıdır.

İki standart ölçüt (Bar-Shalom, *Estimation with Applications to Tracking
and Navigation*, Bölüm 5.4):

* **NEES** = `eᵀ P⁻¹ e`, `e` gerçek durum hatası. Doğru bir filtrede
  beklenen değeri durum boyutudur (`dof`) ve `N` bağımsız koşunun
  ortalaması `χ²(N·dof)/N` dağılır.
* **NIS** = `rᵀ S⁻¹ r`, `r` yenilik (innovation). NEES'in avantajı yok:
  gerçek durum gerekir. NIS'in avantajı **gerçek durum gerektirmemesi**,
  yani sahada da ölçülebilmesidir.

İkisini birlikte raporlamak gerekir: NIS tutarlı ama NEES tutarsızsa
ölçüm modelleri uyumlu ama süreç gürültüsü yanlıştır.

**Bu izleyici fizik tarafında durur.** NEES gerçek durumu gerektirir ve
otonomi onu göremez (T16). `run_closed_loop`un `plant` kancası gerçek
durumu alır, o yüzden izleyici oraya takılır. Otonominin içine koymak
mimariyi bozardı -- ölçmek istediğimiz şeyi ölçülemez hâle getirerek.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

#: NEES/NIS bandı için varsayılan iki yanlı anlamlılık düzeyi.
DEFAULT_ALPHA = 0.05


def chi2_band(dof: int, n_samples: int = 1, alpha: float = DEFAULT_ALPHA) -> tuple[float, float]:
    """`n_samples` bağımsız NEES örneğinin ortalaması için `(alt, üst)` bant.

    `N` bağımsız örneğin toplamı `χ²(N·dof)` dağılır; ortalama için bant
    `N`'e bölünür. `N` büyüdükçe bant **daralır** -- 3 koşuyla tutarlılık
    iddia etmek mümkün değildir (karar 53'ün aynı mantığı: σ'nın kendi
    bağıl hatası `1/√(2(N−1))`).
    """
    from scipy.stats import chi2

    if dof < 1 or n_samples < 1:
        raise ValueError("dof ve n_samples en az 1 olmalı")
    total = dof * n_samples
    lo = chi2.ppf(alpha / 2.0, total) / n_samples
    hi = chi2.ppf(1.0 - alpha / 2.0, total) / n_samples
    return float(lo), float(hi)


@dataclass
class ConsistencyResult:
    """Bir tutarlılık değerlendirmesi.

    Attributes:
        mean: Örneklerin ortalaması.
        dof: Serbestlik derecesi.
        n: Örnek sayısı.
        band: `(alt, üst)` %95 bandı.
    """

    mean: float
    dof: int
    n: int
    band: tuple[float, float]

    @property
    def consistent(self) -> bool:
        return self.band[0] <= self.mean <= self.band[1]

    @property
    def verdict(self) -> str:
        if self.consistent:
            return "tutarlı"
        return "iyimser (kovaryans küçük)" if self.mean > self.band[1] else "karamsar"

    def __str__(self) -> str:
        return (
            f"ortalama {self.mean:.3f}, dof {self.dof}, n {self.n}, "
            f"band [{self.band[0]:.3f}, {self.band[1]:.3f}] -> {self.verdict}"
        )


def evaluate(samples, dof: int, alpha: float = DEFAULT_ALPHA) -> ConsistencyResult:
    """Örnek dizisini χ² bandına göre değerlendirir.

    Önemli uyarı: ardışık NEES örnekleri **bağımsız değildir** (filtre
    durumu zamanla ilintilidir), o yüzden tek bir koşudan alınan yüzlerce
    örneği bağımsız saymak bandı haksız biçimde daraltır. Doğru kullanım,
    her koşudan **bir** örnek alıp koşular arasında ortalamaktır; bu
    fonksiyon `n`i verilen örnek sayısı olarak alır ve bağımsızlığı
    çağırana bırakır.
    """
    arr = np.asarray(list(samples), dtype=float)
    if arr.size == 0:
        raise ValueError("örnek yok")
    return ConsistencyResult(
        mean=float(arr.mean()), dof=int(dof), n=int(arr.size), band=chi2_band(dof, arr.size, alpha)
    )


@dataclass
class NeesMonitor:
    """`run_closed_loop`un fizik tarafına takılan NEES/NIS izleyicisi.

    Args:
        estimator: `EskfEstimator` (içindeki `filter`e erişir).
        imu: Gerçek bias'ları okunacak `Imu` nesnesi; None ise bias
            bileşenleri NEES'e **katılmaz**. Bias'ı gerçeğiyle
            karşılaştırmadan NEES hesaplamak, kestirilmeyen durumları
            görmezden gelmek demektir ve testi kolaylaştırır.
        skip: Baştan bu kadar saniye atlanır. Filtre başlangıç
            kovaryansından oturana kadar NEES anlamsızdır.
    """

    estimator: object
    imu: object | None = None
    skip: float = 5.0
    times: list[float] = field(default_factory=list)
    nees: list[float] = field(default_factory=list)
    errors: list[np.ndarray] = field(default_factory=list)

    def reset(self) -> None:
        self.times = []
        self.nees = []
        self.errors = []

    @property
    def dof(self) -> int:
        """NEES'in serbestlik derecesi: konum+yönelim+hız (9), bias varsa +6."""
        return 15 if self.imu is not None else 9

    def step(self, t: float, dt: float, command, state, sim) -> dict:
        if t < self.skip:
            return {}
        filt = self.estimator.filter
        true_b_g = None if self.imu is None else self.imu.gyro_bias
        true_b_a = None if self.imu is None else self.imu.accel_bias
        value = filt.nees(state.p_n, state.q, state.rotation @ state.v_b, true_b_g, true_b_a)
        self.times.append(float(t))
        self.nees.append(float(value))
        self.errors.append(
            np.concatenate(
                [
                    state.p_n - filt.nominal.p_n,
                    (state.rotation @ state.v_b) - filt.nominal.v_n,
                ]
            )
        )
        return {"nees": np.array([value])}

    def result(self, alpha: float = DEFAULT_ALPHA, stride: int | None = None) -> ConsistencyResult:
        """Tek koşunun NEES değerlendirmesi.

        `stride` verilirse örnekler seyreltilir; ardışık örneklerin
        ilintisini azaltmanın kaba ama dürüst yolu. Yine de tam bağımsızlık
        iddia edilmez -- çok koşulu değerlendirme için `evaluate` kullanın.
        """
        samples = self.nees if stride is None else self.nees[::stride]
        return evaluate(samples, self.dof, alpha)

    def position_rmse(self) -> float:
        """Konum RMSE'si (m) -- T30'un ölçütü."""
        if not self.errors:
            raise ValueError("örnek yok")
        arr = np.asarray(self.errors)[:, 0:3]
        return float(np.sqrt(np.mean(np.sum(arr**2, axis=1))))

    def horizontal_rmse(self) -> float:
        """Yatay konum RMSE'si (m). DVL'in değeri burada görünür."""
        if not self.errors:
            raise ValueError("örnek yok")
        arr = np.asarray(self.errors)[:, 0:2]
        return float(np.sqrt(np.mean(np.sum(arr**2, axis=1))))


def nis_result(filt, name: str, alpha: float = DEFAULT_ALPHA, skip: int = 20) -> ConsistencyResult:
    """Bir ölçüm kanalının NIS değerlendirmesi.

    `skip`, baştaki geçici rejimi atar. Reddedilen (kapıdan geçmeyen)
    güncellemeler **dahil edilmez**: onların yeniliği zaten aykırı sayıldı
    ve ortalamayı şişirerek tutarlılığı sahte biçimde bozardı.
    """
    reports = [r for r in filt.reports_of(name) if r.accepted][skip:]
    if not reports:
        raise ValueError(f"{name} için kabul edilmiş güncelleme yok")
    dof = reports[0].dof
    return evaluate([r.nis for r in reports], dof, alpha)
