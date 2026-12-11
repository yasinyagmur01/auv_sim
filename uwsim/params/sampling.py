"""Monte Carlo örnekleme (seed'li, deterministik).

Determinizm kuralları (SIM_SPEC 2.3 ve T9):

* Aynı seed + aynı konfigürasyon -> birebir aynı örnek.
* Parametreler **alfabetik adla** sıralanarak çekilir; böylece YAML'daki
  anahtar sırası değişse de sonuç değişmez.
* Belirsizliği olmayan (ya da sigma = 0 olan) parametre **hiç rastgelelik
  tüketmez** ve nominal değerini birebir korur. Yeni bir belirsizlik eklemek
  yalnızca o parametreden sonraki çekimleri etkiler.
"""

from __future__ import annotations

import logging

import numpy as np

from uwsim.params.schema import Param, ParamSpec

log = logging.getLogger(__name__)

#: Pozitif olması gereken bir parametre negatife düşerse nominalin bu oranına
#: kırpılır (SIM_SPEC 7.2). Sıfır nominalde kırpma tabanı da sıfırdır.
POSITIVE_FLOOR_FRAC = 1e-6


def make_rng(seed: int | None = None) -> np.random.Generator:
    """Seed'li rastgele sayı üreteci. Aynı seed -> aynı dizi."""
    return np.random.default_rng(seed)


def sample_value(param: Param, rng: np.random.Generator) -> float | np.ndarray:
    """Tek parametreden bir örnek çeker.

    Varsayımlar:
        * `sigma` / `sigma_pct` normal dağılım, `range` düzgün dağılım.
        * `sigma_pct`, bileşen başına `|nominal| * pct/100` std demektir; bu
          yüzden nominali sıfır olan bileşenler sıfır kalır (ör. atalet
          tensörünün köşegen dışı sıfırları bozulmaz).
        * Vektör/matris parametrelerde bileşenler **bağımsız** çekilir
          (korelasyon modellenmez).
    """
    nominal = np.asarray(param.value, dtype=float)

    if not param.has_uncertainty:
        return float(nominal) if nominal.ndim == 0 else nominal.copy()

    if param.range is not None:
        lo, hi = float(param.range[0]), float(param.range[1])
        out = rng.uniform(lo, hi, size=nominal.shape)
    elif param.sigma is not None:
        out = rng.normal(nominal, np.broadcast_to(param.sigma, nominal.shape))
    else:
        scale = np.abs(nominal) * (float(param.sigma_pct) / 100.0)
        out = rng.normal(nominal, scale)

    out = np.asarray(out, dtype=float)

    if param.positive:
        floor = POSITIVE_FLOOR_FRAC * np.abs(nominal)
        clipped = np.maximum(out, floor)
        n_clipped = int(np.count_nonzero(clipped != out))
        if n_clipped:
            log.warning(
                "%s: pozitif olması gereken %d bileşen negatif/sıfır çekildi, "
                "kırpıldı (taban = %g x |nominal|)",
                param.name,
                n_clipped,
                POSITIVE_FLOOR_FRAC,
            )
        out = clipped

    return float(out) if out.ndim == 0 else out


def sample_spec(spec: ParamSpec, rng: np.random.Generator) -> dict[str, float | np.ndarray]:
    """Spesifikasyondaki her parametreden bir örnek çeker.

    Dönen sözlüğün anahtarları `spec.params` ile birebir aynıdır; belirsizliği
    tanımsız olanlar nominal kalır.
    """
    return {name: sample_value(spec.params[name], rng) for name in sorted(spec.params)}


def sample(spec: ParamSpec, rng: np.random.Generator) -> dict[str, float | np.ndarray]:
    """`sample_spec` için SIM_SPEC 7.3'teki kısa ad."""
    return sample_spec(spec, rng)


def sample_env(spec: ParamSpec, rng: np.random.Generator):
    """Ortam spesifikasyonundan örneklenmiş `EnvParams` kurar."""
    from uwsim.environment.environment import build_env

    return build_env(spec, sample_spec(spec, rng))


def sample_vehicle(spec: ParamSpec, env, rng: np.random.Generator):
    """Araç spesifikasyonundan örneklenmiş `VehicleParams` kurar.

    Not: itici konum/yön vektörleri çıplak liste olarak verildiğinde belirsizlik
    taşımaz, bu yüzden geometri nominal kalır (bkz. docs/DECISIONS.md).
    """
    from uwsim.params.loader import build_vehicle

    return build_vehicle(spec, env, sample_spec(spec, rng))
