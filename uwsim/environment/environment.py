"""Ortam parametreleri (SIM_SPEC Bölüm 5).

M0–M4 kapsamı: ρ, g, NED'de sabit akıntı, düz zemin derinliği. Görüş
mesafesi, ses hızı ve manyetik alan şemada yer tutar ama kullanılmaz.

Dalga (M12) burada **modele** çevrilir: dosyada `waves` bloğu varsa
`extra["waves"]` bir `AiryWaves` alanı taşır ve simülatör, derinlik
sensörü ile GPS onu oradan okur. Blok yoksa anahtar hiç yoktur ve her
şey M0–M4 davranışında kalır.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from uwsim.params.schema import ParamError, ParamSpec


@dataclass(frozen=True, eq=False)
class EnvParams:
    """Değişmez ortam parametreleri (SI).

    Attributes:
        rho: Su yoğunluğu (kg/m³).
        g: Yerçekimi ivmesi (m/s²).
        current_n: NED'de sabit akıntı vektörü (m/s). Dönmesiz kabul edilir.
        flat_depth: Düz zemin derinliği (m) ya da None (zemin modellenmiyor).
    """

    name: str
    rho: float
    g: float
    current_n: np.ndarray
    flat_depth: float | None = None
    config_hash: str = ""
    extra: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        cur = np.array(np.asarray(self.current_n, dtype=float).reshape(3))
        cur.setflags(write=False)
        object.__setattr__(self, "current_n", cur)
        if self.rho <= 0:
            raise ParamError(f"rho pozitif olmalı, {self.rho} geldi")
        if self.g <= 0:
            raise ParamError(f"g pozitif olmalı, {self.g} geldi")

    def altitude(self, depth_z: float) -> float:
        """Zeminden yükseklik (irtifa, m). Şartname Madde 7.2.2: Oto İrtifa.

        NED'de z aşağı pozitif olduğundan irtifa = zemin derinliği − z.
        Zemin tanımlı değilse `float('inf')` döner.

        Varsayım: zemin düzdür. Şartname Madde 4.2.1 zeminin eğimli veya
        engebeli olabileceğini söyler; yükseklik haritası sonraki aşamada.
        """
        if self.flat_depth is None:
            return float("inf")
        return float(self.flat_depth) - float(depth_z)


def build_env(spec: ParamSpec, values: Mapping[str, Any] | None = None) -> EnvParams:
    """`ParamSpec` -> değişmez `EnvParams`.

    Args:
        spec: `loader.load_env_spec` çıktısı.
        values: Örneklenmiş değerler (`sampling.sample_spec` çıktısı); None ise
            nominal değerler kullanılır.
    """
    vals = dict(values) if values is not None else {n: p.value for n, p in spec.params.items()}

    current = vals.get("current_n")
    flat = vals.get("seabed.flat_depth")
    extra = dict(spec.extra)
    if "waves_options" in extra or any(k.startswith("waves.") for k in vals):
        # Dalga alanı burada kurulur, yükleyicide değil: su derinliği
        # verilmemişse zemin derinliğinden türüyor ve o değer de bu
        # fonksiyonun elinde (örneklenmiş hâliyle).
        from uwsim.environment.waves import waves_from_values

        extra["waves"] = waves_from_values(
            vals,
            extra.get("waves_options", {}),
            g=float(vals["g"]),
            flat_depth=None if flat is None else float(flat),
        )
    return EnvParams(
        name=spec.name,
        rho=float(vals["rho"]),
        g=float(vals["g"]),
        current_n=np.zeros(3) if current is None else np.asarray(current, dtype=float),
        flat_depth=None if flat is None else float(flat),
        config_hash=spec.config_hash,
        extra=extra,
    )
