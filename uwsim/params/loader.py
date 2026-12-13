"""YAML -> SI yükleyici: birim kontrolü, zorunlu alanlar, türetilmiş parametreler.

İki aşamalı tasarım:

1. `load_*_spec(path)` -> `ParamSpec`: YAML okunur, her değer SI'ya çevrilir,
   boyutlar doğrulanır, zorunlu alanlar (`unit`, `source`) aranır. Burada
   hiçbir fizik hesabı yapılmaz.
2. `build_*(spec, ...)` -> değişmez `VehicleParams` / `EnvParams`: türetilmiş
   nicelikler (M_RB, M_A, M, M^-1, B_thr, d_quad) bir kez hesaplanır.

Bu ayrım sayesinde Monte Carlo örneklemesi aynı `build_*` yolunu kullanır
(`uwsim.params.sampling`), yani nominal koşu ile örneklenmiş koşu arasında
hesap yolu farkı olmaz.
"""

from __future__ import annotations

import hashlib
import json
import logging
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from uwsim.environment.environment import EnvParams, build_env
from uwsim.params.schema import Param, ParamError, ParamSpec
from uwsim.params.units import (
    DIM_ANGLE,
    DIM_DIMENSIONLESS,
    DIM_FORCE,
    DIM_INERTIA,
    DIM_LENGTH,
    DIM_MASS,
    DIM_TIME,
    DIM_VELOCITY,
    DIM_VOLTAGE,
    UnitError,
    to_si,
)
from uwsim.physics import added_mass, damping, hydrostatics, rigid_body
from uwsim.physics import thrusters as thrusters_mod

log = logging.getLogger(__name__)

_UNC_KEYS = ("sigma", "sigma_pct", "range", "distribution")

#: Desteklenen örnekleme dağılımları (SIM_SPEC_2 §5.4, karar 66).
_DISTRIBUTIONS = frozenset({"normal", "lognormal", "uniform"})

# Fiziksel olarak pozitif olması gereken parametreler (yaprak adına göre).
# Örneklemede pozitif tarafta kırpılırlar (SIM_SPEC 7.2).
_POSITIVE_LEAVES = frozenset(
    {
        "mass",
        "volume",
        "rho",
        "g",
        "area",
        "time_constant",
        "added_mass_diag",
        "linear_diag",
        "roll_pitch_yaw",
        "d_quad",
        "flat_depth",
    }
)


# --------------------------------------------------------------------------- #
# Tek parametre
# --------------------------------------------------------------------------- #


def load_param(name: str, raw: Any, expected: str | None = None) -> Param:
    """Bir parametre bloğunu SI'ya çevirip doğrular.

    Args:
        name: Nokta ile ayrılmış tam ad (hata mesajlarında ve örneklemede kullanılır).
        raw: `{value, unit, source, [sigma|sigma_pct|range]}` sözlüğü.
        expected: Beklenen boyut ifadesi (`units.DIM_*`) ya da None (karışık
            birimli vektörlerde boyut doğrulaması yapılmaz).

    Raises:
        UnitError: birim eksik, tanımsız veya beklenen boyutla uyuşmuyorsa.
        ParamError: `value`/`source` eksikse veya birden fazla belirsizlik varsa.
    """
    if not isinstance(raw, Mapping):
        raise ParamError(f"{name}: parametre bloğu sözlük olmalı, {type(raw).__name__} geldi")
    if "value" not in raw:
        raise ParamError(f"{name}: 'value' alanı zorunludur")
    if "unit" not in raw or raw["unit"] is None:
        raise UnitError(f"{name}: 'unit' alanı zorunludur (boyutsuz için 'dimensionless')")
    source = raw.get("source")
    if not source or not str(source).strip():
        raise ParamError(f"{name}: 'source' alanı zorunludur (değer nereden geldi + tarih)")

    unit = raw["unit"]
    try:
        value = to_si(raw["value"], unit, expected)
    except UnitError as exc:
        raise UnitError(f"{name}: {exc}") from exc

    unknown = set(raw) - {"value", "unit", "source", *_UNC_KEYS}
    if unknown:
        raise ParamError(f"{name}: tanınmayan alan(lar): {sorted(unknown)}")

    sigma = raw.get("sigma")
    if sigma is not None:
        sigma = to_si(sigma, unit, expected)
    rng_ = raw.get("range")
    if rng_ is not None:
        if not isinstance(unit, str):
            raise ParamError(
                f"{name}: 'range' bileşen başına birim listesiyle birlikte kullanılamaz "
                f"(hangi birimde olduğu belirsiz kalır); tek birim kullan"
            )
        rng_ = np.atleast_1d(np.asarray(to_si(rng_, unit, expected), dtype=float))

    sigma_pct = raw.get("sigma_pct")
    distribution = str(raw.get("distribution", "normal")).strip().lower()
    if distribution not in _DISTRIBUTIONS:
        raise ParamError(
            f"{name}: tanınmayan dağılım {distribution!r}; "
            f"geçerli olanlar: {sorted(_DISTRIBUTIONS)}"
        )
    if distribution == "lognormal":
        if rng_ is not None:
            raise ParamError(
                f"{name}: 'range' düzgün dağılım sınırıdır, lognormal ile birlikte "
                f"kullanılamaz; sigma ya da sigma_pct ver"
            )
        if np.any(np.asarray(value, dtype=float) <= 0.0):
            raise ParamError(
                f"{name}: lognormal yalnızca kesin pozitif nominal için tanımlı "
                f"(nominal {np.asarray(value, dtype=float).ravel()})"
            )
    return Param(
        name=name,
        value=value,
        unit=unit,
        source=str(source),
        sigma=None if sigma is None else np.asarray(sigma, dtype=float),
        sigma_pct=None if sigma_pct is None else float(sigma_pct),
        range=rng_,
        positive=name.rsplit(".", 1)[-1] in _POSITIVE_LEAVES,
        distribution=distribution,
    )


# --------------------------------------------------------------------------- #
# Yardımcılar
# --------------------------------------------------------------------------- #


def _read_yaml(path: str | Path) -> dict[str, Any]:
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"konfigürasyon dosyası yok: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ParamError(f"{path}: kök düğüm sözlük olmalı")
    return data


def config_hash(raw: Mapping[str, Any]) -> str:
    """Ham konfigürasyonun kararlı sha256 özeti (loga yazılır)."""
    blob = json.dumps(raw, sort_keys=True, ensure_ascii=False, default=str)
    return hashlib.sha256(blob.encode("utf-8")).hexdigest()


def _require(raw: Mapping[str, Any], key: str, where: str) -> Any:
    if key not in raw:
        raise ParamError(f"{where}: '{key}' alanı zorunludur")
    return raw[key]


def _dig(raw: Mapping[str, Any], dotted: str) -> Any:
    node: Any = raw
    for part in dotted.split("."):
        if not isinstance(node, Mapping) or part not in node:
            return None
        node = node[part]
    return node


# --------------------------------------------------------------------------- #
# Araç spesifikasyonu
# --------------------------------------------------------------------------- #

_VEHICLE_FIELDS: tuple[tuple[str, str | None], ...] = (
    ("mass", DIM_MASS),
    ("inertia", DIM_INERTIA),
    ("r_g", DIM_LENGTH),
    ("volume", "[length] ** 3"),
    ("r_b", DIM_LENGTH),
    ("added_mass_diag", None),
    ("damping.linear_diag", None),
)

_QUAD_AXES = ("surge", "sway", "heave")


@dataclass(frozen=True)
class ThrusterGeom:
    """Tek iticinin gövde çerçevesindeki geometrisi (SI, yön birim vektör)."""

    name: str
    position: np.ndarray
    direction: np.ndarray


def load_vehicle_spec(path: str | Path) -> ParamSpec:
    """Araç YAML'ını okur, SI'ya çevirir, doğrular. Fizik hesabı yapmaz."""
    path = Path(path)
    raw = _read_yaml(path)
    params: dict[str, Param] = {}
    extra: dict[str, Any] = {}

    for name, expected in _VEHICLE_FIELDS:
        node = _dig(raw, name)
        if node is None:
            raise ParamError(f"{path.name}: '{name}' alanı zorunludur")
        params[name] = load_param(name, node, expected)

    # --- kuadratik sönüm: {cd, area} ya da doğrudan değer ---
    quad = _dig(raw, "damping.quadratic")
    if quad is None:
        raise ParamError(f"{path.name}: 'damping.quadratic' alanı zorunludur")
    if "value" in quad:  # doğrudan 6 elemanlı köşegen
        params["damping.quadratic"] = load_param("damping.quadratic", quad, None)
    else:
        for axis in _QUAD_AXES:
            node = quad.get(axis)
            if node is None:
                raise ParamError(f"{path.name}: 'damping.quadratic.{axis}' alanı zorunludur")
            if "value" in node:  # bu eksen için d_quad doğrudan verilmiş
                params[f"damping.quadratic.{axis}"] = load_param(
                    f"damping.quadratic.{axis}", node, None
                )
                continue
            cd = _require(node, "cd", f"damping.quadratic.{axis}")
            area_raw = dict(_require(node, "area", f"damping.quadratic.{axis}"))
            # Eksen düzeyindeki belirsizlik alana taşınır: d_quad = 1/2*rho*Cd*A
            # alanda lineer olduğu için yüzde belirsizlik birebir aynıdır
            # (bkz. docs/DECISIONS.md).
            axis_unc = {k: node[k] for k in _UNC_KEYS if k in node}
            if axis_unc and any(k in area_raw for k in _UNC_KEYS):
                raise ParamError(
                    f"damping.quadratic.{axis}: belirsizlik hem eksen hem alan "
                    f"düzeyinde tanımlanmış; yalnızca birini kullan"
                )
            area_raw.update(axis_unc)
            params[f"damping.quadratic.{axis}.area"] = load_param(
                f"damping.quadratic.{axis}.area", area_raw, "[length] ** 2"
            )
            extra[f"damping.quadratic.{axis}.cd"] = _load_cd(f"damping.quadratic.{axis}.cd", cd)
        rpy = quad.get("roll_pitch_yaw")
        if rpy is None:
            raise ParamError(f"{path.name}: 'damping.quadratic.roll_pitch_yaw' alanı zorunludur")
        params["damping.quadratic.roll_pitch_yaw"] = load_param(
            "damping.quadratic.roll_pitch_yaw", rpy, None
        )

    # --- itici geometrisi ---
    thr = _dig(raw, "thrusters") or {}
    units = thr.get("units") or []
    if not units:
        raise ParamError(f"{path.name}: 'thrusters.units' en az bir itici içermeli")
    geoms: list[ThrusterGeom] = []
    for i, u in enumerate(units):
        uname = u.get("name", f"t{i}")
        pos = _thruster_vector(f"thrusters.{uname}.position", u.get("position"), DIM_LENGTH, path)
        direction = _thruster_vector(
            f"thrusters.{uname}.direction", u.get("direction"), DIM_DIMENSIONLESS, path
        )
        norm = float(np.linalg.norm(direction))
        if norm == 0.0:
            raise ParamError(f"thrusters.{uname}.direction: sıfır vektör olamaz")
        if abs(norm - 1.0) > 1e-2:
            log.warning(
                "thrusters.%s.direction normu %.6f; birim vektöre normalize edildi", uname, norm
            )
        geoms.append(ThrusterGeom(name=str(uname), position=pos, direction=direction / norm))
    extra["thrusters"] = tuple(geoms)

    model_path = thr.get("model")
    if model_path:
        mp = Path(model_path)
        if not mp.is_absolute():
            mp = _resolve_relative(mp, path)
        extra["thruster_model_path"] = mp
    extra["inertia_about"] = str(raw.get("inertia_about", "origin")).lower()
    if extra["inertia_about"] not in ("origin", "cog"):
        raise ParamError(
            f"{path.name}: inertia_about 'origin' veya 'cog' olmalı, "
            f"{extra['inertia_about']!r} geldi"
        )
    extra["reference_point"] = raw.get("reference_point", "")
    table_path = raw.get("submerged_table")
    if table_path:
        tp = Path(table_path)
        if not tp.is_absolute():
            tp = _resolve_relative(tp, path)
        extra["submerged_table"] = hydrostatics.SubmergedTable.from_csv(tp)
        extra["submerged_table_path"] = tp
    else:
        extra["submerged_table"] = None

    return ParamSpec(
        name=str(raw.get("name", path.stem)),
        params=params,
        raw=raw,
        path=path,
        config_hash=config_hash(raw),
        extra=extra,
    )


def _resolve_relative(target: Path, config_path: Path) -> Path:
    """Konfigürasyonda yazan göreli yolu çözer.

    Sırayla denenir: çalışma dizini, konfigürasyon dosyasının dizini ve onun
    bütün üst dizinleri. Hiçbiri tutmazsa yol olduğu gibi döner (hata, onu
    açmaya çalışan tarafta ve dosya adıyla birlikte verilir).
    """
    bases = [Path.cwd(), config_path.parent, *config_path.parent.parents]
    for base in bases:
        candidate = base / target
        if candidate.is_file():
            return candidate
    return target


def _load_cd(name: str, cd: Any) -> float:
    """Cd ya çıplak sayı ya da parametre bloğu olabilir."""
    if isinstance(cd, Mapping):
        return load_param(name, cd, DIM_DIMENSIONLESS).as_float()
    return float(cd)


def _thruster_vector(name: str, node: Any, expected: str | None, path: Path) -> np.ndarray:
    """İtici konum/yön vektörü: çıplak liste (SI kabul) ya da parametre bloğu.

    Varsayım: çıplak liste verilirse birim SI'dır (konum m, yön boyutsuz) ve
    kaynak araç dosyasının kendisidir (bkz. docs/DECISIONS.md).
    """
    if node is None:
        raise ParamError(f"{name}: zorunlu alan")
    if isinstance(node, Mapping):
        return np.asarray(load_param(name, node, expected).value, dtype=float)
    arr = np.asarray(node, dtype=float)
    if arr.shape != (3,):
        raise ParamError(f"{name}: 3 elemanlı vektör olmalı, {arr.shape} geldi")
    return arr


# --------------------------------------------------------------------------- #
# Ortam spesifikasyonu
# --------------------------------------------------------------------------- #


def load_env_spec(path: str | Path) -> ParamSpec:
    """Ortam YAML'ını okur, SI'ya çevirir, doğrular."""
    path = Path(path)
    raw = _read_yaml(path)
    params: dict[str, Param] = {}

    params["rho"] = load_param("rho", _require(raw, "rho", path.name), "[mass] / [length] ** 3")
    params["g"] = load_param("g", _require(raw, "g", path.name), "[length] / [time] ** 2")
    if raw.get("current_n") is not None:
        params["current_n"] = load_param("current_n", raw["current_n"], DIM_VELOCITY)
    if raw.get("current_speed_range") is not None:
        params["current_speed_range"] = load_param(
            "current_speed_range", raw["current_speed_range"], DIM_VELOCITY
        )
    seabed = raw.get("seabed") or {}
    if seabed.get("flat_depth") is not None:
        params["seabed.flat_depth"] = load_param(
            "seabed.flat_depth", seabed["flat_depth"], DIM_LENGTH
        )

    extra = {
        k: raw.get(k) for k in ("visibility", "sound_speed", "mag_field") if raw.get(k) is not None
    }

    # Dalga (M12). Sayısal alanlar düz `Param` olarak girer -- kampanya ve
    # duyarlılık çözümlemesi onları diğer parametreler gibi örnekleyebilsin
    # diye (karar 220). Sayısal olmayan seçenekler (spektrum adı, bileşen
    # sayısı, tohum) `extra["waves_options"]`da kalır; modeli `build_env`
    # kurar, çünkü su derinliği zemin derinliğinden türeyebiliyor.
    waves = raw.get("waves")
    if waves is not None:
        if not isinstance(waves, Mapping):
            raise ParamError("waves: eşleme olmalı (spectrum, hs/tp ya da height/period)")
        for key, dim in (
            ("hs", DIM_LENGTH),
            ("tp", DIM_TIME),
            ("height", DIM_LENGTH),
            ("period", DIM_TIME),
            ("water_depth", DIM_LENGTH),
            ("direction", DIM_ANGLE),
        ):
            if waves.get(key) is not None:
                params[f"waves.{key}"] = load_param(f"waves.{key}", waves[key], dim)
        extra["waves_options"] = {
            k: waves[k]
            for k in ("spectrum", "gamma", "n_components", "seed", "dither", "phase")
            if waves.get(k) is not None
        }
    return ParamSpec(
        name=str(raw.get("name", path.stem)),
        params=params,
        raw=raw,
        path=path,
        config_hash=config_hash(raw),
        extra=extra,
    )


# --------------------------------------------------------------------------- #
# İtici modeli spesifikasyonu
# --------------------------------------------------------------------------- #


def load_thruster_spec(path: str | Path) -> ParamSpec:
    """İtici modeli YAML'ını okur (itki eğrisi tablosu dahil).

    Eğrinin kendisi M4'te `uwsim.physics.thrusters` içinde interpolasyona
    girer; burada yalnızca birim/boyut doğrulaması ve tablo tutarlılığı
    kontrol edilir.
    """
    path = Path(path)
    raw = _read_yaml(path)
    params: dict[str, Param] = {}

    params["time_constant"] = load_param(
        "time_constant", _require(raw, "time_constant", path.name), DIM_TIME
    )
    for opt in ("pwm_limits", "deadband"):
        if raw.get(opt) is not None:
            params[opt] = load_param(opt, raw[opt], None)

    curve = _require(raw, "curve", path.name)
    params["curve.voltage"] = load_param(
        "curve.voltage", _require(curve, "voltage", "curve"), DIM_VOLTAGE
    )
    params["curve.pwm"] = load_param("curve.pwm", _require(curve, "pwm", "curve"), None)
    params["curve.thrust"] = load_param(
        "curve.thrust", _require(curve, "thrust", "curve"), DIM_FORCE
    )

    n_v = params["curve.voltage"].value.size
    n_p = params["curve.pwm"].value.size
    thrust = params["curve.thrust"].value
    if thrust.shape != (n_v, n_p):
        raise ParamError(
            f"{path.name}: curve.thrust biçimi {thrust.shape}, beklenen (voltage={n_v}, pwm={n_p})"
        )
    for key in ("curve.voltage", "curve.pwm"):
        vals = np.atleast_1d(params[key].value)
        if np.any(np.diff(vals) <= 0):
            raise ParamError(f"{path.name}: {key} kesin artan olmalı")

    return ParamSpec(
        name=str(raw.get("name", path.stem)),
        params=params,
        raw=raw,
        path=path,
        config_hash=config_hash(raw),
        extra={},
    )


# --------------------------------------------------------------------------- #
# Türetilmiş parametreler: değişmez VehicleParams
# --------------------------------------------------------------------------- #


@dataclass(frozen=True, eq=False)
class VehicleParams:
    """Değişmez araç parametreleri + bir kez hesaplanmış türetilmiş matrisler.

    `M` ve `M_inv` yükleme anında hesaplanır; adım döngüsünde yeniden
    hesaplanmaz (SIM_SPEC 4.3).

    Attributes:
        inertia_o: Referans noktasına göre atalet tensörü (kg·m²).
        d_quad: Kuadratik sönüm köşegeni; öteleme bileşenleri ½·ρ·Cd·A ile
            türetildiği için `rho_ref`e bağlıdır.
        rho_ref: d_quad'ın hesaplandığı su yoğunluğu (izlenebilirlik için).
    """

    name: str
    mass: float
    inertia_o: np.ndarray
    r_g: np.ndarray
    volume: float
    r_b: np.ndarray
    added_mass_diag: np.ndarray
    d_lin: np.ndarray
    d_quad: np.ndarray
    thrusters: tuple[ThrusterGeom, ...]
    m_rb: np.ndarray
    m_a: np.ndarray
    m_total: np.ndarray
    m_inv: np.ndarray
    b_thr: np.ndarray
    rho_ref: float
    #: d_quad öteleme bileşenleri ½·ρ·Cd·A ile türetildiyse True; bu durumda
    #: araç yalnızca `rho_ref` ile aynı yoğunluktaki ortamda koşulabilir.
    d_quad_needs_rho: bool
    config_hash: str
    thruster_model: ParamSpec | None = None
    submerged_table: Any = None

    @property
    def n_thrusters(self) -> int:
        return len(self.thrusters)

    def weight(self, g: float) -> float:
        """W = m·g (N)."""
        return self.mass * float(g)

    def buoyancy(self, rho: float, g: float, v_sub: float | None = None) -> float:
        """B = ρ·g·V_sub (N). V_sub verilmezse tam batmış kabul edilir."""
        v = self.volume if v_sub is None else float(v_sub)
        return float(rho) * float(g) * v


def build_vehicle(
    spec: ParamSpec,
    env: EnvParams,
    values: Mapping[str, Any] | None = None,
) -> VehicleParams:
    """`ParamSpec` + ortam -> değişmez `VehicleParams` (türetilmiş matrislerle).

    Kuadratik sönümün öteleme bileşenleri ½·ρ·Cd·A ile türetildiği için su
    yoğunluğuna bağlıdır; bu yüzden araç ortamla birlikte kurulur.

    Args:
        spec: `load_vehicle_spec` çıktısı.
        env: Ortam parametreleri (ρ buradan alınır).
        values: Örneklenmiş değerler; None ise nominal.
    """
    vals = dict(values) if values is not None else {n: p.value for n, p in spec.params.items()}

    mass = float(vals["mass"])
    if mass <= 0.0:
        raise ParamError(f"mass pozitif olmalı, {mass} geldi")
    volume = float(vals["volume"])
    if volume <= 0.0:
        raise ParamError(f"volume pozitif olmalı, {volume} geldi")
    r_g = np.asarray(vals["r_g"], dtype=float).reshape(3)
    inertia = np.asarray(vals["inertia"], dtype=float).reshape(3, 3)
    if not np.allclose(inertia, inertia.T, atol=1e-9, rtol=0.0):
        raise ParamError("inertia simetrik olmalı")
    if str(spec.extra.get("inertia_about", "origin")) == "cog":
        inertia_o = rigid_body.inertia_to_origin(inertia, mass, r_g)
    else:
        inertia_o = inertia
    rigid_body.check_inertia(inertia_o)

    added = np.asarray(vals["added_mass_diag"], dtype=float).reshape(6)
    d_lin = np.asarray(vals["damping.linear_diag"], dtype=float).reshape(6)
    d_quad, d_quad_needs_rho = _build_d_quad(spec, vals, env.rho)

    m_rb = rigid_body.mass_matrix_rb(mass, inertia_o, r_g)
    m_a = added_mass.added_mass_matrix(added)
    m_total = m_rb + m_a
    if not np.allclose(m_total, m_total.T, atol=1e-9, rtol=0.0):
        raise ParamError("M = M_RB + M_A simetrik değil")
    eigs = np.linalg.eigvalsh(m_total)
    if np.min(eigs) <= 0.0:
        raise ParamError(
            f"M = M_RB + M_A pozitif tanımlı değil (en küçük özdeğer {np.min(eigs):.3e}); "
            f"kütle, atalet, r_g veya ek kütle değerlerini kontrol et"
        )

    geoms: tuple[ThrusterGeom, ...] = tuple(spec.extra.get("thrusters", ()))
    b_thr = thrusters_mod.allocation_matrix(
        [g.position for g in geoms], [g.direction for g in geoms]
    )

    table = spec.extra.get("submerged_table")
    if table is not None and not np.isclose(table.v_total, volume, rtol=0.02):
        log.warning(
            "batmış hacim tablosunun tam batık hacmi (%.6f m^3) araç dosyasındaki "
            "volume ile (%.6f m^3) %%2'den fazla ayrışıyor; tablo esas alınır",
            table.v_total,
            volume,
        )

    model_spec: ParamSpec | None = None
    mp = spec.extra.get("thruster_model_path")
    if mp is not None and Path(mp).is_file():
        model_spec = load_thruster_spec(mp)
    elif mp is not None:
        log.warning("itici modeli dosyası bulunamadı: %s", mp)

    vp = VehicleParams(
        name=spec.name,
        mass=mass,
        inertia_o=inertia_o,
        r_g=r_g,
        volume=volume,
        r_b=np.asarray(vals["r_b"], dtype=float).reshape(3),
        added_mass_diag=added,
        d_lin=d_lin,
        d_quad=d_quad,
        thrusters=geoms,
        m_rb=m_rb,
        m_a=m_a,
        m_total=m_total,
        m_inv=np.linalg.inv(m_total),
        b_thr=b_thr,
        rho_ref=float(env.rho),
        d_quad_needs_rho=d_quad_needs_rho,
        config_hash=spec.config_hash,
        thruster_model=model_spec,
        submerged_table=table,
    )
    log.info(
        "araç yüklendi: %s (hash %s), m=%.3f kg, V=%.5f m^3, %d itici, rho_ref=%.1f",
        vp.name,
        vp.config_hash[:12],
        vp.mass,
        vp.volume,
        vp.n_thrusters,
        vp.rho_ref,
    )
    return vp


def _build_d_quad(spec: ParamSpec, vals: Mapping[str, Any], rho: float) -> tuple[np.ndarray, bool]:
    """6 elemanlı kuadratik sönüm köşegeni (SIM_SPEC 4.5).

    Returns:
        (d_quad, needs_rho). `needs_rho`, herhangi bir öteleme ekseninin
        ½·ρ·Cd·A ile türetildiğini -- dolayısıyla değerin su yoğunluğuna
        bağlı olduğunu -- söyler.
    """
    if "damping.quadratic" in spec.params:
        return np.asarray(vals["damping.quadratic"], dtype=float).reshape(6), False

    out = np.zeros(6)
    needs_rho = False
    for i, axis in enumerate(_QUAD_AXES):
        key = f"damping.quadratic.{axis}"
        if key in spec.params:  # bu eksen doğrudan verilmiş
            out[i] = float(np.asarray(vals[key], dtype=float).reshape(()))
            continue
        cd = float(spec.extra[f"{key}.cd"])
        area = float(np.asarray(vals[f"{key}.area"], dtype=float).reshape(()))
        out[i] = damping.quadratic_from_cd_area(rho, cd, area)
        needs_rho = True
    out[3:6] = np.asarray(vals["damping.quadratic.roll_pitch_yaw"], dtype=float).reshape(3)
    return out, needs_rho


# --------------------------------------------------------------------------- #
# Tek adımda yükleme
# --------------------------------------------------------------------------- #


def load_env(path: str | Path) -> EnvParams:
    """Ortam dosyasını yükler ve değişmez `EnvParams` döner."""
    return build_env(load_env_spec(path))


def load_vehicle(path: str | Path, env: EnvParams) -> VehicleParams:
    """Araç dosyasını yükler ve değişmez `VehicleParams` döner."""
    return build_vehicle(load_vehicle_spec(path), env)
