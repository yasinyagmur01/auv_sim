"""Sensör konfigürasyonu: YAML -> SI -> `SensorSource` listesi.

SIM_SPEC 7.1'in parametre disiplini sensörlere de aynen uygulanır: her
değer `value` + `unit` + **zorunlu** `source` taşır. Bir sensör gürültü
değerinin nereden geldiği bilinmeden kestirim sonuçları anlamsızdır --
datasheet mi, tahmin mi, yoksa yer tutucu mu olduğu çıktıya yazılır.

Gürültü yoğunlukları çoğu zaman pint ile ifade edilemeyen birimlerdedir
(`rad/s/√Hz`, `°/√h`). SIM_SPEC 7.4'ün `added_mass_diag` için yaptığı
seçim burada da uygulanır: birim `dimensionless`, gerçek birim `source`
alanında yazılı. Değerler **SI kökünde** beklenir; `°/√h` veren bir
datasheet için `deg_per_sqrt_hour_to_si` kullanılmalıdır.

Dosyadaki her sensör bloğu bir `type` alanı taşır ve `BUILDERS`
kayıt defterinden karşılığı kurulur. Tanınmayan tip hata verir: sessizce
atlanan bir sensör, olmayan bir sensörle aynıdır ama fark edilmez.
"""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from uwsim.environment.cable import CableParams
from uwsim.params import units
from uwsim.params.loader import config_hash, load_param
from uwsim.params.schema import ParamError, ParamSpec
from uwsim.sensors.ahrs import Ahrs
from uwsim.sensors.altimeter import Altimeter
from uwsim.sensors.base import AxisErrors
from uwsim.sensors.buoy import BuoyPosition
from uwsim.sensors.depth import DepthSensor
from uwsim.sensors.dvl import Dvl
from uwsim.sensors.gnss import Gnss
from uwsim.sensors.imu import Imu, TriadErrors
from uwsim.sensors.magnetometer import Magnetometer
from uwsim.sensors.velocity_aid import VelocityAid

#: Parametre bloğu olmayan (ham) alanlar: tip seçimi ve serbest metin.
_RAW_KEYS = frozenset({"type", "name", "note"})

#: Yaprak adından beklenen boyut. T8'in disiplini (yanlış boyut hata verir)
#: sensörlere de uygulanır: `latency` yerine `kg` yazılırsa yükleme çöker.
#: Burada olmayan yapraklar boyut denetimi görmez -- gürültü yoğunlukları
#: (`rad/s/√Hz` gibi) pint ile ifade edilemediği için `dimensionless`tır ve
#: gerçek birimleri `source` alanındadır.
_EXPECTED_DIM = {
    "rate_hz": "[time] ** -1",
    "latency": units.DIM_TIME,
    "jitter": units.DIM_TIME,
    "ttff": units.DIM_TIME,
    "warm_ttff": units.DIM_TIME,
    "warm_hold": units.DIM_TIME,
    "tau_corr": units.DIM_TIME,
    "tau_filter": units.DIM_TIME,
    "position": units.DIM_LENGTH,
    "segment_length": units.DIM_LENGTH,
    "azimuth_tau": units.DIM_TIME,
    "gps_tau": units.DIM_TIME,
    "gps_sigma_white": units.DIM_LENGTH,
    "gps_sigma_corr": units.DIM_LENGTH,
    "fixed_offset": units.DIM_LENGTH,
    "float_sigma": units.DIM_LENGTH,
    "rtk_convergence": units.DIM_TIME,
    "min_range": units.DIM_LENGTH,
    "max_range": units.DIM_LENGTH,
    "sigma": units.DIM_LENGTH,
    "sigma_white": units.DIM_LENGTH,
    "sigma_corr": units.DIM_LENGTH,
    "min_altitude": units.DIM_LENGTH,
    "max_altitude": units.DIM_LENGTH,
    "bias_tau": units.DIM_TIME,
    "bias_pa": "[mass] / [length] / [time] ** 2",
    "rho_assumed": units.DIM_DENSITY,
}


def _walk(node: Mapping[str, Any], prefix: str, out: dict) -> None:
    """Parametre ağacını düzleştirir; `value` taşıyan her düğüm bir `Param`."""
    for key, value in node.items():
        name = f"{prefix}.{key}" if prefix else key
        if key in _RAW_KEYS:
            continue
        if isinstance(value, Mapping) and "value" in value:
            out[name] = load_param(name, value, _EXPECTED_DIM.get(key))
        elif isinstance(value, Mapping):
            _walk(value, name, out)
        else:
            raise ParamError(
                f"{name}: parametre bloğu bekleniyordu ({{value, unit, source}}), "
                f"{type(value).__name__} geldi. Serbest alanlar: {sorted(_RAW_KEYS)}"
            )


def load_sensor_spec(path: str | Path) -> ParamSpec:
    """Sensör takımı YAML'ını SI'ya çevirip `ParamSpec` döner."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"sensör konfigürasyonu yok: {path}")
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ParamError(f"{path}: kök düğüm sözlük olmalı")
    if "sensors" not in raw or not isinstance(raw["sensors"], Mapping):
        raise ParamError(f"{path}: 'sensors' sözlüğü zorunludur")
    params: dict = {}
    _walk(raw["sensors"], "sensors", params)
    return ParamSpec(
        name=str(raw.get("name", path.stem)),
        params=params,
        raw=raw,
        path=path,
        config_hash=config_hash(raw),
    )


def _get(spec: ParamSpec, key: str, default=None):
    """Parametre varsa SI değeri, yoksa `default`."""
    param = spec.get(key)
    if param is None:
        return default
    value = np.asarray(param.value, dtype=float)
    return float(value) if value.size == 1 else value


def _axes(spec: ParamSpec, prefix: str) -> AxisErrors:
    scale = _get(spec, f"{prefix}.scale", np.zeros(3))
    mis = _get(spec, f"{prefix}.misalignment", np.zeros((3, 3)))
    return AxisErrors(
        scale=np.atleast_1d(np.asarray(scale, dtype=float)).reshape(3),
        misalignment=np.asarray(mis, dtype=float).reshape(3, 3),
    )


def _triad(spec: ParamSpec, prefix: str) -> TriadErrors:
    return TriadErrors(
        noise_density=float(_get(spec, f"{prefix}.noise_density", 0.0)),
        bias_density=float(_get(spec, f"{prefix}.bias_density", 0.0)),
        bias0=np.atleast_1d(np.asarray(_get(spec, f"{prefix}.bias0", np.zeros(3)), float)).reshape(
            3
        ),
        axes=_axes(spec, prefix),
        limit=_get(spec, f"{prefix}.limit", None),
        lsb=float(_get(spec, f"{prefix}.lsb", 0.0)),
    )


def _common(spec: ParamSpec, prefix: str, name: str) -> dict:
    return {
        "name": name,
        "rate_hz": float(_get(spec, f"{prefix}.rate_hz", 10.0)),
        "latency": float(_get(spec, f"{prefix}.latency", 0.0)),
        "jitter": float(_get(spec, f"{prefix}.jitter", 0.0)),
    }


def _build_imu(spec: ParamSpec, prefix: str, name: str) -> Imu:
    return Imu(
        **_common(spec, prefix, name),
        position=np.atleast_1d(
            np.asarray(_get(spec, f"{prefix}.position", np.zeros(3)), float)
        ).reshape(3),
        gyro=_triad(spec, f"{prefix}.gyro"),
        accel=_triad(spec, f"{prefix}.accel"),
    )


def _build_depth(spec: ParamSpec, prefix: str, name: str) -> DepthSensor:
    return DepthSensor(
        **_common(spec, prefix, name),
        rho_assumed=_get(spec, f"{prefix}.rho_assumed", None),
        noise_density=float(_get(spec, f"{prefix}.noise_density", 0.0)),
        bias_pa=float(_get(spec, f"{prefix}.bias_pa", 0.0)),
        bias_density=float(_get(spec, f"{prefix}.bias_density", 0.0)),
        k_dyn=float(_get(spec, f"{prefix}.k_dyn", 0.0)),
        lsb_pa=float(_get(spec, f"{prefix}.lsb_pa", 0.0)),
        position=np.atleast_1d(
            np.asarray(_get(spec, f"{prefix}.position", np.zeros(3)), float)
        ).reshape(3),
    )


def _build_altimeter(spec: ParamSpec, prefix: str, name: str) -> Altimeter:
    return Altimeter(
        **_common(spec, prefix, name),
        half_angle=float(_get(spec, f"{prefix}.half_angle", 0.0)),
        min_range=float(_get(spec, f"{prefix}.min_range", 0.3)),
        max_range=float(_get(spec, f"{prefix}.max_range", 50.0)),
        sigma=float(_get(spec, f"{prefix}.sigma", 0.0)),
        noise_fraction=float(_get(spec, f"{prefix}.noise_fraction", 0.0)),
        dropout=float(_get(spec, f"{prefix}.dropout", 0.0)),
        lsb=float(_get(spec, f"{prefix}.lsb", 0.0)),
        position=np.atleast_1d(
            np.asarray(_get(spec, f"{prefix}.position", np.zeros(3)), float)
        ).reshape(3),
    )


def _build_dvl(spec: ParamSpec, prefix: str, name: str) -> Dvl:
    kwargs = _common(spec, prefix, name)
    angle = _get(spec, f"{prefix}.beam_angle", None)
    if angle is not None:
        kwargs["beam_angle"] = float(angle)
    return Dvl(
        **kwargs,
        min_range=float(_get(spec, f"{prefix}.min_range", 0.3)),
        max_range=float(_get(spec, f"{prefix}.max_range", 60.0)),
        beam_sigma=float(_get(spec, f"{prefix}.beam_sigma", 0.0)),
        beam_dropout=float(_get(spec, f"{prefix}.beam_dropout", 0.0)),
        # Zarf beyan edilmemişse `inf`: beyan edilmemiş bir sınırı
        # sessizce uygulamak eski ölçümleri geçersiz kılardı.
        max_tilt=float(_get(spec, f"{prefix}.max_tilt", float("inf"))),
        position=np.atleast_1d(
            np.asarray(_get(spec, f"{prefix}.position", np.zeros(3)), float)
        ).reshape(3),
    )


def _build_velocity_aid(spec: ParamSpec, prefix: str, name: str) -> VelocityAid:
    """Hız yardımı (görsel odometri / optik akış).

    `sigma` ve `sigma_per_meter` eksen başına verilir; tek sayı verilirse
    üç eksene yayılır. Yayma kolaylık değil, dürüstlük meselesi: görsel
    odometride eksenler **eşit değildir** ve tek sayı yazan biri bunu
    bilerek yazmış olmalı, kazara değil -- bu yüzden `source` alanı
    zorunlu kalır ve neyin varsayıldığı dosyada görünür.
    """

    def _vec3(key: str, default: float) -> np.ndarray:
        raw = _get(spec, f"{prefix}.{key}", None)
        if raw is None:
            return np.full(3, float(default))
        arr = np.atleast_1d(np.asarray(raw, dtype=float))
        return np.full(3, float(arr[0])) if arr.size == 1 else arr.reshape(3)

    return VelocityAid(
        **_common(spec, prefix, name),
        # Anahtar adi `sigma_v`: `sigma` zaten altimetrede [length]
        # olarak boyut denetimine bagli, hiz m/s. Ayni adi iki boyutla
        # kullanmak sessiz bir birim tuzagi olurdu (karar 128).
        sigma=_vec3("sigma_v", 0.02),
        sigma_per_meter=_vec3("sigma_v_per_meter", 0.0),
        scale_error=float(_get(spec, f"{prefix}.scale_error", 0.0)),
        scale_error_per_meter=float(_get(spec, f"{prefix}.scale_error_per_meter", 0.0)),
        bias_sigma=float(_get(spec, f"{prefix}.bias_sigma", 0.0)),
        bias_tau=float(_get(spec, f"{prefix}.bias_tau", 60.0)),
        min_altitude=float(_get(spec, f"{prefix}.min_altitude", 0.2)),
        max_altitude=float(_get(spec, f"{prefix}.max_altitude", 4.0)),
        dropout=float(_get(spec, f"{prefix}.dropout", 0.0)),
        position=np.atleast_1d(
            np.asarray(_get(spec, f"{prefix}.position", np.zeros(3)), float)
        ).reshape(3),
    )


def velocity_channel(spec: ParamSpec) -> tuple[str, str] | None:
    """Dosyadaki hız kaynağını bulur: `(kanal_adi, blok_onadi)`.

    Araçta DVL de olabilir, görsel bir yardım da; kestirimciye hangisinin
    bağlanacağını **dosya** söylemeli, çağıran değil. İkisi birden varsa
    DVL kazanır (ölçümü doğrudandır) ve bu sıra burada tek yerde yazılı.
    """
    blocks = spec.raw.get("sensors", {})
    for kind in ("dvl", "velocity_aid"):
        for key in sorted(blocks):
            block = blocks[key]
            if isinstance(block, Mapping) and block.get("type") == kind:
                name = str(block.get("name", key))
                return f"{name}.ground", f"sensors.{key}"
    return None


def buoy_channel(spec: ParamSpec) -> tuple[str, str] | None:
    """Dosyadaki şamandıra konum kaynağını bulur: `(kanal, blok_önadı)`.

    `velocity_channel` ile aynı gerekçe: kestirimciye neyin bağlanacağını
    **dosya** söylemeli, çağıran değil. Şamandıra bir GNSS'in yerine
    geçmez, onun **yanına** gelir: biri yüzeyde seyrek ve bedeli zamanla
    ödenen bir ölçüm, diğeri su altında sürekli.
    """
    blocks = spec.raw.get("sensors", {})
    for key in sorted(blocks):
        block = blocks[key]
        if isinstance(block, Mapping) and block.get("type") == "buoy":
            return str(block.get("name", key)), f"sensors.{key}"
    return None


def _build_gnss(spec: ParamSpec, prefix: str, name: str) -> Gnss:
    return Gnss(
        **_common(spec, prefix, name),
        ttff=float(_get(spec, f"{prefix}.ttff", 0.0)),
        warm_ttff=float(_get(spec, f"{prefix}.warm_ttff", 0.0)),
        warm_hold=float(_get(spec, f"{prefix}.warm_hold", 0.0)),
        sigma_white=float(_get(spec, f"{prefix}.sigma_white", 0.0)),
        sigma_corr=float(_get(spec, f"{prefix}.sigma_corr", 0.0)),
        tau_corr=float(_get(spec, f"{prefix}.tau_corr", 60.0)),
        rtk_convergence=float(_get(spec, f"{prefix}.rtk_convergence", 0.0)),
        float_sigma=float(_get(spec, f"{prefix}.float_sigma", 0.0)),
        position=np.atleast_1d(
            np.asarray(_get(spec, f"{prefix}.position", np.zeros(3)), float)
        ).reshape(3),
    )


def _build_mag(spec: ParamSpec, prefix: str, name: str) -> Magnetometer:
    soft = _get(spec, f"{prefix}.soft_iron", None)
    return Magnetometer(
        **_common(spec, prefix, name),
        field_n=_get(spec, f"{prefix}.field_n", None),
        hard_iron=np.atleast_1d(
            np.asarray(_get(spec, f"{prefix}.hard_iron", np.zeros(3)), float)
        ).reshape(3),
        soft_iron=None if soft is None else np.asarray(soft, dtype=float).reshape(3, 3),
        noise_density=float(_get(spec, f"{prefix}.noise_density", 0.0)),
        current_coupling=np.atleast_1d(
            np.asarray(_get(spec, f"{prefix}.current_coupling", np.zeros(3)), float)
        ).reshape(3),
    )


def _build_buoy(spec: ParamSpec, prefix: str, name: str) -> BuoyPosition:
    """Yüzey şamandırası konum ölçümü.

    Kablo özellikleri `<ön>.cable` altından okunur; verilmezse
    `segment_length` ile varsayılan bir `CableParams` kurulur. İki yeri
    ayrı tutmanın gerekçesi, kablo boyunun **iki** anlamı olması:
    şartnamenin ≥50 m'lik toplam kablosu ve şamandıra ile araç
    arasındaki kısa bölüm. Ofset hatası ikincisiyle orantılıdır ve
    dosyada hangisinin yazıldığı görünmek zorundadır.
    """
    segment = float(_get(spec, f"{prefix}.segment_length", 12.0))
    cable = CableParams(
        length=segment,
        diameter=float(_get(spec, f"{prefix}.cable.diameter", CableParams.diameter)),
        mass_per_length=float(
            _get(spec, f"{prefix}.cable.mass_per_length", CableParams.mass_per_length)
        ),
        cd_normal=float(_get(spec, f"{prefix}.cable.cd_normal", CableParams.cd_normal)),
        bending_stiffness=float(
            _get(spec, f"{prefix}.cable.bending_stiffness", CableParams.bending_stiffness)
        ),
        axial_stiffness=float(
            _get(spec, f"{prefix}.cable.axial_stiffness", CableParams.axial_stiffness)
        ),
    )
    fixed = _get(spec, f"{prefix}.fixed_offset", None)
    return BuoyPosition(
        **_common(spec, prefix, name),
        segment_length=segment,
        cable=cable,
        angle_sigma=float(_get(spec, f"{prefix}.angle_sigma", 0.0)),
        offset_fraction=float(_get(spec, f"{prefix}.offset_fraction", 0.0)),
        azimuth_sigma=float(_get(spec, f"{prefix}.azimuth_sigma", 0.0)),
        azimuth_tau=float(_get(spec, f"{prefix}.azimuth_tau", 300.0)),
        gps_sigma_white=float(_get(spec, f"{prefix}.gps_sigma_white", 0.0)),
        gps_sigma_corr=float(_get(spec, f"{prefix}.gps_sigma_corr", 0.0)),
        gps_tau=float(_get(spec, f"{prefix}.gps_tau", 120.0)),
        buoy_cd=float(_get(spec, f"{prefix}.buoy_cd", 1.0)),
        buoy_area=float(_get(spec, f"{prefix}.buoy_area", 0.0314)),
        wind_force=float(_get(spec, f"{prefix}.wind_force", 0.0)),
        fixed_offset=None if fixed is None else float(fixed),
    )


def _build_ahrs(spec: ParamSpec, prefix: str, name: str) -> Ahrs:
    return Ahrs(
        **_common(spec, prefix, name),
        angle_sigma=float(_get(spec, f"{prefix}.angle_sigma", 0.0)),
        heading_sigma=float(_get(spec, f"{prefix}.heading_sigma", 0.0)),
        heading_bias=float(_get(spec, f"{prefix}.heading_bias", 0.0)),
        rate_density=float(_get(spec, f"{prefix}.rate_density", 0.0)),
        tau_filter=float(_get(spec, f"{prefix}.tau_filter", 0.0)),
    )


#: Tip adı -> kurucu. Tanınmayan tip hata verir.
BUILDERS = {
    "ahrs": _build_ahrs,
    "buoy": _build_buoy,
    "imu": _build_imu,
    "depth": _build_depth,
    "altimeter": _build_altimeter,
    "dvl": _build_dvl,
    "gnss": _build_gnss,
    "magnetometer": _build_mag,
    "velocity_aid": _build_velocity_aid,
}


def build_sensors(spec: ParamSpec) -> list:
    """`ParamSpec`ten sensör listesi kurar (dosyadaki ada göre sıralı)."""
    blocks = spec.raw["sensors"]
    sensors = []
    for key in sorted(blocks):
        block = blocks[key]
        if not isinstance(block, Mapping):
            raise ParamError(f"sensors.{key}: sözlük olmalı")
        kind = block.get("type")
        if kind is None:
            raise ParamError(f"sensors.{key}: 'type' alanı zorunludur ({sorted(BUILDERS)})")
        if kind not in BUILDERS:
            raise ParamError(
                f"sensors.{key}: tanınmayan tip {kind!r}; bilinenler {sorted(BUILDERS)}"
            )
        sensors.append(BUILDERS[kind](spec, f"sensors.{key}", str(block.get("name", key))))
    return sensors


def load_sensors(path: str | Path) -> tuple[list, ParamSpec]:
    """Dosyadan sensör listesi ve `ParamSpec` (hash ve köken için)."""
    spec = load_sensor_spec(path)
    return build_sensors(spec), spec
