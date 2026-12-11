"""T9 — Örnekleme determinizmi (SIM_SPEC Bölüm 9).

Kurulum: aynı seed iki kez; sigma = 0.
Beklenen: örnekler birebir aynı; sigma = 0 nominale eşit.
"""

from __future__ import annotations

import numpy as np
import pytest

from uwsim.params.loader import load_env_spec, load_param, load_vehicle_spec
from uwsim.params.sampling import make_rng, sample_spec
from uwsim.params.units import DIM_MASS

# --- aynı seed -> birebir aynı örnek -----------------------------------------


def test_same_seed_gives_bitwise_identical_samples(example_vehicle_path):
    spec = load_vehicle_spec(example_vehicle_path)
    a = sample_spec(spec, make_rng(1234))
    b = sample_spec(spec, make_rng(1234))
    assert a.keys() == b.keys()
    for k in a:
        np.testing.assert_array_equal(a[k], b[k], err_msg=f"{k} aynı seed'de farklı çıktı")


def test_different_seed_gives_different_samples(example_vehicle_path):
    spec = load_vehicle_spec(example_vehicle_path)
    a = sample_spec(spec, make_rng(1))
    b = sample_spec(spec, make_rng(2))
    assert any(not np.array_equal(a[k], b[k]) for k in a), "farklı seed aynı örneği verdi"


def test_sample_order_is_independent_of_yaml_key_order(tmp_path, example_vehicle_path):
    """YAML'daki anahtar sırası değişse de aynı seed aynı örneği vermeli."""
    import yaml

    raw = yaml.safe_load(example_vehicle_path.read_text(encoding="utf-8"))
    reordered = dict(reversed(list(raw.items())))
    p = tmp_path / "reordered.yaml"
    p.write_text(yaml.safe_dump(reordered, allow_unicode=True), encoding="utf-8")

    a = sample_spec(load_vehicle_spec(example_vehicle_path), make_rng(7))
    b = sample_spec(load_vehicle_spec(p), make_rng(7))
    for k in a:
        np.testing.assert_array_equal(a[k], b[k], err_msg=f"{k} anahtar sırasına duyarlı")


def test_env_sampling_is_deterministic(harbor_env_path):
    spec = load_env_spec(harbor_env_path)
    a = sample_spec(spec, make_rng(99))
    b = sample_spec(spec, make_rng(99))
    for k in a:
        np.testing.assert_array_equal(a[k], b[k])


# --- sigma = 0 -> nominal -----------------------------------------------------


def test_sigma_zero_is_nominal():
    p = load_param("mass", {"value": 23.0, "unit": "kg", "source": "t", "sigma": 0.0}, DIM_MASS)
    rng = make_rng(0)
    from uwsim.params.sampling import sample_value

    assert sample_value(p, rng) == pytest.approx(23.0, abs=0.0)


def test_sigma_pct_zero_is_nominal():
    p = load_param("mass", {"value": 23.0, "unit": "kg", "source": "t", "sigma_pct": 0.0}, DIM_MASS)
    from uwsim.params.sampling import sample_value

    assert sample_value(p, make_rng(0)) == pytest.approx(23.0, abs=0.0)


def test_no_uncertainty_is_nominal_and_consumes_no_randomness():
    p = load_param("mass", {"value": 23.0, "unit": "kg", "source": "t"}, DIM_MASS)
    from uwsim.params.sampling import sample_value

    rng = make_rng(5)
    before = rng.bit_generator.state
    assert sample_value(p, rng) == pytest.approx(23.0, abs=0.0)
    assert rng.bit_generator.state == before, "belirsizliği olmayan parametre rastgelelik tüketti"


def test_all_sigma_zero_vehicle_sample_equals_nominal(tmp_path, example_vehicle_path):
    """Bütün belirsizlikler kaldırılırsa örnek nominale birebir eşit olmalı."""
    import re

    text = example_vehicle_path.read_text(encoding="utf-8")
    stripped = re.sub(r",\s*sigma(_pct)?:\s*[0-9.]+", "", text)
    p = tmp_path / "nominal.yaml"
    p.write_text(stripped, encoding="utf-8")

    spec = load_vehicle_spec(p)
    sampled = sample_spec(spec, make_rng(42))
    for name, param in spec.params.items():
        np.testing.assert_array_equal(sampled[name], param.value, err_msg=name)


# --- dağılımlar ve kırpma -----------------------------------------------------


def test_normal_sampling_statistics():
    p = load_param("mass", {"value": 23.0, "unit": "kg", "source": "t", "sigma": 0.5}, DIM_MASS)
    from uwsim.params.sampling import sample_value

    rng = make_rng(3)
    xs = np.array([sample_value(p, rng) for _ in range(20000)])
    assert xs.mean() == pytest.approx(23.0, abs=0.02)
    assert xs.std() == pytest.approx(0.5, rel=0.05)


def test_sigma_pct_sampling_statistics():
    p = load_param(
        "mass", {"value": 20.0, "unit": "kg", "source": "t", "sigma_pct": 10.0}, DIM_MASS
    )
    from uwsim.params.sampling import sample_value

    rng = make_rng(3)
    xs = np.array([sample_value(p, rng) for _ in range(20000)])
    assert xs.std() == pytest.approx(2.0, rel=0.05)


def test_range_sampling_is_uniform_within_bounds():
    p = load_param(
        "rho", {"value": 1020.0, "unit": "kg/m^3", "source": "t", "range": [1012.0, 1028.0]}, None
    )
    from uwsim.params.sampling import sample_value

    rng = make_rng(11)
    xs = np.array([sample_value(p, rng) for _ in range(5000)])
    assert xs.min() >= 1012.0 and xs.max() <= 1028.0
    assert xs.mean() == pytest.approx(1020.0, abs=0.5)


def test_positive_parameters_are_clipped_and_logged(caplog):
    """Fiziksel olarak pozitif olmalı değerler pozitif tarafta kırpılır, kırpma loglanır."""
    p = load_param("mass", {"value": 1.0, "unit": "kg", "source": "t", "sigma": 100.0}, DIM_MASS)
    assert p.positive, "kütle pozitif olarak işaretlenmeli"
    from uwsim.params.sampling import sample_value

    rng = make_rng(0)
    with caplog.at_level("WARNING", logger="uwsim.params.sampling"):
        xs = np.array([sample_value(p, rng) for _ in range(500)])
    assert (xs > 0).all(), "kırpma yapılmadı"
    assert any("kırp" in r.message.lower() or "clip" in r.message.lower() for r in caplog.records)


# --- lognormal örnekleme (SIM_SPEC_2 §5.4, karar 66) -------------------------


def test_lognormal_keeps_the_declared_sigma():
    """Lognormal örneklerin standart sapması **beyan edilen** σ'dır.

    İlk yazımda yaygın formül `σ_log = √(ln(1 + r²))` kullanıldı; o
    formül yayılımı medyana göre verir, gerçek standart sapmaya göre
    değil. Ölçüm: `sigma_pct = 50` beyan edilen bir parametrede örnek
    standart sapması 55.98 çıkıyordu -- beyan edilen belirsizlik %12
    fazla uygulanıyordu. Doğru çözüm `v² − v = r²`, yani
    `v = (1 + √(1+4r²))/2` ve `σ_log = √(ln v)`.
    """
    from uwsim.params.sampling import sample_value

    for pct in (10.0, 30.0, 50.0):
        param = load_param(
            "damping.linear_diag",
            {
                "value": 100.0,
                "unit": "kg/s",
                "source": "test",
                "sigma_pct": pct,
                "distribution": "lognormal",
            },
            expected=None,
        )
        assert param.distribution == "lognormal"
        rng = make_rng(7)
        draws = np.array([sample_value(param, rng) for _ in range(40_000)])
        assert np.median(draws) == pytest.approx(100.0, rel=0.02)
        assert draws.std() == pytest.approx(pct, rel=0.05)
        assert np.all(draws > 0.0), "lognormal negatif örnek üretti"


def test_lognormal_removes_the_clipping_bias():
    """`sigma_pct = 50`'de normal dağılım örneklerin %2.3'ünü kırpıyor.

    Karar 66'nın gerekçesi: kırpma dağılımı yanlı yapıyor. Lognormal'de
    örnekler yapısal olarak pozitif ve kırpma hiç devreye girmiyor.
    Test iki yolu aynı σ ile karşılaştırıyor.
    """
    from uwsim.params.sampling import sample_value

    def draw(distribution: str) -> np.ndarray:
        param = load_param(
            "damping.linear_diag",
            {
                "value": 100.0,
                "unit": "kg/s",
                "source": "test",
                "sigma_pct": 50.0,
                "distribution": distribution,
            },
            expected=None,
        )
        rng = make_rng(3)
        return np.array([sample_value(param, rng) for _ in range(40_000)])

    normal = draw("normal")
    lognormal = draw("lognormal")
    # Normal yolda kırpma tabanına oturan örnekler var (1e-6 x nominal).
    floor = 1e-6 * 100.0
    clipped = int(np.count_nonzero(normal <= floor * 1.000001))
    assert clipped > 0.01 * normal.size, f"normalde kırpma beklenirdi, {clipped} bulundu"
    assert not np.any(lognormal <= floor * 10.0), "lognormalde kırpma devreye girdi"
    # Kırpma normalin ortalamasını nominalin üstüne iter.
    assert normal.mean() > 100.0


def test_lognormal_is_deterministic_and_defaults_to_normal():
    """Dağılım seçimi determinizmi bozmaz; varsayılan `normal`."""
    from uwsim.params.sampling import sample_value

    raw = {"value": 50.0, "unit": "kg/s", "source": "test", "sigma_pct": 20.0}
    default = load_param("damping.linear_diag", dict(raw), expected=None)
    assert default.distribution == "normal"

    lognormal = load_param(
        "damping.linear_diag", {**raw, "distribution": "lognormal"}, expected=None
    )
    a = [sample_value(lognormal, make_rng(11)) for _ in range(5)]
    b = [sample_value(lognormal, make_rng(11)) for _ in range(5)]
    assert a == b
    # Büyük/küçük harf ve boşluk tolere edilir.
    assert (
        load_param(
            "damping.linear_diag", {**raw, "distribution": " LogNormal "}, expected=None
        ).distribution
        == "lognormal"
    )


def test_an_unknown_distribution_is_refused():
    """Tanınmayan dağılım adı **hata verir**, sessizce normale düşmez."""
    from uwsim.params.schema import ParamError

    raw = {"value": 50.0, "unit": "kg/s", "source": "test", "sigma_pct": 20.0}
    with pytest.raises(ParamError, match="tanınmayan dağılım"):
        load_param("damping.linear_diag", {**raw, "distribution": "gamma"}, expected=None)


def test_lognormal_refuses_a_nonpositive_nominal_or_a_range():
    """Lognormal yalnızca kesin pozitif nominal için tanımlı; `range` ile olmaz."""
    from uwsim.params.schema import ParamError

    with pytest.raises(ParamError, match="kesin pozitif"):
        load_param(
            "damping.linear_diag",
            {
                "value": 0.0,
                "unit": "kg/s",
                "source": "test",
                "sigma_pct": 20.0,
                "distribution": "lognormal",
            },
            expected=None,
        )
    with pytest.raises(ParamError, match="range"):
        load_param(
            "damping.linear_diag",
            {
                "value": 10.0,
                "unit": "kg/s",
                "source": "test",
                "range": [1.0, 20.0],
                "distribution": "lognormal",
            },
            expected=None,
        )
