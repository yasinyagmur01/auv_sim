"""T8 — Birim kontrolü (SIM_SPEC Bölüm 9).

Kurulum: `cm` girdisi; uzunluk beklenen yerde `kg` girdisi.
Beklenen: cm -> m doğru çevrilir; yanlış boyut hata fırlatır.
"""

from __future__ import annotations

import numpy as np
import pytest

from uwsim.params.loader import load_param, load_vehicle_spec
from uwsim.params.units import DIM_LENGTH, DIM_MASS, UnitError, to_si

# --- cm -> m dönüşümü ---------------------------------------------------------


def test_cm_to_m_scalar():
    assert to_si(250.0, "cm", DIM_LENGTH) == pytest.approx(2.5)


def test_cm_to_m_vector():
    got = to_si([0.0, 0.0, -3.0], "cm", DIM_LENGTH)
    np.testing.assert_allclose(got, [0.0, 0.0, -0.03])


def test_mm_and_inch_to_m():
    assert to_si(1500.0, "mm", DIM_LENGTH) == pytest.approx(1.5)
    assert to_si(1.0, "inch", DIM_LENGTH) == pytest.approx(0.0254)


def test_gram_to_kg():
    assert to_si(23000.0, "g", DIM_MASS) == pytest.approx(23.0)


def test_param_block_in_cm_is_converted(tmp_path):
    raw = {"value": [0, 0, -3.0], "unit": "cm", "source": "test"}
    p = load_param("r_b", raw, DIM_LENGTH)
    np.testing.assert_allclose(p.value, [0.0, 0.0, -0.03])
    # orijinal birim bilgisi saklanır, değer SI'dır
    assert p.unit == "cm"


def test_sigma_is_converted_with_the_value(tmp_path):
    raw = {"value": -3.0, "unit": "cm", "source": "test", "sigma": 0.5}
    p = load_param("bg", raw, DIM_LENGTH)
    assert p.value == pytest.approx(-0.03)
    assert p.sigma == pytest.approx(0.005)


def test_range_is_converted_with_the_value():
    raw = {"value": 200.0, "unit": "cm", "source": "test", "range": [100.0, 300.0]}
    p = load_param("h", raw, DIM_LENGTH)
    assert p.value == pytest.approx(2.0)
    np.testing.assert_allclose(p.range, [1.0, 3.0])


def test_vehicle_yaml_in_cm_matches_vehicle_yaml_in_m(tmp_path, example_vehicle_path):
    """Aynı araç, r_b bir kez m bir kez cm ile yazılırsa aynı SI değeri çıkar."""
    text = example_vehicle_path.read_text(encoding="utf-8")
    assert "r_b:" in text
    cm_text = text.replace(
        "r_b:         {value: [0, 0, -0.03],  unit: m,",
        "r_b:         {value: [0, 0, -3.0],  unit: cm,",
    )
    assert cm_text != text, "örnek dosyadaki r_b satırı beklenen biçimde değil"
    cm_path = tmp_path / "example_auv_cm.yaml"
    cm_path.write_text(cm_text, encoding="utf-8")

    spec_m = load_vehicle_spec(example_vehicle_path)
    spec_cm = load_vehicle_spec(cm_path)
    np.testing.assert_allclose(spec_cm.params["r_b"].value, spec_m.params["r_b"].value)


# --- yanlış boyut hata fırlatır ----------------------------------------------


def test_mass_unit_where_length_expected_raises():
    with pytest.raises(UnitError):
        to_si(1.0, "kg", DIM_LENGTH)


def test_length_unit_where_mass_expected_raises():
    with pytest.raises(UnitError):
        to_si(1.0, "m", DIM_MASS)


def test_param_block_with_wrong_dimension_raises():
    raw = {"value": [0, 0, -0.03], "unit": "kg", "source": "test"}
    with pytest.raises(UnitError) as exc:
        load_param("r_b", raw, DIM_LENGTH)
    assert "r_b" in str(exc.value)


def test_unknown_unit_raises():
    with pytest.raises(UnitError):
        to_si(1.0, "furlongs_per_fortnight", DIM_LENGTH)


def test_vehicle_yaml_with_wrong_dimension_raises(tmp_path, example_vehicle_path):
    text = example_vehicle_path.read_text(encoding="utf-8")
    bad = text.replace(
        "r_b:         {value: [0, 0, -0.03],  unit: m,",
        "r_b:         {value: [0, 0, -0.03],  unit: kg,",
    )
    assert bad != text
    bad_path = tmp_path / "bad_units.yaml"
    bad_path.write_text(bad, encoding="utf-8")
    with pytest.raises(UnitError):
        load_vehicle_spec(bad_path)


# --- zorunlu alanlar ----------------------------------------------------------


def test_missing_unit_raises():
    with pytest.raises(UnitError):
        load_param("mass", {"value": 23.0, "source": "test"}, DIM_MASS)


def test_missing_source_raises():
    from uwsim.params.schema import ParamError

    with pytest.raises(ParamError) as exc:
        load_param("mass", {"value": 23.0, "unit": "kg"}, DIM_MASS)
    assert "source" in str(exc.value)


def test_two_uncertainties_at_once_raises():
    from uwsim.params.schema import ParamError

    raw = {"value": 23.0, "unit": "kg", "source": "t", "sigma": 0.1, "sigma_pct": 5}
    with pytest.raises(ParamError):
        load_param("mass", raw, DIM_MASS)


def test_dimensionless_requires_explicit_unit():
    p = load_param(
        "added_mass_diag",
        {"value": [1, 2, 3, 4, 5, 6], "unit": "dimensionless", "source": "t"},
        None,
    )
    np.testing.assert_allclose(p.value, [1, 2, 3, 4, 5, 6])


def test_per_component_units_are_converted():
    """Karışık birimli vektör: her bileşene ayrı birim verilebilir (DECISIONS.md)."""
    raw = {
        "value": [100.0, 1.0],
        "unit": ["cm", "m"],
        "source": "t",
    }
    p = load_param("mixed", raw, None)
    np.testing.assert_allclose(p.value, [1.0, 1.0])
