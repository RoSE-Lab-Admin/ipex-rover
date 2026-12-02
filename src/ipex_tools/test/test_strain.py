import math

import pytest

from ipex_tools import strain


def calibrated():
    cal = strain.default_cal()
    strain.set_tare(cal, 'front', 1.80)
    strain.add_point(cal, 'front', 2.0, 1.80 + 0.020)
    strain.add_point(cal, 'front', 4.0, 1.80 + 0.040)
    return cal


def test_slope_fit_through_zero():
    cal = calibrated()
    assert cal['arms']['front']['slope_v_per_kg'] == pytest.approx(0.010)
    assert strain.to_kg(cal, 'front', 1.80 + 0.030) == pytest.approx(3.0)


def test_negative_slope_works():
    cal = strain.default_cal()
    strain.set_tare(cal, 'rear', 2.0)
    strain.add_point(cal, 'rear', 5.0, 2.0 - 0.050)
    assert strain.to_kg(cal, 'rear', 2.0 - 0.020) == pytest.approx(2.0)


def test_retare_shifts_zero_but_keeps_slope():
    cal = calibrated()
    strain.set_tare(cal, 'front', 1.85)
    assert strain.to_kg(cal, 'front', 1.85) == pytest.approx(0.0)
    assert strain.to_kg(cal, 'front', 1.87) == pytest.approx(2.0)


def test_uncalibrated_raises():
    cal = strain.default_cal()
    with pytest.raises(strain.StrainError):
        strain.add_point(cal, 'front', 1.0, 2.0)       # no tare
    strain.set_tare(cal, 'front', 2.0)
    with pytest.raises(strain.StrainError):
        strain.to_kg(cal, 'front', 2.1)                # no slope
    with pytest.raises(strain.StrainError):
        strain.add_point(cal, 'front', 0.0, 2.0)


def test_save_load_roundtrip(tmp_path):
    cal = calibrated()
    cal['settings']['divider_ratio'] = 1.52
    path = str(tmp_path / 'strain_cal.yaml')
    strain.save_cal(cal, path)
    back = strain.load_cal(path)
    assert back['settings']['divider_ratio'] == 1.52
    assert back['arms']['front']['slope_v_per_kg'] == pytest.approx(0.010)
    assert back['arms']['rear']['tare_v'] is None


def test_conditions_ok():
    cal = strain.default_cal()
    assert strain.check_conditions(cal, 0.3, [0.0, 0.0], [1.77] * 30) == []


@pytest.mark.parametrize('angle, drums, means, word', [
    (5.0, [0.0, 0.0], [1.77] * 30, 'needs'),
    (None, [0.0], [1.77] * 30, 'angle unknown'),
    (0.0, [0.5, 0.5], [1.77] * 30, 'drums are turning'),
    (0.0, [], [1.77] * 30, 'drum speed unknown'),
    (0.0, [0.0], [1.77] * 3, 'only 3'),
    (0.0, [0.0], [3.29] * 30, 'clipped'),
    (0.0, [0.0], [1.70, 1.80] * 15, 'not settled'),
])
def test_conditions_refuse(angle, drums, means, word):
    problems = strain.check_conditions(strain.default_cal(), angle, drums, means)
    assert any(word in p for p in problems), problems


def test_divider_conversion():
    cal = strain.default_cal()
    assert strain.to_sensor_v(cal, 2.0) == pytest.approx(3.0)
    m, sd = strain.mean_sd([1.0, 3.0])
    assert m == 2.0 and sd == 1.0
    assert all(math.isnan(x) for x in strain.mean_sd([]))
