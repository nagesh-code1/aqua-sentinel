import math

import pytest

from aqua_sensors.battery_sim import pack_voltage, power_draw
from aqua_sensors.hazard_field import FirstOrderLag, HazardField, ls_slope, offset_point
from aqua_sensors.sonar_node import nearest_echo

FIELD = {
    'ambient': {'temperature_c': 16.0, 'humidity_pct': 75.0, 'o2_pct': 20.9},
    'gas_zones': [{'name': 'h2s', 'center': [5.0, 0.0], 'sigma': 1.5, 'h2s_ppm': 40.0, 'o2_drop_pct': 1.0}],
    'water_zones': [{'name': 'pool', 'box': [10.0, -1.0, 14.0, 1.0], 'depth_m': 0.10,
                     'rise_m_per_min': 0.05, 'max_depth_m': 0.30, 'edge_m': 0.4}],
    'heat_sources': [{'name': 'pipe', 'center': [0.0, 5.0, 0.5], 'temperature_c': 66.0, 'radius': 1.0}],
}


@pytest.fixture
def field():
    return HazardField.from_dict(FIELD)


def test_gas_peaks_at_zone_centre(field):
    g = field.gas(5.0, 0.0)
    assert g['h2s_ppm'] == pytest.approx(40.0)
    assert g['o2_pct'] == pytest.approx(19.9)
    assert g['ch4_lel_pct'] == 0.0


def test_gas_falls_off_as_gaussian(field):
    one_sigma = field.gas(6.5, 0.0)['h2s_ppm']
    assert one_sigma == pytest.approx(40.0 * math.exp(-0.5), rel=1e-6)
    assert field.gas(20.0, 0.0)['h2s_ppm'] < 1e-6
    assert field.gas(20.0, 0.0)['o2_pct'] == pytest.approx(20.9)


def test_water_depth_inside_edge_and_outside(field):
    assert field.water_depth(12.0, 0.0) == pytest.approx(0.10)
    assert field.water_depth(10.2, 0.0) == pytest.approx(0.05)     # half way up the 0.4 m taper
    assert field.water_depth(9.0, 0.0) == 0.0


def test_water_rises_and_caps(field):
    assert field.water_depth(12.0, 0.0, t=120.0) == pytest.approx(0.20)
    assert field.water_depth(12.0, 0.0, t=3600.0) == pytest.approx(0.30)


def test_heat_raises_air_temperature_locally(field):
    assert field.temperature(0.0, 5.0, 0.5) == pytest.approx(66.0)
    assert field.temperature(0.0, -10.0, 0.5) == pytest.approx(16.0, abs=1e-6)


def test_humidity_higher_near_water(field):
    assert field.humidity(12.0, 0.0) > field.humidity(-10.0, 0.0)
    assert field.humidity(12.0, 0.0) <= 100.0


def test_invalid_field_rejected():
    with pytest.raises(ValueError):
        HazardField.from_dict({'water_zones': [{'name': 'bad', 'box': [1, 1, 0, 2], 'depth_m': 0.1}]})
    with pytest.raises(ValueError):
        HazardField.from_dict({'gas_zones': [{'name': 'bad', 'center': [0, 0], 'sigma': 0}]})


def test_empty_field_is_clean_and_dry():
    f = HazardField.from_dict({})
    assert f.gas(0, 0)['h2s_ppm'] == 0.0 and f.water_depth(0, 0) == 0.0


def test_first_order_lag_converges():
    lag = FirstOrderLag(tau=2.0)
    lag.update(0.0, 0.1)
    for _ in range(100):           # 10 s = 5 tau
        y = lag.update(10.0, 0.1)
    assert y == pytest.approx(10.0, rel=0.01)
    assert FirstOrderLag(0.0).update(5.0, 0.1) == 5.0


def test_offset_point_rotates_with_yaw():
    x, y = offset_point(1.0, 2.0, math.pi / 2, 0.3, 0.0)
    assert (x, y) == pytest.approx((1.0, 2.3))


def test_sonar_nearest_echo():
    assert nearest_echo([3.0, 1.2, float('inf'), 0.01, 2.0]) == 1.2
    assert nearest_echo([float('inf')] * 25) == 4.0


def test_battery_curve_and_power():
    assert pack_voltage(1.0) == pytest.approx(29.05)
    assert pack_voltage(0.0) == pytest.approx(21.0)
    assert pack_voltage(0.5) < pack_voltage(0.8)
    assert power_draw(0.0, 35, 140) == 35
    assert power_draw(7.3, 35, 140) == pytest.approx(175)


def test_ls_slope_recovers_trend_under_noise():
    import random
    rng = random.Random(1)
    samples = [(0.2 * i, 0.0005 * (0.2 * i) + rng.gauss(0, 0.003)) for i in range(50)]
    assert ls_slope(samples) * 60 == pytest.approx(0.03, abs=0.008)
    assert ls_slope([(0, 1), (1, 2)]) == 0.0
    assert ls_slope([(1, 1), (1, 2), (1, 3)]) == 0.0
