import numpy as np

from aqua_autonomy.explorer import choose
from aqua_autonomy.risk import classify, decide, risk_score


def lv(readings):
    return {f.metric: f.level for f in classify(readings)}


def test_clean_air_is_ok():
    f = classify({'h2s_ppm': 0.5, 'ch4_lel_pct': 0, 'co_ppm': 1, 'o2_pct': 20.9, 'water_depth_m': 0, 'temperature_c': 17})
    assert all(x.level == 0 for x in f)
    assert risk_score(f) == 0.0
    assert decide(f, 0.9) == 'CONTINUE'


def test_thresholds():
    assert lv({'h2s_ppm': 12})['h2s_ppm'] == 2
    assert lv({'h2s_ppm': 60})['h2s_ppm'] == 3
    assert lv({'o2_pct': 19.0})['o2_pct'] == 2
    assert lv({'water_depth_m': 0.09})['water_depth_m'] == 2
    assert lv({'temperature_c': 65})['temperature_c'] == 3


def test_decisions():
    assert decide(classify({'h2s_ppm': 60}), 0.9) == 'AVOID_AREA'
    assert decide(classify({'ch4_lel_pct': 30}), 0.9) == 'REPORT_EMERGENCY'
    assert decide(classify({'water_depth_m': 0.09}), 0.9) == 'INVESTIGATE'
    assert decide(classify({}), 0.1) == 'RETURN_TO_BASE'


def test_risk_grows_with_more_hazards():
    one = risk_score(classify({'h2s_ppm': 12}))
    two = risk_score(classify({'h2s_ppm': 12, 'water_depth_m': 0.09}))
    assert 0 < one < two <= 100
    assert risk_score(classify({'h2s_ppm': 100})) == 100.0


def _scan(fn):
    ang = np.linspace(-np.pi, np.pi, 720, endpoint=False)
    return np.array([fn(a) for a in ang]), ang


def test_explorer_goes_straight_down_open_corridor():
    r, ang = _scan(lambda a: min(1.1 / max(abs(np.sin(a)), 1e-3), 20.0))   # 2.2 m wide tunnel
    v, w, a = choose(r, ang)
    assert v > 0.3 and abs(a) < 0.1


def test_explorer_steers_around_obstacle_on_left():
    def f(a):
        wall = min(1.1 / max(abs(np.sin(a)), 1e-3), 20.0)
        return min(wall, 1.6) if 0.25 < a < 0.6 else wall    # debris ahead-left (y 0.4..0.9) at 1.6 m
    r, ang = _scan(f)
    v, w, a = choose(r, ang)
    assert a < 0 and w < 0


def test_explorer_reports_boxed_in():
    r, ang = _scan(lambda a: 0.6)
    v, w, a = choose(r, ang)
    assert a is None and v == 0.0
