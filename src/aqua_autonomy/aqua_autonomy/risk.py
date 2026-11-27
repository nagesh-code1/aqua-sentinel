"""Hazard classification and risk scoring (pure Python, unit-tested).

Severity levels: 0 OK, 1 CAUTION, 2 WARNING, 3 DANGER.
Thresholds follow common confined-space gas monitor alarm levels.
"""
from dataclasses import dataclass
from typing import Dict, List

LEVELS = ('OK', 'CAUTION', 'WARNING', 'DANGER')

# metric: (caution, warning, danger) - value >= threshold triggers the level
RULES = {
    'h2s_ppm': (5.0, 10.0, 50.0),
    'ch4_lel_pct': (5.0, 10.0, 25.0),
    'co_ppm': (25.0, 35.0, 200.0),
    'water_depth_m': (0.03, 0.08, 0.15),     # wheel diameter 0.22 m
    'temperature_c': (35.0, 45.0, 60.0),
}
O2_RULES = (20.0, 19.5, 18.0)                 # value <= threshold triggers the level
WEIGHTS = {'h2s_ppm': 1.0, 'ch4_lel_pct': 1.0, 'co_ppm': 0.9, 'o2_pct': 1.0,
           'water_depth_m': 0.8, 'temperature_c': 0.7}
HAZARD_TYPE = {'h2s_ppm': 'toxic_gas', 'ch4_lel_pct': 'explosive_gas', 'co_ppm': 'toxic_gas',
               'o2_pct': 'oxygen_deficiency', 'water_depth_m': 'flooding', 'temperature_c': 'excess_heat'}


@dataclass(frozen=True)
class Finding:
    metric: str
    value: float
    level: int
    hazard: str

    @property
    def label(self):
        return LEVELS[self.level]


def classify(readings: Dict[str, float]) -> List[Finding]:
    out = []
    for metric, value in readings.items():
        if metric in RULES:
            level = sum(value >= t for t in RULES[metric])
        elif metric == 'o2_pct':
            level = sum(value <= t for t in O2_RULES)
        else:
            continue
        out.append(Finding(metric, float(value), int(level), HAZARD_TYPE[metric]))
    return out


def risk_score(findings: List[Finding]) -> float:
    """0..100. Dominated by the worst finding, nudged up by additional ones."""
    if not findings:
        return 0.0
    per = sorted((WEIGHTS[f.metric] * f.level / 3.0 for f in findings), reverse=True)
    score = per[0] + 0.15 * sum(per[1:])
    return round(min(1.0, score) * 100.0, 1)


def decide(findings: List[Finding], battery_frac: float, ahead_risk: float = 0.0) -> str:
    """Autonomous decision from current findings."""
    worst = max((f.level for f in findings), default=0)
    if battery_frac < 0.15:
        return 'RETURN_TO_BASE'
    if worst >= 3:
        types = {f.hazard for f in findings if f.level >= 3}
        if 'explosive_gas' in types or 'oxygen_deficiency' in types:
            return 'REPORT_EMERGENCY'
        return 'AVOID_AREA'
    if worst == 2 or ahead_risk >= 50:
        return 'INVESTIGATE'
    return 'CONTINUE'
