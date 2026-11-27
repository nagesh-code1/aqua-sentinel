"""Ground-truth environmental field of a drainage world: gas, water, heat, humidity.

One YAML file per world (aqua_gazebo/worlds/<world>.hazards.yaml) is the single source of
truth. The simulated sensors sample it; later milestones use it to score hazard detection.
Pure Python + math only, so it is unit-testable without ROS.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

import yaml

GASES = ('ch4_lel_pct', 'h2s_ppm', 'co_ppm')


@dataclass(frozen=True)
class GasZone:
    name: str
    center: tuple
    sigma: float
    peaks: Dict[str, float]
    o2_drop_pct: float = 0.0
    pulse_period_s: float = 0.0
    pulse_amplitude: float = 0.0

    def weight(self, x: float, y: float) -> float:
        d2 = (x - self.center[0]) ** 2 + (y - self.center[1]) ** 2
        return math.exp(-d2 / (2.0 * self.sigma ** 2))

    def pulse(self, t: float) -> float:
        if self.pulse_period_s <= 0:
            return 1.0
        return 1.0 + self.pulse_amplitude * math.sin(2 * math.pi * t / self.pulse_period_s)


@dataclass(frozen=True)
class WaterZone:
    name: str
    box: tuple                # xmin, ymin, xmax, ymax
    depth_m: float
    rise_m_per_min: float = 0.0
    max_depth_m: Optional[float] = None
    start_s: float = 0.0
    edge_m: float = 0.4       # depth tapers to 0 over this distance at the box edges

    def depth(self, x: float, y: float, t: float) -> float:
        xmin, ymin, xmax, ymax = self.box
        inside = min(x - xmin, xmax - x, y - ymin, ymax - y)
        if inside <= 0:
            return 0.0
        level = self.depth_m + self.rise_m_per_min * max(0.0, t - self.start_s) / 60.0
        if self.max_depth_m is not None:
            level = min(level, self.max_depth_m)
        taper = min(1.0, inside / self.edge_m) if self.edge_m > 0 else 1.0
        return max(0.0, level * taper)

    def distance(self, x: float, y: float) -> float:
        xmin, ymin, xmax, ymax = self.box
        dx = max(xmin - x, 0.0, x - xmax)
        dy = max(ymin - y, 0.0, y - ymax)
        return math.hypot(dx, dy)


@dataclass(frozen=True)
class HeatSource:
    name: str
    center: tuple             # x, y, z
    temperature_c: float
    radius: float

    def air_delta(self, x: float, y: float, z: float, ambient_c: float) -> float:
        d2 = sum((a - b) ** 2 for a, b in zip((x, y, z), self.center))
        return (self.temperature_c - ambient_c) * math.exp(-d2 / (self.radius ** 2))


@dataclass(frozen=True)
class HazardField:
    ambient_temperature_c: float = 18.0
    ambient_humidity_pct: float = 80.0
    ambient_o2_pct: float = 20.9
    gas_zones: List[GasZone] = field(default_factory=list)
    water_zones: List[WaterZone] = field(default_factory=list)
    heat_sources: List[HeatSource] = field(default_factory=list)

    # ---- construction ------------------------------------------------
    @staticmethod
    def from_dict(d: dict) -> 'HazardField':
        amb = d.get('ambient', {}) or {}
        gas = []
        for z in d.get('gas_zones', []) or []:
            peaks = {g: float(z.get(g, 0.0)) for g in GASES}
            gas.append(GasZone(name=z['name'], center=tuple(z['center'][:2]), sigma=float(z['sigma']),
                               peaks=peaks, o2_drop_pct=float(z.get('o2_drop_pct', 0.0)),
                               pulse_period_s=float(z.get('pulse_period_s', 0.0)),
                               pulse_amplitude=float(z.get('pulse_amplitude', 0.0))))
        water = []
        for z in d.get('water_zones', []) or []:
            water.append(WaterZone(name=z['name'], box=tuple(z['box']), depth_m=float(z['depth_m']),
                                   rise_m_per_min=float(z.get('rise_m_per_min', 0.0)),
                                   max_depth_m=z.get('max_depth_m'), start_s=float(z.get('start_s', 0.0)),
                                   edge_m=float(z.get('edge_m', 0.4))))
        heat = [HeatSource(name=h['name'], center=tuple(h['center']), temperature_c=float(h['temperature_c']),
                           radius=float(h['radius'])) for h in d.get('heat_sources', []) or []]
        for z in gas:
            if z.sigma <= 0:
                raise ValueError(f'gas zone {z.name}: sigma must be > 0')
        for z in water:
            if z.box[0] >= z.box[2] or z.box[1] >= z.box[3]:
                raise ValueError(f'water zone {z.name}: box must be [xmin, ymin, xmax, ymax]')
        return HazardField(ambient_temperature_c=float(amb.get('temperature_c', 18.0)),
                           ambient_humidity_pct=float(amb.get('humidity_pct', 80.0)),
                           ambient_o2_pct=float(amb.get('o2_pct', 20.9)),
                           gas_zones=gas, water_zones=water, heat_sources=heat)

    @staticmethod
    def load(path: str) -> 'HazardField':
        with open(path, 'r', encoding='utf-8') as f:
            return HazardField.from_dict(yaml.safe_load(f) or {})

    # ---- sampling ----------------------------------------------------
    def gas(self, x: float, y: float, t: float = 0.0) -> Dict[str, float]:
        out = {g: 0.0 for g in GASES}
        o2 = self.ambient_o2_pct
        for z in self.gas_zones:
            w = z.weight(x, y) * z.pulse(t)
            for g in GASES:
                out[g] += z.peaks[g] * w
            o2 -= z.o2_drop_pct * w
        out['o2_pct'] = max(0.0, o2)
        return out

    def water_depth(self, x: float, y: float, t: float = 0.0) -> float:
        return max((z.depth(x, y, t) for z in self.water_zones), default=0.0)

    def temperature(self, x: float, y: float, z: float = 0.5) -> float:
        return self.ambient_temperature_c + sum(
            h.air_delta(x, y, z, self.ambient_temperature_c) for h in self.heat_sources)

    def humidity(self, x: float, y: float) -> float:
        if not self.water_zones:
            return self.ambient_humidity_pct
        d = min(z.distance(x, y) for z in self.water_zones)
        return min(100.0, self.ambient_humidity_pct + 15.0 * math.exp(-d / 2.0))


class FirstOrderLag:
    """Sensor response: y += (u - y) * dt / tau. tau <= 0 means instantaneous."""

    def __init__(self, tau: float):
        self.tau = tau
        self.y: Optional[float] = None

    def update(self, u: float, dt: float) -> float:
        if self.y is None or self.tau <= 0:
            self.y = u
        else:
            self.y += (u - self.y) * min(1.0, dt / self.tau)
        return self.y


def offset_point(x: float, y: float, yaw: float, dx: float, dy: float) -> Sequence[float]:
    """Point (dx, dy) in the robot frame expressed in the world frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * dx - s * dy, y + s * dx + c * dy


def ls_slope(samples) -> float:
    """Least-squares slope of [(t, value), ...]; 0.0 if fewer than 3 samples or no time spread."""
    n = len(samples)
    if n < 3:
        return 0.0
    mt = sum(t for t, _ in samples) / n
    mv = sum(v for _, v in samples) / n
    den = sum((t - mt) ** 2 for t, _ in samples)
    if den <= 1e-12:
        return 0.0
    return sum((t - mt) * (v - mv) for t, v in samples) / den
