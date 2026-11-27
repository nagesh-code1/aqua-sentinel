"""Procedural, tileable PBR textures for drainage tunnels (albedo + normal + roughness).

Everything is generated from seeded noise, so the worlds are reproducible and need no
downloaded assets. Output: models/aqua_textures/materials/textures/*.png
"""
from __future__ import annotations

import os

import cv2
import numpy as np


def fractal_noise(h: int, w: int, rng: np.random.Generator, beta: float = 2.0, low_cut: float = 1.0) -> np.ndarray:
    """Periodic 1/f^beta noise in [0, 1] (FFT synthesis => tiles seamlessly)."""
    fy = np.fft.fftfreq(h)[:, None] * h
    fx = np.fft.fftfreq(w)[None, :] * w
    f = np.sqrt(fx ** 2 + fy ** 2)
    f[0, 0] = 1.0
    amp = 1.0 / np.maximum(f, low_cut) ** (beta / 2.0)
    amp[0, 0] = 0.0
    phase = rng.uniform(0, 2 * np.pi, (h, w))
    spec = amp * np.exp(1j * phase)
    n = np.real(np.fft.ifft2(spec))
    n -= n.min()
    return n / max(n.max(), 1e-9)


def normal_from_height(height: np.ndarray, strength: float) -> np.ndarray:
    """Tangent-space normal map (uint8 RGB) from a periodic height field."""
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * strength
    dy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * strength
    n = np.dstack([-dx, dy, np.ones_like(height)])
    n /= np.linalg.norm(n, axis=2, keepdims=True)
    return ((n * 0.5 + 0.5) * 255).astype(np.uint8)


def _save(out_dir, name, rgb_float=None, gray_float=None, rgb_u8=None):
    path = os.path.join(out_dir, name)
    if rgb_u8 is not None:
        img = rgb_u8
    elif rgb_float is not None:
        img = (np.clip(rgb_float, 0, 1) * 255).astype(np.uint8)
    else:
        img = (np.clip(gray_float, 0, 1) * 255).astype(np.uint8)
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    cv2.imwrite(path, img)
    return path


def brick_wall(out_dir: str, rng: np.random.Generator, size: int = 1024) -> None:
    """Sewer brick, 1024 px = 3.2 m square. Bottom: wet algae/waterline band. v=0 is the floor."""
    px_per_m = size / 3.2
    bw, bh, mortar = int(0.25 * px_per_m), int(0.075 * px_per_m), 3
    rows, cols = size // bh + 1, size // bw + 2
    base = np.array([0.42, 0.24, 0.17])
    alb = np.zeros((size, size, 3))
    height = np.zeros((size, size))
    for r in range(rows):
        off = (bw // 2) * (r % 2)
        for c in range(cols):
            y0, x0 = r * bh, c * bw - off
            tint = base * rng.uniform(0.7, 1.15) + rng.normal(0, 0.03, 3)
            ys = slice(max(0, y0 + mortar), min(size, y0 + bh))
            for xa, xb in ((x0 + mortar, x0 + bw), (x0 + mortar + size, x0 + bw + size)):
                xs = slice(max(0, xa), min(size, xb))
                if ys.start < ys.stop and xs.start < xs.stop:
                    alb[ys, xs] = tint
                    height[ys, xs] = 1.0
    mortar_col = np.array([0.30, 0.28, 0.25])
    alb[height == 0] = mortar_col
    grain = fractal_noise(size, size, rng, beta=1.6)
    blotch = fractal_noise(size, size, rng, beta=3.2)
    alb *= (0.75 + 0.45 * grain)[..., None]
    alb *= (0.65 + 0.5 * blotch)[..., None]
    # waterline: algae/silt band in the bottom 0.45 m, fading upward with drips
    v = np.linspace(1.0, 0.0, size)[:, None] * 3.2           # metres above floor per row
    streaks = fractal_noise(size, size, rng, beta=1.2)
    band = np.clip((0.45 + 0.25 * (streaks - 0.5) - v) / 0.25, 0, 1)
    algae = np.array([0.16, 0.18, 0.10])
    alb = alb * (1 - band[..., None] * 0.85) + algae * band[..., None] * 0.85
    drip = (np.abs(np.sin(np.linspace(0, 40 * np.pi, size)))[None, :] ** 30) * (v < 2.6) * fractal_noise(size, size, rng, beta=2.5)
    alb *= (1 - 0.35 * drip)[..., None]
    height = cv2.GaussianBlur(height, (5, 5), 0) + 0.15 * grain
    rough = np.clip(0.85 - 0.5 * band - 0.15 * blotch, 0.2, 0.95)
    _save(out_dir, 'brick_albedo.png', alb)
    _save(out_dir, 'brick_normal.png', rgb_u8=normal_from_height(height, 6.0))
    _save(out_dir, 'brick_rough.png', gray_float=rough)


def concrete(out_dir: str, rng: np.random.Generator, name: str, tint, wet: float, size: int = 1024) -> None:
    """Concrete with sediment, cracks and (if wet) dark glossy patches."""
    n1 = fractal_noise(size, size, rng, beta=1.4)
    n2 = fractal_noise(size, size, rng, beta=3.0)
    alb = np.array(tint)[None, None, :] * (0.7 + 0.4 * n1[..., None]) * (0.7 + 0.5 * n2[..., None])
    cracks = np.zeros((size, size), np.float32)
    for _ in range(14):
        x, y = rng.uniform(0, size, 2)
        ang = rng.uniform(0, np.pi)
        for _ in range(int(rng.integers(30, 120))):
            ang += rng.normal(0, 0.25)
            nx, ny = x + 6 * np.cos(ang), y + 6 * np.sin(ang)
            cv2.line(cracks, (int(x) % size, int(y) % size), (int(nx) % size, int(ny) % size), 1.0, 1)
            x, y = nx % size, ny % size
    cracks = cv2.GaussianBlur(cracks, (3, 3), 0)
    alb *= (1 - 0.55 * cracks)[..., None]
    wet_mask = np.clip((fractal_noise(size, size, rng, beta=3.4) - (1 - wet)) * 4, 0, 1)
    alb *= (1 - 0.45 * wet_mask)[..., None]
    rough = np.clip(0.9 - 0.75 * wet_mask - 0.1 * n1, 0.08, 0.95)
    height = 0.6 * n1 + 0.4 * n2 - 0.8 * cracks
    _save(out_dir, f'{name}_albedo.png', alb)
    _save(out_dir, f'{name}_normal.png', rgb_u8=normal_from_height(height, 3.0))
    _save(out_dir, f'{name}_rough.png', gray_float=rough)


def rust_metal(out_dir: str, rng: np.random.Generator, size: int = 512) -> None:
    n1 = fractal_noise(size, size, rng, beta=2.6)
    n2 = fractal_noise(size, size, rng, beta=1.3)
    paint = np.array([0.20, 0.30, 0.33])
    rust = np.array([0.42, 0.20, 0.08])
    m = np.clip((n1 - 0.45) * 5, 0, 1)
    alb = paint * (1 - m[..., None]) + rust * m[..., None]
    alb *= (0.75 + 0.4 * n2)[..., None]
    _save(out_dir, 'rust_albedo.png', alb)
    _save(out_dir, 'rust_normal.png', rgb_u8=normal_from_height(0.5 * n1 + 0.5 * n2 * m, 4.0))
    _save(out_dir, 'rust_rough.png', gray_float=np.clip(0.45 + 0.5 * m, 0, 1))


def rock(out_dir: str, rng: np.random.Generator, size: int = 512) -> None:
    n1 = fractal_noise(size, size, rng, beta=2.0)
    n2 = fractal_noise(size, size, rng, beta=3.5)
    alb = np.array([0.36, 0.34, 0.31])[None, None, :] * (0.6 + 0.6 * n1[..., None]) * (0.75 + 0.4 * n2[..., None])
    _save(out_dir, 'rock_albedo.png', alb)
    _save(out_dir, 'rock_normal.png', rgb_u8=normal_from_height(n1 + n2, 5.0))


def water(out_dir: str, rng: np.random.Generator, size: int = 512) -> None:
    """Murky sewer water: brown-green with subtle ripple normals."""
    n = fractal_noise(size, size, rng, beta=2.8)
    alb = np.array([0.10, 0.11, 0.07])[None, None, :] * (0.8 + 0.4 * n[..., None])
    _save(out_dir, 'water_albedo.png', alb)
    ripple = fractal_noise(size, size, rng, beta=1.8)
    _save(out_dir, 'water_normal.png', rgb_u8=normal_from_height(ripple, 1.5))


def generate_all(out_dir: str, seed: int = 2026) -> list:
    os.makedirs(out_dir, exist_ok=True)
    rng = np.random.default_rng(seed)
    brick_wall(out_dir, rng)
    concrete(out_dir, rng, 'floor', tint=(0.33, 0.31, 0.27), wet=0.55)
    concrete(out_dir, rng, 'ceiling', tint=(0.40, 0.40, 0.38), wet=0.15)
    rust_metal(out_dir, rng)
    rock(out_dir, rng)
    water(out_dir, rng)
    return sorted(os.listdir(out_dir))
