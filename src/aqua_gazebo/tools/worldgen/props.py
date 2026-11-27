"""Props for drainage worlds as SDF snippets: pipes, broken/leaking pipes, rubble, barrels, crates,
lamps, manhole shafts, grates, mist, water surfaces. Also writes the rock meshes and smoke sprite."""
from __future__ import annotations

import math
import os

import cv2
import numpy as np

TEX = 'model://aqua_textures/materials/textures'


def pbr(name: str, rough: bool = True, normal: bool = True, diffuse='1 1 1 1', extra: str = '') -> str:
    maps = f'<albedo_map>{TEX}/{name}_albedo.png</albedo_map>'
    if normal:
        maps += f'<normal_map>{TEX}/{name}_normal.png</normal_map>'
    if rough:
        maps += f'<roughness_map>{TEX}/{name}_rough.png</roughness_map>'
    return (f'<material><ambient>{diffuse}</ambient><diffuse>{diffuse}</diffuse><specular>0.2 0.2 0.2 1</specular>{extra}'
            f'<pbr><metal>{maps}<metalness>0.0</metalness></metal></pbr></material>')


def color(rgb, emissive=None) -> str:
    e = f'<emissive>{emissive}</emissive>' if emissive else ''
    return f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse><specular>0.1 0.1 0.1 1</specular>{e}</material>'


def static_model(name: str, pose, links: str) -> str:
    x, y, z, r, p, yw = (list(pose) + [0, 0, 0])[:6]
    return (f'<model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} {r:.4f} {p:.4f} {yw:.4f}</pose>'
            f'{links}</model>\n')


def box_geom(sx, sy, sz):
    return f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'


def cyl_geom(r, length):
    return f'<geometry><cylinder><radius>{r:.3f}</radius><length>{length:.3f}</length></cylinder></geometry>'


def _thermal(temp_k):
    return (f'<plugin filename="gz-sim-thermal-system" name="gz::sim::systems::Thermal">'
            f'<temperature>{temp_k:.2f}</temperature></plugin>') if temp_k else ''


# ------------------------------------------------------------------ assets
def write_rock_meshes(mesh_dir: str, n: int = 6, seed: int = 11) -> list:
    """Low-poly irregular rocks (displaced icospheres, ~1 m nominal) with spherical UVs."""
    os.makedirs(mesh_dir, exist_ok=True)
    rng = np.random.default_rng(seed)
    t = (1 + 5 ** 0.5) / 2
    base_v = np.array([[-1, t, 0], [1, t, 0], [-1, -t, 0], [1, -t, 0], [0, -1, t], [0, 1, t], [0, -1, -t], [0, 1, -t],
                       [t, 0, -1], [t, 0, 1], [-t, 0, -1], [-t, 0, 1]], float)
    base_f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6),
              (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10),
              (8, 6, 7), (9, 8, 1)]
    paths = []
    for k in range(n):
        verts = [v / np.linalg.norm(v) for v in base_v]
        faces = list(base_f)
        for _ in range(2):   # subdivide twice
            cache, nf = {}, []

            def mid(a, b):
                key = (min(a, b), max(a, b))
                if key not in cache:
                    m = (verts[a] + verts[b]) / 2
                    verts.append(m / np.linalg.norm(m))
                    cache[key] = len(verts) - 1
                return cache[key]
            for a, b, c in faces:
                ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
                nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
            faces = nf
        V = np.array(verts)
        scale = np.array([rng.uniform(0.8, 1.3), rng.uniform(0.7, 1.1), rng.uniform(0.45, 0.8)])
        bumps = np.array([1.0 + 0.18 * np.sin(3 * v @ rng.normal(size=3)) + 0.08 * rng.normal() for v in V])
        V = V * bumps[:, None] * scale * 0.5
        V[:, 2] = np.maximum(V[:, 2], -0.1 * scale[2])     # flattened base sits on the floor
        path = os.path.join(mesh_dir, f'rock_{k}.obj')
        with open(path, 'w', encoding='ascii') as fh:
            fh.write(f'o rock_{k}\n')
            for x, y, z in V:
                fh.write(f'v {x:.4f} {y:.4f} {z:.4f}\n')
            for x, y, z in V:
                fh.write(f'vt {0.5 + math.atan2(y, x) / (2 * math.pi):.4f} {0.5 + z:.4f}\n')
            for a, b, c in faces:
                n = np.cross(V[b] - V[a], V[c] - V[a])
                n = n / (np.linalg.norm(n) + 1e-9)
                fh.write(f'vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}\n')
            for fi, (a, b, c) in enumerate(faces, start=1):
                fh.write(f'f {a+1}/{a+1}/{fi} {b+1}/{b+1}/{fi} {c+1}/{c+1}/{fi}\n')
        paths.append(path)
    return paths


def write_smoke_sprite(tex_dir: str, size: int = 128) -> str:
    rng = np.random.default_rng(5)
    y, x = np.mgrid[-1:1:complex(size), -1:1:complex(size)]
    r = np.sqrt(x ** 2 + y ** 2)
    noise = cv2.GaussianBlur(rng.random((size, size)).astype(np.float32), (0, 0), 6)
    noise = (noise - noise.min()) / (noise.max() - noise.min())
    alpha = np.clip(1 - r, 0, 1) ** 1.6 * (0.6 + 0.4 * noise)
    rgba = np.dstack([np.full_like(alpha, 0.78), np.full_like(alpha, 0.80), np.full_like(alpha, 0.78), alpha])
    path = os.path.join(tex_dir, 'smoke.png')
    cv2.imwrite(path, cv2.cvtColor((rgba * 255).astype(np.uint8), cv2.COLOR_RGBA2BGRA))
    return path


# ------------------------------------------------------------------ props
def pipe_run(name, p0, p1, z, radius=0.12, temp_c=None, brackets=True) -> str:
    (x0, y0), (x1, y1) = p0, p1
    L = math.hypot(x1 - x0, y1 - y0)
    yaw = math.atan2(y1 - y0, x1 - x0)
    temp = (temp_c + 273.15) if temp_c is not None else None
    links = (f'<link name="pipe"><visual name="v"><pose>0 0 0 0 1.5708 0</pose>{cyl_geom(radius, L)}{pbr("rust")}'
             f'{_thermal(temp)}</visual></link>')
    if brackets:
        for k in range(int(L // 2.0) + 1):
            s = -L / 2 + 0.3 + k * 2.0
            if s > L / 2:
                break
            links += (f'<link name="bracket_{k}"><visual name="v"><pose>{s:.2f} 0 {-radius - 0.03:.3f} 0 0 0</pose>'
                      f'{box_geom(0.06, radius * 2.4, 0.04)}{color("0.15 0.15 0.16")}</visual></link>')
    return static_model(name, ((x0 + x1) / 2, (y0 + y1) / 2, z, 0, 0, yaw), links)


def broken_pipe(name, at, axis_yaw, z, radius=0.14, gap=0.35, length=4.0, leak=True) -> str:
    """Pipe split in two with a gap at `at`; optional water leak spraying down (particle emitter)."""
    x, y = at
    half = (length - gap) / 2
    c, s = math.cos(axis_yaw), math.sin(axis_yaw)
    out = ''
    for k, sign in enumerate((-1, 1)):
        cx = x + sign * c * (gap / 2 + half / 2)
        cy = y + sign * s * (gap / 2 + half / 2)
        tilt = sign * 0.06   # sagging broken ends
        out += static_model(f'{name}_part{k}', (cx, cy, z - 0.04, 0, 0, axis_yaw),
                            f'<link name="l"><visual name="v"><pose>0 0 0 0 {1.5708 + tilt:.4f} 0</pose>{cyl_geom(radius, half)}'
                            f'{pbr("rust")}</visual></link>')
    if leak:
        out += static_model(f'{name}_leak', (x, y, z - 0.05, 0, 0, 0), f'''
      <link name="emitter"><particle_emitter name="spray" type="box">
        <emitting>true</emitting><size>{gap*0.6:.2f} {gap*0.6:.2f} 0.05</size>
        <particle_size>0.04 0.04 0.04</particle_size><lifetime>0.9</lifetime>
        <min_velocity>1.2</min_velocity><max_velocity>2.4</max_velocity>
        <pose>0 0 0 0 1.5708 0</pose><rate>120</rate><scale_rate>0.6</scale_rate>
        <color_start>0.55 0.6 0.62 0.9</color_start><color_end>0.4 0.45 0.45 0.0</color_end>
        <material><diffuse>0.7 0.75 0.78 1</diffuse><pbr><metal><albedo_map>{TEX}/smoke.png</albedo_map></metal></pbr></material>
      </particle_emitter></link>''')
    return out


def rubble(name, box, height, blocking, rng, rocks=6) -> str:
    """Rock + broken-slab pile filling box (xmin, ymin, xmax, ymax). Collision: one box envelope."""
    xmin, ymin, xmax, ymax = box
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
    sx, sy = xmax - xmin, ymax - ymin
    links = ''
    n = max(4, int(sx * sy * (6 if blocking else 3)))
    for k in range(n):
        px, py = rng.uniform(xmin + 0.2, xmax - 0.2), rng.uniform(ymin + 0.2, ymax - 0.2)
        # taller in the middle of the pile
        edge = min(px - xmin, xmax - px, py - ymin, ymax - py) / max(0.3, min(sx, sy) / 2)
        sc = rng.uniform(0.35, 0.8) * (0.5 + 0.9 * min(1.0, edge)) * (height / 1.0)
        pz = rng.uniform(0, 0.4) * height * min(1.0, edge)
        links += (f'<link name="rock_{k}"><pose>{px - cx:.2f} {py - cy:.2f} {pz:.2f} {rng.uniform(-.5,.5):.2f} '
                  f'{rng.uniform(-.5,.5):.2f} {rng.uniform(0, 6.28):.2f}</pose><visual name="v"><geometry><mesh>'
                  f'<uri>model://aqua_props/meshes/rock_{rng.integers(0, rocks)}.obj</uri><scale>{sc:.2f} {sc:.2f} {sc:.2f}</scale>'
                  f'</mesh></geometry>{pbr("rock", rough=False)}</visual></link>')
    for k in range(max(2, n // 4)):   # broken concrete slabs leaning in the pile
        px, py = rng.uniform(xmin + 0.3, xmax - 0.3), rng.uniform(ymin + 0.3, ymax - 0.3)
        links += (f'<link name="slab_{k}"><pose>{px - cx:.2f} {py - cy:.2f} {0.25 * height:.2f} {rng.uniform(-.7,.7):.2f} '
                  f'{rng.uniform(-.9,.9):.2f} {rng.uniform(0, 3.14):.2f}</pose><visual name="v">'
                  f'{box_geom(rng.uniform(0.6, 1.2), rng.uniform(0.4, 0.8), 0.12)}{pbr("ceiling")}</visual></link>')
    env_h = height if blocking else height * 0.8
    links += (f'<link name="envelope"><collision name="c"><pose>0 0 {env_h / 2:.2f} 0 0 0</pose>'
              f'{box_geom(sx, sy, env_h)}</collision></link>')
    return static_model(name, (cx, cy, 0), links)


def barrel(name, at, temp_c=None, tipped=False) -> str:
    x, y = at
    pose = (x, y, 0.3 if tipped else 0.45, 1.5708 if tipped else 0, 0, 0.6)
    body = (f'<visual name="v">{cyl_geom(0.29, 0.88)}{color("0.12 0.22 0.35")}{_thermal(temp_c + 273.15 if temp_c else None)}</visual>'
            f'<visual name="band"><pose>0 0 0.2 0 0 0</pose>{cyl_geom(0.295, 0.05)}{pbr("rust", rough=False)}</visual>'
            f'<collision name="c">{cyl_geom(0.29, 0.88)}</collision>')
    return static_model(name, pose, f'<link name="l">{body}</link>')


def crate(name, at, size=(0.8, 0.6, 0.5), yaw=0.3) -> str:
    x, y = at
    sx, sy, sz = size
    return static_model(name, (x, y, sz / 2, 0, 0, yaw),
                        f'<link name="l"><visual name="v">{box_geom(*size)}{color("0.36 0.27 0.16")}</visual>'
                        f'<collision name="c">{box_geom(*size)}</collision></link>')


def lamp(name, at, z, wall_normal_yaw=0.0, intensity=1.0, rng_range=7.0, warm=True) -> str:
    x, y = at
    col = '1.0 0.78 0.45 1' if warm else '0.75 0.85 1.0 1'
    return static_model(name, (x, y, z, 0, 0, wall_normal_yaw), f'''
      <link name="fixture"><visual name="cage">{box_geom(0.12, 0.22, 0.12)}{color("0.1 0.1 0.1")}</visual>
        <visual name="bulb"><pose>0.04 0 0 0 0 0</pose>{box_geom(0.06, 0.16, 0.08)}{color("1 0.9 0.6", emissive="1 0.85 0.5 1")}</visual>
        <light name="light" type="point"><pose>0.2 0 -0.05 0 0 0</pose><diffuse>{col}</diffuse><specular>0.1 0.1 0.1 1</specular>
          <attenuation><range>{rng_range:.1f}</range><constant>0.4</constant><linear>0.15</linear><quadratic>0.04</quadratic></attenuation>
          <intensity>{intensity:.2f}</intensity><cast_shadows>false</cast_shadows></light></link>''')


def manhole_shaft(name, at, ceiling_z, wall_x_side=-1.0) -> str:
    """Daylight from a manhole above + a steel ladder on the nearest wall."""
    x, y = at
    rungs = ''.join(f'<visual name="rung_{k}"><pose>0 0 {0.3 + 0.3 * k:.2f} 0 1.5708 0</pose>'
                    f'{cyl_geom(0.015, 0.4)}{color("0.5 0.5 0.52")}</visual>' for k in range(int(ceiling_z / 0.3)))
    return static_model(name, (x, y, 0, 0, 0, 0), f'''
      <link name="shaft"><visual name="ring"><pose>0 0 {ceiling_z - 0.02:.2f} 0 0 0</pose>{cyl_geom(0.45, 0.05)}{color("0.05 0.05 0.05")}</visual>
        <visual name="opening"><pose>0 0 {ceiling_z - 0.01:.2f} 0 0 0</pose>{cyl_geom(0.38, 0.02)}{color("0.9 0.92 0.95", emissive="0.85 0.9 1 1")}</visual>
        <light name="daylight" type="spot"><pose>0 0 {ceiling_z - 0.05:.2f} 0 0 0</pose><direction>0 0 -1</direction>
          <diffuse>0.85 0.9 1.0 1</diffuse><specular>0.2 0.2 0.2 1</specular>
          <attenuation><range>8</range><constant>0.3</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>
          <spot><inner_angle>0.5</inner_angle><outer_angle>1.2</outer_angle><falloff>1.0</falloff></spot>
          <intensity>3.0</intensity><cast_shadows>false</cast_shadows></light></link>
      <link name="ladder"><pose>{0.55 * wall_x_side:.2f} 0 0 0 0 0</pose>{rungs}
        <visual name="rail_l"><pose>0 0.2 {ceiling_z / 2:.2f} 0 0 0</pose>{cyl_geom(0.02, ceiling_z)}{color("0.45 0.45 0.47")}</visual>
        <visual name="rail_r"><pose>0 -0.2 {ceiling_z / 2:.2f} 0 0 0</pose>{cyl_geom(0.02, ceiling_z)}{color("0.45 0.45 0.47")}</visual></link>''')


def grate(name, at, yaw, width, height=1.6) -> str:
    """Steel bar grate closing a tunnel (lidar sees bars, robot cannot pass)."""
    x, y = at
    bars = ''.join(f'<visual name="bar_{k}"><pose>0 {-width / 2 + 0.06 + k * 0.12:.2f} {height / 2:.2f} 0 0 0</pose>'
                   f'{cyl_geom(0.018, height)}{pbr("rust", rough=False)}</visual>' for k in range(int((width - 0.06) / 0.12) + 1))
    frame = (f'<visual name="top"><pose>0 0 {height:.2f} 0 0 0</pose>{box_geom(0.06, width, 0.06)}{pbr("rust", rough=False)}</visual>'
             f'<collision name="c"><pose>0 0 {height / 2:.2f} 0 0 0</pose>{box_geom(0.05, width, height)}</collision>')
    return static_model(name, (x, y, 0, 0, 0, yaw), f'<link name="l">{bars}{frame}</link>')


def mist(name, box, z=1.0, rate=40) -> str:
    """Low-visibility zone: slow drifting fog sprites."""
    xmin, ymin, xmax, ymax = box
    sx, sy = xmax - xmin, ymax - ymin
    return static_model(name, ((xmin + xmax) / 2, (ymin + ymax) / 2, z, 0, 0, 0), f'''
      <link name="emitter"><particle_emitter name="fog" type="box">
        <emitting>true</emitting><size>{sx:.2f} {sy:.2f} 1.6</size>
        <particle_size>1.4 1.4 1.4</particle_size><lifetime>12</lifetime>
        <min_velocity>0.02</min_velocity><max_velocity>0.08</max_velocity>
        <rate>{rate}</rate><scale_rate>0.15</scale_rate>
        <color_start>0.75 0.78 0.75 0.55</color_start><color_end>0.7 0.72 0.7 0.0</color_end>
        <particle_scatter_ratio>0.25</particle_scatter_ratio>
        <material><diffuse>0.8 0.82 0.8 1</diffuse><pbr><metal><albedo_map>{TEX}/smoke.png</albedo_map></metal></pbr></material>
      </particle_emitter></link>''')


def water_surface(name, box, depth) -> str:
    """Murky water: visual only (no collision), slightly transparent, glossy."""
    xmin, ymin, xmax, ymax = box
    return static_model(name, ((xmin + xmax) / 2, (ymin + ymax) / 2, depth, 0, 0, 0),
                        f'<link name="l"><visual name="v"><transparency>0.15</transparency>{box_geom(xmax - xmin, ymax - ymin, 0.004)}'
                        f'<material><ambient>0.08 0.09 0.06 1</ambient><diffuse>0.10 0.11 0.07 1</diffuse>'
                        f'<specular>0.6 0.6 0.6 1</specular><pbr><metal><albedo_map>{TEX}/water_albedo.png</albedo_map>'
                        f'<normal_map>{TEX}/water_normal.png</normal_map><roughness>0.08</roughness><metalness>0.1</metalness>'
                        f'</metal></pbr></material></visual></link>')
