#!/usr/bin/env python3
"""Build scenes/rmuc_2027/scene.xml from the verified RMUC 2027 layout."""

from __future__ import annotations

import argparse
import math
import struct
import sys
from pathlib import Path

import numpy as np

SCENE_DIR = Path(__file__).resolve().parents[2] / "scenes" / "rmuc_2027"
MATERIAL = "normal"
SPAWN_RED = (9.70, 0.0, 0.0, math.pi)
SPAWN_BLUE = (-9.70, 0.0, 0.0, 0.0)


def load_stl(path: Path):
    data = path.read_bytes()
    faces = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * faces:
        raise RuntimeError(f"无效的二进制 STL：{path}")
    dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    records = np.frombuffer(data, dtype=dtype, count=faces, offset=84)
    return records["v"].astype(np.float64)


def fit_ground(assets_dir: Path):
    points = [load_stl(path) for path in sorted(assets_dir.glob("rmuc27_ground_*.stl"))]
    triangles = np.concatenate(points)
    e1 = triangles[:, 1] - triangles[:, 0]
    e2 = triangles[:, 2] - triangles[:, 0]
    cross = np.cross(e1, e2)
    area = 0.5 * np.linalg.norm(cross, axis=1)
    valid = area > 1e-8
    normals = cross[valid] / (2.0 * area[valid, None])
    triangles = triangles[valid]
    area = area[valid]
    centroid = triangles.mean(axis=1)
    slopes = []
    intercepts = []
    for mask in (centroid[:, 1] < -0.5, centroid[:, 1] > 0.5):
        selected = mask & (normals[:, 2] > 0.9995) & (area > 0.05)
        if selected.sum() < 20:
            raise RuntimeError("用于拟合人字地面的较大地面三角形不足")
        pts = triangles[selected].reshape(-1, 3)
        weights = np.repeat(area[selected], 3)
        design = np.column_stack([pts[:, 0], pts[:, 1], np.ones(len(pts))])
        weighted = design * np.sqrt(weights)[:, None]
        target = pts[:, 2] * np.sqrt(weights)
        coef, _, _, _ = np.linalg.lstsq(weighted, target, rcond=None)
        if abs(coef[0]) > 1e-3:
            raise RuntimeError(f"地面横向坡度不符合预期：{coef}")
        slopes.append(abs(float(coef[1])))
        intercepts.append(float(coef[2]))
        print(
            f"地面拟合：n={int(selected.sum())} slope={abs(coef[1]):.6f} "
            f"ridge_z={coef[2]:.6f} maxres={np.abs(design @ coef - pts[:, 2]).max():.5f}",
            flush=True,
        )
    slope = float(sum(slopes) / len(slopes))
    ridge_z = float(sum(intercepts) / len(intercepts))
    if not (0.02 < slope < 0.035 and -0.01 < ridge_z < 0.01):
        raise RuntimeError(f"地面拟合超出预期范围：slope={slope}，ridge_z={ridge_z}")
    return slope, ridge_z


def quaternion_from_basis(ex, ey, ez):
    m00, m10, m20 = ex
    m01, m11, m21 = ey
    m02, m12, m22 = ez
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m21 - m12) / s
        y = (m02 - m20) / s
        z = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    return (w / norm, x / norm, y / norm, z / norm)


class SceneBuilder:
    def __init__(self):
        self.geoms = []
        self.names = set()

    def add(self, name, pos, quat, size, material=MATERIAL):
        if name in self.names:
            raise RuntimeError(f"几何体名称重复：{name}")
        if not all(value > 0.0 for value in size):
            raise RuntimeError(f"{name} 的半尺寸非正：{size}")
        norm = math.sqrt(sum(value * value for value in quat))
        if norm < 1e-12:
            raise RuntimeError(f"{name} 的四元数为零")
        self.names.add(name)
        self.geoms.append(
            {
                "name": name,
                "pos": tuple(float(value) for value in pos),
                "quat": tuple(float(value / norm) for value in quat),
                "size": tuple(float(value) for value in size),
                "material": material,
            }
        )

    def add_plane_box(self, name, x0, x1, y0, y1, a, b, c, thickness):
        if not (x0 < x1 and y0 < y1 and thickness > 0.0):
            raise RuntimeError(f"平面盒边界无效：{name}")
        length = math.sqrt(a * a + b * b + 1.0)
        nz = 1.0 / length
        normal = (-a * nz, -b * nz, nz)
        ex_len = math.sqrt(1.0 + a * a)
        ex = (1.0 / ex_len, 0.0, a / ex_len)
        ey = (
            normal[1] * ex[2] - normal[2] * ex[1],
            normal[2] * ex[0] - normal[0] * ex[2],
            normal[0] * ex[1] - normal[1] * ex[0],
        )
        if abs(b) < 1e-12:
            sx = 0.5 * (x1 - x0) / nz
            sy = 0.5 * (y1 - y0)
        elif abs(a) < 1e-12:
            sx = 0.5 * (x1 - x0)
            sy = 0.5 * (y1 - y0) / nz
        else:
            sx = 0.5 * (x1 - x0) / nz
            sy = 0.5 * (y1 - y0) / nz
        xc = 0.5 * (x0 + x1)
        yc = 0.5 * (y0 + y1)
        zc = a * xc + b * yc + c
        pos = (
            xc - normal[0] * 0.5 * thickness,
            yc - normal[1] * 0.5 * thickness,
            zc - normal[2] * 0.5 * thickness,
        )
        quat = quaternion_from_basis(ex, ey, normal)
        self.add(name, pos, quat, (sx, sy, 0.5 * thickness))

    def add_flat_box(self, name, x0, x1, y0, y1, z_top, z_bottom):
        if not z_top > z_bottom:
            raise RuntimeError(f"平面盒高度无效：{name}")
        self.add_plane_box(name, x0, x1, y0, y1, 0.0, 0.0, z_top, z_top - z_bottom)

    def add_yaw_box(self, name, cx, cy, sx, sy, z_bottom, z_top, yaw):
        half_z = 0.5 * (z_top - z_bottom)
        quat = (math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw))
        self.add(name, (cx, cy, 0.5 * (z_top + z_bottom)), quat, (sx, sy, half_z))

    def add_mirror_pair(self, name, mirror_name, x0, x1, y0, y1, a, b, c, thickness):
        self.add_plane_box(name, x0, x1, y0, y1, a, b, c, thickness)
        self.add_plane_box(mirror_name, -x1, -x0, -y1, -y0, -a, -b, c, thickness)

    def add_team_pair(self, name, x0, x1, y0, y1, a, b, c, thickness):
        if not name.startswith("red_"):
            raise RuntimeError(f"队伍几何体名称必须以 red_ 开头：{name}")
        self.add_mirror_pair(name, "blue_" + name[4:], x0, x1, y0, y1, a, b, c, thickness)

    def add_flat_mirror_pair(self, name, mirror_name, x0, x1, y0, y1, z_top, z_bottom):
        self.add_flat_box(name, x0, x1, y0, y1, z_top, z_bottom)
        self.add_flat_box(mirror_name, -x1, -x0, -y1, -y0, z_top, z_bottom)


def ground_plane(slope, ridge_z, height, y_negative):
    return (0.0, slope if y_negative else -slope, ridge_z + height)


def build_scene(scene_dir: Path):
    slope, ridge_z = fit_ground(scene_dir / "assets")
    builder = SceneBuilder()

    # Ground is a two-plane gable floor: ridge at y=0, falling toward both Y edges.
    builder.add_plane_box("ground_south", -14.0, 14.0, -8.0016, 0.0, 0.0, slope, ridge_z, 0.20)
    builder.add_plane_box("ground_north", -14.0, 14.0, 0.0, 8.0016, 0.0, -slope, ridge_z, 0.20)

    # Central highland: ground-parallel +0.30 m platform, 5 cm stepped assembly pad,
    # diagonal energy mechanism tower, two outposts, and north/south access ramps.
    for name, x0, x1, y0, y1, height, y_negative in (
        ("central_platform_mid_left_south", -3.90, -2.00, -1.88, 0.0, 0.30, True),
        ("central_platform_mid_left_north", -3.90, -2.00, 0.0, 1.88, 0.30, False),
        ("central_platform_mid_right_south", 2.00, 3.90, -1.88, 0.0, 0.30, True),
        ("central_platform_mid_right_north", 2.00, 3.90, 0.0, 1.88, 0.30, False),
        ("central_pad_lower_south", -2.00, 2.00, -1.88, 0.0, 0.35, True),
        ("central_pad_lower_north", -2.00, 2.00, 0.0, 1.88, 0.35, False),
        ("central_pad_upper_south", -1.50, 1.50, -1.15, 0.0, 0.40, True),
        ("central_pad_upper_north", -1.50, 1.50, 0.0, 1.15, 0.40, False),
    ):
        a, b, c = ground_plane(slope, ridge_z, height, y_negative)
        builder.add_plane_box(name, x0, x1, y0, y1, a, b, c, 0.25)
    for name, mirror, x0, x1, y0, y1 in (
        ("central_platform_band_mid", "central_platform_band_mid_opposite", -3.50, 3.50, 1.88, 3.00),
        ("central_platform_band_high", "central_platform_band_high_opposite", -2.70, 3.00, 3.00, 4.20),
        ("central_platform_band_edge", "central_platform_band_edge_opposite", -1.90, 3.70, 4.20, 4.86),
    ):
        a, b, c = ground_plane(slope, ridge_z, 0.30, False)
        builder.add_mirror_pair(name, mirror, x0, x1, y0, y1, a, b, c, 0.25)

    for side_name, x0, x1 in (("left", -4.62, -4.12), ("right", 4.12, 4.62)):
        for half, y0, y1, y_negative in (
            ("south", -1.80, 0.0, True),
            ("north", 0.0, 1.80, False),
        ):
            a, b, c = ground_plane(slope, ridge_z, 0.20, y_negative)
            builder.add_plane_box(
                f"central_side_rim_{side_name}_{half}", x0, x1, y0, y1, a, b, c, 0.20
            )

    for side_name, x0, x1 in (("left", -4.88, -4.62), ("right", 4.62, 4.88)):
        for half, y0, y1, y_negative in (
            ("south", -0.50, 0.0, True),
            ("north", 0.0, 0.50, False),
        ):
            a, b, c = ground_plane(slope, ridge_z, 0.20, y_negative)
            builder.add_plane_box(
                f"central_side_tip_{side_name}_{half}", x0, x1, y0, y1, a, b, c, 0.20
            )

    builder.add_yaw_box(
        "central_energy_tower", 0.0, 0.0, 1.707, 0.5505, 0.20, 3.498, math.radians(45.0)
    )

    # South access ramp lowered to ground (mirror gives the north ramp).
    y_low = -5.65
    y_high = -4.86
    z_low = ridge_z + slope * y_low
    z_high = ridge_z + slope * y_high + 0.30
    ramp_b = (z_high - z_low) / (y_high - y_low)
    ramp_c = z_low - ramp_b * y_low
    builder.add_mirror_pair(
        "central_ramp_south",
        "central_ramp_north",
        -4.21,
        1.84,
        y_low,
        y_high,
        0.0,
        ramp_b,
        ramp_c,
        0.15,
    )

    for name, mirror, x0, x1, y0, y1, z_top, z_bottom in (
        ("central_outpost_base_north", "central_outpost_base_south", 2.75, 3.40, 3.46, 4.26, 0.36, -0.05),
        ("central_outpost_column_north", "central_outpost_column_south", 2.86, 3.39, 3.58, 4.19, 1.826, 0.20),
    ):
        builder.add_flat_mirror_pair(name, mirror, x0, x1, y0, y1, z_top, z_bottom)

    # Red highway (north-east quadrant): L-shaped +0.20 m platform, entry ramps, east wall.
    a, b, c = ground_plane(slope, ridge_z, 0.20, False)
    for name, x0, x1, y0, y1 in (
        ("red_highway_platform_main", 1.62, 10.33, 5.40, 7.49),
        ("red_highway_platform_west", 0.62, 1.62, 5.50, 6.36),
        ("red_highway_platform_east_upper", 7.62, 10.33, 4.60, 5.40),
        ("red_highway_platform_east_lower", 8.12, 10.33, 3.62, 4.60),
    ):
        builder.add_team_pair(name, x0, x1, y0, y1, a, b, c, 0.25)
    builder.add_team_pair(
        "red_highway_entry_ramp", -0.292, 0.699, 5.555, 6.36,
        0.20176, -0.02624, 0.05879, 0.12,
    )
    ramp_a = 0.155
    ramp_b2 = -slope
    ramp_c2 = ridge_z - ramp_a * 6.9
    builder.add_team_pair(
        "red_highway_inner_ramp_south", 6.90, 8.12, 3.64, 4.60,
        ramp_a, ramp_b2, ramp_c2, 0.10,
    )
    builder.add_team_pair(
        "red_highway_inner_ramp_north", 6.90, 7.62, 4.60, 5.26,
        ramp_a, ramp_b2, ramp_c2, 0.10,
    )
    builder.add_team_pair(
        "red_highway_east_wall_lower", 10.33, 10.50, 3.56, 6.00,
        0.0, 0.1135, 0.239, 1.00,
    )
    builder.add_team_pair(
        "red_highway_east_wall_upper", 10.33, 10.50, 6.00, 7.52,
        0.0, 0.0, 0.92, 1.20,
    )

    # Red tower/launch highland (south-east quadrant): +0.20 trapezoid, +0.40/+0.60/+0.80
    # tiers, north access ramp, and the launch tower.
    a, b, c = ground_plane(slope, ridge_z, 0.20, True)
    for name, x0, x1, y0, y1 in (
        ("red_tower_plateau_upper", 6.20, 10.90, -3.65, -3.368),
        ("red_tower_plateau_mid_upper", 5.65, 10.90, -4.40, -3.65),
        ("red_tower_plateau_mid_lower", 5.00, 10.90, -5.50, -4.40),
        ("red_tower_plateau_lower", 4.40, 10.90, -6.20, -5.50),
        ("red_tower_plateau_bottom_diag", 4.00, 10.90, -6.38, -6.20),
        ("red_tower_plateau_bottom", 0.40, 10.90, -7.15, -6.38),
        ("red_tower_plateau_bottom_rim", 0.90, 10.90, -7.45, -7.15),
        ("red_tower_plateau_left_strip", -1.40, -0.40, -7.45, -6.40),
    ):
        builder.add_team_pair(name, x0, x1, y0, y1, a, b, c, 0.25)
    builder.add_team_pair(
        "red_tower_north_ramp", 6.069, 10.90, -3.368, -2.892,
        0.0, -0.39391, -1.21587, 0.15,
    )
    for name, x0, x1, y0, y1, height in (
        ("red_tower_tier_040", 10.90, 11.20, -7.40, -2.90, 0.40),
        ("red_tower_tier_060", 11.20, 11.60, -5.60, -3.25, 0.60),
        ("red_tower_tier_080", 11.60, 13.65, -5.90, -3.40, 0.80),
        ("red_tower_outer_apron", 11.20, 14.00, -3.40, -2.70, 0.40),
        ("red_tower_launch_apron", 11.95, 12.55, -7.40, -6.35, 0.20),
        ("red_tower_center_bridge", -0.40, 0.40, -7.10, -6.40, 0.45),
    ):
        a, b, c = ground_plane(slope, ridge_z, height, True)
        builder.add_team_pair(name, x0, x1, y0, y1, a, b, c, 0.30)
    builder.add_team_pair(
        "red_tower_tier_east_wall", 13.65, 14.00, -5.90, -3.40,
        0.0, 0.0, 1.008, 1.208,
    )
    builder.add_team_pair(
        "red_tower_launch", 12.50, 13.85, -7.30, -6.10,
        0.0, 0.0, 2.588, 2.788,
    )

    # Red resource zone (north-east corner): +0.20 m strip platform, ring frame, back wall.
    a, b, c = ground_plane(slope, ridge_z, 0.20, False)
    builder.add_team_pair("red_resource_platform", 13.10, 14.00, 5.14, 7.49, a, b, c, 0.25)
    builder.add_team_pair("red_resource_ring", 13.14, 13.90, 6.25, 6.88, 0.0, 0.0, 1.008, 1.208)
    builder.add_team_pair("red_resource_back_wall", 13.98, 14.00, 5.14, 7.49, 0.0, 0.0, 1.008, 1.208)

    # Red base (east end): octagonal plate approximated by a box, then two tower tiers.
    for name, x0, x1, y0, y1 in (
        ("red_base_plate_west", 10.79, 11.68, -0.35, 0.35),
        ("red_base_plate_east", 11.68, 12.29, -0.51, 0.51),
        ("red_base_plate_north", 11.05, 11.68, 0.35, 0.78),
        ("red_base_plate_south", 11.05, 11.68, -0.78, -0.35),
    ):
        builder.add_team_pair(name, x0, x1, y0, y1, 0.0, 0.0, 0.20, 0.35)
    builder.add_team_pair("red_base_lower", 11.20, 12.10, -0.48, 0.48, 0.0, 0.0, 0.60, 0.70)
    builder.add_team_pair("red_base_tower", 11.35, 11.95, -0.47, 0.47, 0.0, 0.0, 1.381, 1.481)

    # Red fort (east center): three stacked low steps approximating the 20 degree frustum.
    for name, x0, x1, y0, y1, z_top in (
        ("red_fort_base", 6.38, 8.48, -0.98, 0.98, 0.03),
        ("red_fort_mid", 6.58, 8.28, -0.78, 0.78, 0.07),
        ("red_fort_top", 6.78, 8.08, -0.57, 0.57, 0.15),
    ):
        builder.add_team_pair(name, x0, x1, y0, y1, 0.0, 0.0, z_top, z_top + 0.10)

    # Safety checks before writing.
    for geom in builder.geoms:
        pos = geom["pos"]
        size = geom["size"]
        if not (-15.0 < pos[0] < 15.0 and -9.0 < pos[1] < 9.0):
            raise RuntimeError(f"几何体超出场地包络：{geom['name']} {pos}")
        if size[0] > 15.0 or size[1] > 9.0:
            raise RuntimeError(f"几何体尺寸过大：{geom['name']} {size}")

    lines = [
        '<?xml version="1.0"?>',
        '<scene version="1" name="rmuc_2027">',
        "    <!-- Generated by tools/rmuc_2027/build_scene.py from RMUC2027_V1.0.0.stp geometry. -->",
        "    <!-- All coordinates are MuJoCo world metres: +X red, +Y left, +Z up; floor ridge z=-0.000999. -->",
        "    <!-- Collision uses box geoms only, matching the current world_model parser; no plane. -->",
        "    <!-- Friction values are temporary illustrative targets, not measured (same convention as test). -->",
        "    <materials>",
        '        <material name="normal" rgba="0.42 0.45 0.49 1.0" friction="1.0" condim="3"/>',
        "    </materials>",
        "    <!-- Tentative red-side spawn, not an official rule marker. Blue alternative:",
        f"         x={SPAWN_BLUE[0]} y={SPAWN_BLUE[1]} z={SPAWN_BLUE[2]} yaw={SPAWN_BLUE[3]}. -->",
        f'    <spawn x="{SPAWN_RED[0]:.2f}" y="{SPAWN_RED[1]:.2f}" z="{SPAWN_RED[2]:.2f}" yaw="{SPAWN_RED[3]:.9f}"/>',
        "    <geoms>",
    ]
    for geom in builder.geoms:
        pos = " ".join(f"{value:.6f}" for value in geom["pos"])
        quat = " ".join(f"{value:.9f}" for value in geom["quat"])
        size = " ".join(f"{value:.6f}" for value in geom["size"])
        lines.append(
            f'        <geom name="{geom["name"]}" type="box" pos="{pos}" quat="{quat}" '
            f'size="{size}" material="{geom["material"]}"/>'
        )
    lines.extend(["    </geoms>", "</scene>", ""])
    output = scene_dir / "scene.xml"
    output.write_text("\n".join(lines), encoding="utf-8")

    import xml.etree.ElementTree as ET

    root = ET.parse(output).getroot()
    written = root.findall("geoms/geom")
    if len(written) != len(builder.geoms):
        raise RuntimeError("scene.xml 几何体数量不匹配")
    print(
        f"已写入 {output}：geoms={len(builder.geoms)} boxes，slope={slope:.6f}，"
        f"ridge_z={ridge_z:.6f}，spawn_red={SPAWN_RED}",
        flush=True,
    )
    return builder.geoms


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene-dir", default=str(SCENE_DIR))
    args = parser.parse_args()
    build_scene(Path(args.scene_dir))


if __name__ == "__main__":
    main()
