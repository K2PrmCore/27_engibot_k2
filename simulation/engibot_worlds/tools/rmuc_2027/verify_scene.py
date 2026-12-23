#!/usr/bin/env python3
"""Static verification for the RMUC 2027 visual assets and collision scene."""

from __future__ import annotations

import argparse
import math
import struct
import sys
import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np

SCENE_DIR = Path(__file__).resolve().parents[2] / "scenes" / "rmuc_2027"
ROBOT_RADIUS = 0.406
STL_FACE_LIMIT = 200000


def parse_numbers(text, count, context):
    if text is None:
        raise ValueError(f"{context}：缺少值")
    values = [float(token) for token in text.split()]
    if len(values) != count or not all(math.isfinite(value) for value in values):
        raise ValueError(f"{context}：期望 {count} 个有限数，实际为 {text!r}")
    return values


def quat_matrix(quat):
    w, x, y, z = quat
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def load_stl(path: Path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError(f"二进制 STL 大小无效：{path}")
    if count <= 0 or count >= STL_FACE_LIMIT:
        raise ValueError(f"STL 面数超出范围：{path}：{count}")
    dtype = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    records = np.frombuffer(data, dtype=dtype, count=count, offset=84)
    return count, records["v"].astype(np.float32)


class Geom:
    def __init__(self, name, pos, quat, size, material):
        self.name = name
        self.pos = np.array(pos, dtype=np.float64)
        self.quat = tuple(value / math.sqrt(sum(v * v for v in quat)) for value in quat)
        self.size = np.array(size, dtype=np.float64)
        self.material = material
        self.rot = quat_matrix(self.quat)
        self.top_center = self.pos + self.rot[:, 2] * self.size[2]
        self.top_normal = self.rot[:, 2]
        corners = []
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    corners.append(self.pos + self.rot @ (self.size * np.array([sx, sy, sz])))
        self.corners = np.array(corners)

    def top_z_at(self, x, y):
        n = self.top_normal
        if abs(n[2]) < 1e-8:
            return np.full_like(x, np.nan, dtype=np.float64)
        z = self.top_center[2] - (n[0] * (x - self.top_center[0]) + n[1] * (y - self.top_center[1])) / n[2]
        local = np.stack([x - self.pos[0], y - self.pos[1], z - self.pos[2]], axis=-1) @ self.rot
        inside = (np.abs(local[..., 0]) <= self.size[0] + 1e-7) & (
            np.abs(local[..., 1]) <= self.size[1] + 1e-7
        )
        return np.where(inside, z, np.nan)


def load_visual(scene_dir: Path, errors):
    visual_path = scene_dir / "visual.xml"
    root = ET.parse(visual_path).getroot()
    if root.tag != "visual" or root.get("version") != "1" or root.get("name") != "rmuc_2027":
        errors.append("visual.xml 的 root/version/name 不匹配")
    materials = {}
    for item in root.findall("materials/material"):
        name = item.get("name")
        rgba = tuple(parse_numbers(item.get("rgba"), 4, f"visual material {name}"))
        if name in materials or not all(0.0 <= value <= 1.0 for value in rgba):
            errors.append(f"视觉材质无效：{name}")
        materials[name] = rgba
    meshes = root.findall("meshes/mesh")
    names = set()
    referenced = set()
    total_faces = 0
    total_bytes = 0
    triangles = []
    components = {}
    for mesh in meshes:
        name = mesh.get("name")
        relative = mesh.get("file")
        if not name or name in names or not relative or relative.startswith("/") or ".." in relative:
            errors.append(f"网格条目 name/file 无效：{name} / {relative}")
            continue
        names.add(name)
        path = scene_dir / relative
        referenced.add(relative)
        if not path.is_file():
            errors.append(f"缺少视觉网格文件：{relative}")
            continue
        relative_rgba = tuple(parse_numbers(mesh.get("rgba"), 4, f"mesh {name} rgba"))
        material = mesh.get("material")
        if material not in materials or any(abs(a - b) > 1e-6 for a, b in zip(relative_rgba, materials[material])):
            errors.append(f"网格 {name} 的 material/rgba 不匹配")
        if mesh.get("pos") != "0 0 0" or mesh.get("quat") != "1 0 0 0":
            errors.append(f"网格 {name} 必须已经烘焙为单位位姿")
        try:
            faces, vertices = load_stl(path)
        except Exception as exc:
            errors.append(f"网格 {name}：{exc}")
            continue
        if faces != int(mesh.get("faces", "-1")):
            errors.append(f"网格 {name} 面数不匹配")
        total_faces += faces
        total_bytes += path.stat().st_size
        triangles.append(vertices)
        component = mesh.get("component", "unknown")
        bbox = components.get(component)
        flat = vertices.reshape(-1, 3)
        mn = flat.min(axis=0)
        mx = flat.max(axis=0)
        if bbox is None:
            components[component] = [mn, mx]
        else:
            bbox[0] = np.minimum(bbox[0], mn)
            bbox[1] = np.maximum(bbox[1], mx)
    on_disk = {f"assets/{path.name}" for path in (scene_dir / "assets").glob("rmuc27_*.stl")}
    if referenced != on_disk:
        errors.append(
            f"visual.xml 资源集合不匹配：missing_refs={sorted(on_disk - referenced)[:3]} "
            f"unreferenced={sorted(referenced - on_disk)[:3]}"
        )
    if not triangles:
        errors.append("未加载到任何视觉 STL 三角形")
        return None
    vertices = np.concatenate(triangles, axis=0)
    print(
        f"[visual] 网格数={len(meshes)} 面数={total_faces} bytes={total_bytes} "
        f"MiB={total_bytes / 1048576:.2f} 材质数={len(materials)}",
        flush=True,
    )
    return vertices, components, total_faces, total_bytes


def load_scene(scene_dir: Path, errors):
    root = ET.parse(scene_dir / "scene.xml").getroot()
    if root.tag != "scene" or root.get("version") != "1" or root.get("name") != "rmuc_2027":
        errors.append("scene.xml 的 root/version/name 不匹配")
    materials = {}
    for item in root.findall("materials/material"):
        name = item.get("name")
        rgba = parse_numbers(item.get("rgba"), 4, f"material {name}")
        friction = float(item.get("friction", "0"))
        condim = int(item.get("condim", "0"))
        if name in materials or not all(0.0 <= v <= 1.0 for v in rgba):
            errors.append(f"场景材质无效：{name}")
        if not (friction > 0.0 and condim in (1, 3, 4, 6)):
            errors.append(f"材质 {name} 的 friction/condim 无效")
        materials[name] = (rgba, friction, condim)
    spawn_elem = root.find("spawn")
    if spawn_elem is None:
        errors.append("scene.xml 缺少 spawn")
        spawn = None
    else:
        spawn = tuple(
            float(spawn_elem.get(key, "nan")) for key in ("x", "y", "z", "yaw")
        )
        if not all(math.isfinite(value) for value in spawn):
            errors.append("scene.xml 的 spawn 含非有限值")
    geoms = []
    names = set()
    for item in root.findall("geoms/geom"):
        name = item.get("name")
        if not name or name in names:
            errors.append(f"几何体名称无效或重复：{name}")
            continue
        names.add(name)
        geom_type = item.get("type", "box")
        if geom_type != "box":
            errors.append(f"几何体 {name}：期望 box，实际为 {geom_type}")
            continue
        pos = parse_numbers(item.get("pos", "0 0 0"), 3, f"{name}/pos")
        quat = parse_numbers(item.get("quat", "1 0 0 0"), 4, f"{name}/quat")
        size = parse_numbers(item.get("size"), 3, f"{name}/size")
        if not all(value > 0.0 for value in size):
            errors.append(f"几何体 {name}：尺寸非正")
        material = item.get("material")
        if material not in materials:
            errors.append(f"几何体 {name}：未知材质 {material}")
        geoms.append(Geom(name, pos, quat, size, material))
    print(
        f"[scene] 几何体数={len(geoms)} 材质={list(materials)} spawn={spawn}",
        flush=True,
    )
    return geoms, spawn, materials


def visual_top_at(vertices, x, y, upward_mask=None):
    if upward_mask is None:
        e1 = vertices[:, 1] - vertices[:, 0]
        e2 = vertices[:, 2] - vertices[:, 0]
        cross = np.cross(e1.astype(np.float64), e2.astype(np.float64))
        length = np.linalg.norm(cross, axis=1)
        upward_mask = (length > 1e-12) & (cross[:, 2] > 0.15 * length)
    v = vertices[upward_mask].astype(np.float64)
    ax, ay = v[:, 0, 0], v[:, 0, 1]
    bx, by = v[:, 1, 0], v[:, 1, 1]
    cx, cy = v[:, 2, 0], v[:, 2, 1]
    d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
    mask = (
        (np.abs(d) > 1e-10)
        & (x >= np.minimum(np.minimum(ax, bx), cx) - 1e-6)
        & (x <= np.maximum(np.maximum(ax, bx), cx) + 1e-6)
        & (y >= np.minimum(np.minimum(ay, by), cy) - 1e-6)
        & (y <= np.maximum(np.maximum(ay, by), cy) + 1e-6)
    )
    best = -math.inf
    for i in np.where(mask)[0]:
        w0 = ((by[i] - cy[i]) * (x - cx[i]) + (cx[i] - bx[i]) * (y - cy[i])) / d[i]
        w1 = ((cy[i] - ay[i]) * (x - cx[i]) + (ax[i] - cx[i]) * (y - cy[i])) / d[i]
        w2 = 1.0 - w0 - w1
        if w0 >= -1e-5 and w1 >= -1e-5 and w2 >= -1e-5:
            z = w0 * v[i, 0, 2] + w1 * v[i, 1, 2] + w2 * v[i, 2, 2]
            best = max(best, z)
    return best, upward_mask


def collision_top_at(geoms, x, y):
    best = -math.inf
    for geom in geoms:
        value = float(geom.top_z_at(np.array(x), np.array(y)))
        if math.isfinite(value) and value > best:
            best = value
    return best


def fit_ground(vertices):
    e1 = vertices[:, 1].astype(np.float64) - vertices[:, 0].astype(np.float64)
    e2 = vertices[:, 2].astype(np.float64) - vertices[:, 0].astype(np.float64)
    cross = np.cross(e1, e2)
    area = 0.5 * np.linalg.norm(cross, axis=1)
    valid = area > 1e-8
    normals = cross[valid] / (2.0 * area[valid, None])
    triangles = vertices[valid].astype(np.float64)
    area = area[valid]
    centroid = triangles.mean(axis=1)
    slopes = []
    intercepts = []
    for mask in (centroid[:, 1] < -0.5, centroid[:, 1] > 0.5):
        selected = mask & (normals[:, 2] > 0.9995) & (area > 0.05)
        pts = triangles[selected].reshape(-1, 3)
        weights = np.repeat(area[selected], 3)
        design = np.column_stack([pts[:, 0], pts[:, 1], np.ones(len(pts))])
        coef, _, _, _ = np.linalg.lstsq(
            design * np.sqrt(weights)[:, None], pts[:, 2] * np.sqrt(weights), rcond=None
        )
        slopes.append(abs(float(coef[1])))
        intercepts.append(float(coef[2]))
    return sum(slopes) / len(slopes), sum(intercepts) / len(intercepts)


def ground_height(y, slope, ridge_z):
    return ridge_z - slope * np.abs(y)


def rasterize_top(vertices, x0, x1, y0, y1, res):
    e1 = vertices[:, 1].astype(np.float64) - vertices[:, 0].astype(np.float64)
    e2 = vertices[:, 2].astype(np.float64) - vertices[:, 0].astype(np.float64)
    cross = np.cross(e1, e2)
    length = np.linalg.norm(cross, axis=1)
    up = (length > 1e-12) & (cross[:, 2] > 0.15 * length)
    v = vertices[up].astype(np.float64)
    xs = np.arange(x0 + res / 2, x1, res, dtype=np.float64)
    ys = np.arange(y0 + res / 2, y1, res, dtype=np.float64)
    nx, ny = len(xs), len(ys)
    top = np.full((ny, nx), np.nan, dtype=np.float64)
    ax, ay = v[:, 0, 0], v[:, 0, 1]
    bx, by = v[:, 1, 0], v[:, 1, 1]
    cx, cy = v[:, 2, 0], v[:, 2, 1]
    az, bz, cz = v[:, 0, 2], v[:, 1, 2], v[:, 2, 2]
    d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
    ok = np.abs(d) > 1e-9
    ax, ay, az, bx, by, bz, cx, cy, cz, d = [
        array[ok] for array in (ax, ay, az, bx, by, bz, cx, cy, cz, d)
    ]
    xmin = np.minimum(np.minimum(ax, bx), cx)
    xmax = np.maximum(np.maximum(ax, bx), cx)
    ymin = np.minimum(np.minimum(ay, by), cy)
    ymax = np.maximum(np.maximum(ay, by), cy)
    ix0 = np.clip(np.floor((xmin - x0) / res).astype(int), 0, nx - 1)
    ix1 = np.clip(np.floor((xmax - x0) / res).astype(int), 0, nx - 1)
    iy0 = np.clip(np.floor((ymin - y0) / res).astype(int), 0, ny - 1)
    iy1 = np.clip(np.floor((ymax - y0) / res).astype(int), 0, ny - 1)
    for i in range(len(ax)):
        for iy in range(iy0[i], iy1[i] + 1):
            py = ys[iy]
            for ix in range(ix0[i], ix1[i] + 1):
                px = xs[ix]
                w0 = ((by[i] - cy[i]) * (px - cx[i]) + (cx[i] - bx[i]) * (py - cy[i])) / d[i]
                w1 = ((cy[i] - ay[i]) * (px - cx[i]) + (ax[i] - cx[i]) * (py - cy[i])) / d[i]
                w2 = 1.0 - w0 - w1
                if w0 >= -1e-5 and w1 >= -1e-5 and w2 >= -1e-5:
                    z = w0 * az[i] + w1 * bz[i] + w2 * cz[i]
                    if math.isnan(top[iy, ix]) or z > top[iy, ix]:
                        top[iy, ix] = z
    return xs, ys, top


def collision_top_grid(geoms, xs, ys):
    xx, yy = np.meshgrid(xs, ys)
    top = np.full_like(xx, np.nan, dtype=np.float64)
    for geom in geoms:
        z = geom.top_z_at(xx, yy)
        valid = ~np.isnan(z)
        better = valid & (np.isnan(top) | (z > top))
        top[better] = z[better]
    return top


def largest_component(mask, res):
    ny, nx = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    best = 0
    for iy in range(ny):
        for ix in range(nx):
            if not mask[iy, ix] or seen[iy, ix]:
                continue
            queue = deque([(iy, ix)])
            seen[iy, ix] = True
            count = 0
            while queue:
                cy, cx = queue.popleft()
                count += 1
                for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    y2, x2 = cy + dy, cx + dx
                    if 0 <= y2 < ny and 0 <= x2 < nx and mask[y2, x2] and not seen[y2, x2]:
                        seen[y2, x2] = True
                        queue.append((y2, x2))
            best = max(best, count)
    return best * res * res


def project_overlap(geom_a, geom_b):
    poly_a = geom_a.corners[[4, 5, 6, 7]][:, :2]
    poly_b = geom_b.corners[[4, 5, 6, 7]][:, :2]
    ax0, ay0 = poly_a.min(axis=0)
    ax1, ay1 = poly_a.max(axis=0)
    bx0, by0 = poly_b.min(axis=0)
    bx1, by1 = poly_b.max(axis=0)
    overlap_x = min(ax1, bx1) - max(ax0, bx0)
    overlap_y = min(ay1, by1) - max(ay0, by0)
    return max(0.0, overlap_x) * max(0.0, overlap_y)


def check_duplicate_planes(geoms, errors):
    duplicates = []
    for i in range(len(geoms)):
        for j in range(i + 1, len(geoms)):
            a, b = geoms[i], geoms[j]
            dot = abs(float(np.dot(a.top_normal, b.top_normal)))
            if dot < 0.9999:
                continue
            offset_a = float(np.dot(a.top_normal, a.top_center))
            offset_b = float(np.dot(b.top_normal, b.top_center))
            if abs(offset_a - offset_b) > 0.005:
                continue
            area = project_overlap(a, b)
            if area > 0.02:
                duplicates.append((a.name, b.name, round(area, 3)))
    if duplicates:
        errors.append(f"存在重复共面重叠的顶面：{duplicates[:5]}")
    print(f"[planes] 共面重叠对数={len(duplicates)}", flush=True)


def check_mesh_compile_risks(scene_dir, errors):
    """Static equivalent of the checks mjCMesh::Process runs for shell-inertia meshes."""
    root = ET.parse(scene_dir / "visual.xml").getroot()
    meshes = root.findall("meshes/mesh")
    min_faces = 10**9
    max_faces = 0
    min_verts = 10**9
    min_area = float("inf")
    max_area = 0.0
    degenerate_tris = 0
    degenerate_chunks = 0
    open_chunks = 0
    nonmanifold_chunks = 0
    failures = 0
    for mesh in meshes:
        name = mesh.get("name")
        path = scene_dir / mesh.get("file")
        context = f"{scene_dir / 'visual.xml'}/meshes/{name}"
        try:
            count, vertices = load_stl(path)
        except Exception as exc:
            errors.append(f"{context}: {exc}")
            failures += 1
            continue
        declared = int(mesh.get("faces", "-1"))
        raw = vertices.astype(np.float32).reshape(-1, 3)
        tri = vertices.astype(np.float64)
        problems = []
        if count != declared:
            problems.append(f"faces 属性 {declared} 与文件头 {count} 不一致")
        if not np.isfinite(raw).all():
            problems.append("顶点为非有限值")
        if np.abs(raw).max() > 2.0**30:
            problems.append("顶点超出 2^30 STL 边界")
        unique_vertices = np.unique(raw, axis=0, return_inverse=True)
        inv = unique_vertices[1].reshape(-1, 3)
        nverts = len(unique_vertices[0])
        if nverts < 4:
            problems.append(f"仅有 {nverts} 个唯一顶点（MuJoCo 要求 >= 4）")
        e1 = tri[:, 1] - tri[:, 0]
        e2 = tri[:, 2] - tri[:, 0]
        cross = np.cross(e1, e2)
        area = 0.5 * np.linalg.norm(cross, axis=1)
        total_area = float(area.sum())
        if not (total_area > 1e-15):
            problems.append(f"表面积过小（{total_area:.6g}）")
        degenerate = int((area <= 1e-14).sum())
        if degenerate:
            degenerate_chunks += 1
        degenerate_tris += degenerate
        # Edge manifoldness only reports open/thin-shell risk; shell inertia supports it.
        faces = inv.astype(np.int64)
        edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]], axis=0)
        edges.sort(axis=1)
        keys = edges[:, 0] * max(nverts, 1) + edges[:, 1]
        _, counts = np.unique(keys, return_counts=True)
        boundary = int((counts == 1).sum())
        nonmanifold = int((counts > 2).sum())
        if boundary:
            open_chunks += 1
        if nonmanifold:
            nonmanifold_chunks += 1
        if nverts >= 4 and total_area > 1e-15:
            centers = tri.mean(axis=1)
            facecen = (centers * area[:, None]).sum(axis=0) / total_area
            com = ((centers * 0.75 + facecen * 0.25) * area[:, None]).sum(axis=0) / total_area
            centered = tri - com
            d, e, f = centered[:, 0], centered[:, 1], centered[:, 2]
            pairs = ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))
            p = np.zeros(6)
            for j, (u, v) in enumerate(pairs):
                p[j] = np.sum(area / 12.0 * (
                    2.0 * (d[:, u] * d[:, v] + e[:, u] * e[:, v] + f[:, u] * f[:, v]) +
                    d[:, u] * e[:, v] + d[:, v] * e[:, u] +
                    d[:, u] * f[:, v] + d[:, v] * f[:, u] +
                    e[:, u] * f[:, v] + e[:, v] * f[:, u]))
            inertia = np.array([
                [p[1] + p[2], -p[3], -p[4]],
                [-p[3], p[0] + p[2], -p[5]],
                [-p[4], -p[5], p[0] + p[1]],
            ])
            eig = np.linalg.eigvalsh(inertia)
            # MuJoCo 4.1.0 mjCMesh::Process checks: eigval[2] <= 0 and A+B>=C
            # with inequality_atol=1e-9 and inequality_rtol=1e-6.
            if eig[2] <= 0.0:
                problems.append(f"壳惯性特征值非正：{eig}")
            if (eig[0] + eig[1] < eig[2] * (1.0 - 1e-6) - 1e-9 or
                    eig[0] + eig[2] < eig[1] * (1.0 - 1e-6) - 1e-9 or
                    eig[1] + eig[2] < eig[0] * (1.0 - 1e-6) - 1e-9):
                problems.append(f"壳惯性不满足 A+B>=C：{eig}")
        if problems:
            failures += 1
            errors.append(f"{context}: " + "; ".join(problems))
        min_faces = min(min_faces, count)
        max_faces = max(max_faces, count)
        min_verts = min(min_verts, nverts)
        min_area = min(min_area, total_area)
        max_area = max(max_area, total_area)
    print(
        f"[mesh-compile] 网格数={len(meshes)} 失败数={failures} min_faces={min_faces} "
        f"max_faces={max_faces} min_verts={min_verts} min_area={min_area:.6g} "
        f"max_area={max_area:.3f} degenerate_tris={degenerate_tris} "
        f"degenerate_chunks={degenerate_chunks} open_chunks={open_chunks} "
        f"nonmanifold_chunks={nonmanifold_chunks} 壳惯性已检查",
        flush=True,
    )


def ground_evidence(ground_vertices, slope, ridge_z):
    """Report top-surface and underside evidence separately."""
    tri = ground_vertices.astype(np.float64)
    e1 = tri[:, 1] - tri[:, 0]
    e2 = tri[:, 2] - tri[:, 0]
    cross = np.cross(e1, e2)
    area = 0.5 * np.linalg.norm(cross, axis=1)
    valid = area > 1e-8
    normals = cross[valid] / (2.0 * area[valid, None])
    tri = tri[valid]
    area = area[valid]
    up = area[(normals[:, 2] > 0.9995)].sum()
    back_mask = normals[:, 2] < -0.9995
    back_area = area[back_mask].sum()
    back_z = float(np.average(tri[back_mask].mean(axis=1)[:, 2], weights=area[back_mask]))
    print(
        f"[ground-evidence] 顶面脊高={ridge_z:.6f} "
        f"顶端 y+ 端={ground_height(8.0016, slope, ridge_z):.6f} "
        f"顶端 y- 端={ground_height(-8.0016, slope, ridge_z):.6f} "
        f"顶面面积={up:.2f}m2 背面高度={back_z:.6f} 背面面积={back_area:.2f}m2",
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene-dir", default=str(SCENE_DIR))
    args = parser.parse_args()
    scene_dir = Path(args.scene_dir)
    errors = []

    visual = load_visual(scene_dir, errors)
    geoms, spawn, materials = load_scene(scene_dir, errors)
    if visual is None:
        print("失败")
        for error in errors:
            print(" -", error)
        return 1
    vertices, components, total_faces, total_bytes = visual

    # 1. Visual envelope and ground fit.
    flat = vertices.reshape(-1, 3)
    vmin, vmax = flat.min(axis=0), flat.max(axis=0)
    print(f"[envelope] 视觉包围盒=({vmin.round(3)})..({vmax.round(3)})", flush=True)
    if not (
        abs(vmin[0] + 14.0) < 0.03
        and abs(vmax[0] - 14.0) < 0.03
        and abs(vmin[1] + 8.002) < 0.03
        and abs(vmax[1] - 8.002) < 0.03
        and abs(vmin[2] + 0.301) < 0.02
        and abs(vmax[2] - 3.498) < 0.03
    ):
        errors.append("视觉包络超出预期的 RMUC 2027 边界")

    ground_vertices = np.concatenate(
        [load_stl(path)[1] for path in sorted((scene_dir / "assets").glob("rmuc27_ground_*.stl"))]
    )
    slope, ridge_z = fit_ground(ground_vertices)
    print(f"[ground] 拟合 slope={slope:.6f} ridge_z={ridge_z:.6f}", flush=True)
    ground_evidence(ground_vertices, slope, ridge_z)
    check_mesh_compile_risks(scene_dir, errors)

    # 2. Scene ground plane match and complete finite coverage.
    ground_geoms = [g for g in geoms if g.name.startswith("ground_")]
    if len(ground_geoms) != 2:
        errors.append(f"应恰好有两个地面盒，实际找到 {len(ground_geoms)} 个")
    xs = np.arange(-14.0 + 0.25, 14.0, 0.5, dtype=np.float64)
    ys = np.arange(-8.0 + 0.25, 8.0, 0.5, dtype=np.float64)
    for geom in ground_geoms:
        for x in (-13.0, -5.0, 0.0, 5.0, 13.0):
            for y in (0.25, 2.0, 5.0, 7.5):
                if float(geom.top_z_at(np.array(x), np.array(y))) < -900:
                    continue
                value = float(geom.top_z_at(np.array(x), np.array(y)))
                expected = ground_height(y, slope, ridge_z)
                if abs(value - expected) > 0.003:
                    errors.append(f"{geom.name} 在 ({x},{y}) 的顶面误差：{value - expected:.4f}")
    if any(g.name not in ("ground_south", "ground_north") and g.name.startswith("ground") for g in geoms):
        errors.append("存在意外的额外地面几何体")
    if any("plane" in g.name for g in geoms):
        errors.append("场景不得包含 plane 几何体")

    # 3. Visual vs collision top-surface grid (0.5 m).
    xs, ys, top_vis = rasterize_top(vertices, -14.0, 14.0, -8.0, 8.0, 0.5)
    top_col = collision_top_grid(geoms, xs, ys)
    yy = ys[:, None]
    ground_grid = ground_height(yy, slope, ridge_z)
    rel_vis = top_vis - ground_grid
    rel_col = top_col - ground_grid
    missing_cells = int(np.isnan(top_col).sum())
    if missing_cells:
        errors.append(f"碰撞顶面网格有 {missing_cells} 个未覆盖单元")
    inside = ~np.isnan(rel_vis) & ~np.isnan(rel_col)
    visual_ground = inside & (rel_vis < 0.06)
    coll_ground = inside & (rel_col < 0.08)
    false_elevated = visual_ground & (rel_col > 0.10)
    missing_elevated = inside & (rel_vis > 0.12) & (rel_col < 0.05)
    false_area = float(false_elevated.sum()) * 0.25
    missing_area = float(missing_elevated.sum()) * 0.25
    vis_largest = largest_component(visual_ground, 0.5)
    col_largest = largest_component(coll_ground, 0.5)
    print(
        f"[terrain] 视觉地面={float(visual_ground.sum()) * 0.25:.2f}m2 "
        f"碰撞地面={float(coll_ground.sum()) * 0.25:.2f}m2 "
        f"虚假抬升={false_area:.2f}m2 漏检抬升={missing_area:.2f}m2",
        flush=True,
    )
    print(
        f"[passages] 视觉最大连通地面={vis_largest:.2f}m2 "
        f"碰撞={col_largest:.2f}m2",
        flush=True,
    )
    if false_area > 2.0:
        errors.append(f"碰撞在 {false_area:.2f} m2 的视觉地面上虚构了抬升障碍")
    if missing_area > 9.0:
        errors.append(f"碰撞漏掉了 {missing_area:.2f} m2 的视觉抬升地形")
    if col_largest < 0.85 * vis_largest:
        errors.append(
            f"碰撞地面连通面积下降：{col_largest:.2f} 对比 {vis_largest:.2f} m2"
        )

    # 4. Feature height comparison (collision vs actual STL top).
    e1 = vertices[:, 1] - vertices[:, 0]
    e2 = vertices[:, 2] - vertices[:, 0]
    cross_all = np.cross(e1.astype(np.float64), e2.astype(np.float64))
    length_all = np.linalg.norm(cross_all, axis=1)
    upward = (length_all > 1e-12) & (cross_all[:, 2] > 0.15 * length_all)
    features = [
        ("ground_south", 5.25, 0.25, 0.004),
        ("ground_north", 5.25, 6.25, 0.004),
        ("ground_west", -5.25, 0.25, 0.004),
        ("central_platform", 3.25, 0.25, 0.03),
        ("central_platform_north", 0.25, 3.25, 0.03),
        ("central_platform_south", 0.25, -3.25, 0.03),
        ("central_platform_edge", 0.25, 4.25, 0.05),
        ("central_pad", 1.25, 0.25, 0.05),
        ("central_outpost", 3.2, 3.9, 0.12),
        ("central_north_ramp", 2.25, 5.25, 0.12),
        ("highway_platform", 5.25, 6.25, 0.03),
        ("highway_east", 9.25, 5.25, 0.03),
        ("highway_entry_ramp", 0.25, 5.75, 0.07),
        ("highway_inner_ramp", 7.25, 4.25, 0.10),
        ("highway_east_wall", 10.40, 6.25, 0.10),
        ("resource_platform", 13.25, 5.75, 0.05),
        ("resource_ring", 13.50, 6.50, 0.15),
        ("resource_platform_front", 13.25, 5.25, 0.08),
        ("tower_plateau", 7.25, -5.25, 0.04),
        ("tower_plateau_bottom", 9.25, -6.75, 0.04),
        ("tower_plateau_strip", -0.75, -6.75, 0.05),
        ("tower_north_ramp", 8.25, -3.25, 0.08),
        ("tower_tier_040", 10.95, -4.25, 0.06),
        ("tower_tier_060", 11.25, -4.25, 0.07),
        ("tower_tier_080", 12.25, -4.25, 0.07),
        ("tower_launch", 13.25, -6.75, 1.20),
        ("fort_top", 7.25, 0.25, 0.03),
        ("base_plate", 10.95, 0.25, 0.06),
        ("base_upper", 11.65, -0.075, 0.20),
    ]
    feature_failures = 0
    print("[features] 名称 x y 视觉相对高度 碰撞相对高度 误差 容差")
    for name, x, y, tolerance in features:
        vis_z, _ = visual_top_at(vertices, x, y, upward)
        col_z = collision_top_at(geoms, x, y)
        g = float(ground_height(y, slope, ridge_z))
        vis_rel = vis_z - g
        col_rel = col_z - g
        error = col_rel - vis_rel
        ok = abs(error) <= tolerance
        if not ok:
            feature_failures += 1
        print(
            f"  {'通过' if ok else '失败'} {name:24s} ({x:+.2f},{y:+.2f}) "
            f"视觉={vis_rel:+.3f} 碰撞={col_rel:+.3f} 误差={error:+.3f} 容差={tolerance:.3f}",
            flush=True,
        )
    if feature_failures:
        errors.append(f"{feature_failures} 个特征高度采样超出容差")

    check_duplicate_planes(geoms, errors)

    # 5. Spawn clearance against all collision boxes (conservative XY AABB).
    for label, point in (("red", (9.70, 0.0)), ("blue", (-9.70, 0.0))):
        px, py = point
        nearest = None
        for geom in geoms:
            if geom.name.startswith("ground_"):
                continue
            corners = geom.corners[:, :2]
            x0, y0 = corners.min(axis=0)
            x1, y1 = corners.max(axis=0)
            dx = max(x0 - px, 0.0, px - x1)
            dy = max(y0 - py, 0.0, py - y1)
            distance = math.hypot(dx, dy)
            if nearest is None or distance < nearest[1]:
                nearest = (geom.name, distance)
        clearance = nearest[1] - ROBOT_RADIUS
        free_ok = True
        for gx in np.arange(px - 0.45, px + 0.451, 0.15):
            for gy in np.arange(py - 0.45, py + 0.451, 0.15):
                top = collision_top_at(geoms, gx, gy)
                if top - float(ground_height(gy, slope, ridge_z)) > 0.08:
                    free_ok = False
        print(
            f"[spawn:{label}] ({px:+.2f},{py:+.2f}) 最近={nearest[0]} "
            f"距离={nearest[1]:.2f}m 机器人间隙={clearance:.2f}m 无碰撞={free_ok}",
            flush=True,
        )
        if clearance < 0.10 or not free_ok:
            errors.append(f"出生点 {label} 间隙不足")
    # Default spawn in scene.xml must match the red candidate and field height.
    if spawn is None or any(abs(a - b) > 1e-6 for a, b in zip(spawn, (9.70, 0.0, 0.0, math.pi))):
        errors.append(f"scene.xml 的 spawn 与文档记录的红色候选不同：{spawn}")

    # 6. Visual asset bounds for teams / symmetry checks.
    for required in ("ground", "central_highland", "red_highway", "blue_highway",
                     "red_tower_launch", "blue_tower_launch", "red_resource_zone",
                     "blue_resource_zone", "red_base_plate", "blue_base_plate",
                     "red_fort", "blue_fort"):
        if required not in components:
            errors.append(f"缺少视觉组件 {required}")
    print(f"[assets] 组件数={len(components)} 总面数={total_faces} MiB={total_bytes / 1048576:.2f}", flush=True)

    if errors:
        print("失败")
        for error in errors:
            print(" -", error)
        return 1
    print("通过：视觉资源、场景 schema、地面拟合、网格编译风险、地形/通道掩码、特征高度、出生点间隙")
    return 0


if __name__ == "__main__":
    sys.exit(main())
