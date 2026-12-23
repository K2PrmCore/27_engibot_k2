#!/usr/bin/env python3
"""Convert the official RMUC 2027 STEP assembly to MuJoCo visual STL assets."""

from __future__ import annotations

import argparse
import gc
import math
import struct
import sys
import time
import xml.sax.saxutils as saxutils
from collections import Counter, defaultdict
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[4]
TOOL_SITE = REPO_ROOT / "build" / "rmuc_2027_tools" / "site"
if TOOL_SITE.is_dir():
    sys.path.insert(0, str(TOOL_SITE))

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.Quantity import Quantity_Color, Quantity_ColorRGBA
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

DEFAULT_STEP = Path("/mnt/h/Desktop_data/Engibot/SW/场地/2027/RMUC2027_V1.0.0.stp")
DEFAULT_SCENE_DIR = Path(__file__).resolve().parents[2] / "scenes" / "rmuc_2027"
FIXED_CENTER_Y_MM = 1624.345
FIXED_FLOOR_Z_MM = -1640.34
FALLBACK_RGBA = (0.62, 0.64, 0.67, 1.0)
GROUP_BASES = (
    ("ground", False),
    ("central_highland", False),
    ("tower_launch", True),
    ("tower_launch", True),
    ("highway", True),
    ("highway", True),
    ("resource_zone", True),
    ("resource_zone", True),
    ("fort", True),
    ("fort", True),
    ("base_plate", True),
    ("base_plate", True),
    ("fan_frame_2", True),
    ("fan_frame_2", True),
    ("fan", True),
    ("fan", True),
    ("base_upper", True),
    ("base_upper", True),
)


def rss_mb() -> float:
    for line in Path("/proc/self/status").read_text().splitlines():
        if line.startswith("VmRSS:"):
            return float(line.split()[1]) / 1024.0
    return 0.0


def label_name(label) -> str:
    attr = TDataStd_Name()
    try:
        if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
            return attr.Get().ToExtString()
    except Exception:
        return ""
    return ""


def rgba_of(color: Quantity_ColorRGBA) -> tuple[float, float, float, float]:
    rgb = color.GetRGB()
    alpha = color.Alpha()
    return (rgb.Red(), rgb.Green(), rgb.Blue(), alpha if alpha > 0.0 else 1.0)


def label_rgba(color_tool, label):
    color = Quantity_ColorRGBA()
    try:
        if color_tool.GetColor_s(label, color):
            return rgba_of(color)
    except Exception:
        pass
    for kind in (XCAFDoc_ColorType.XCAFDoc_ColorGen, XCAFDoc_ColorType.XCAFDoc_ColorSurf):
        rgb = Quantity_Color()
        try:
            if color_tool.GetColor_s(label, kind, rgb):
                return (rgb.Red(), rgb.Green(), rgb.Blue(), 1.0)
        except Exception:
            pass
    return None


def face_rgba(color_tool, face):
    for kind in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        color = Quantity_ColorRGBA()
        try:
            if color_tool.GetColor(face, kind, color):
                return rgba_of(color)
        except Exception:
            pass
    return None


def bbox_of(shape):
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box)
    return tuple(float(value) for value in box.Get())


def union_box(current, added):
    if current is None:
        return added
    return (
        min(current[0], added[0]),
        min(current[1], added[1]),
        min(current[2], added[2]),
        max(current[3], added[3]),
        max(current[4], added[4]),
        max(current[5], added[5]),
    )


def iter_faces(shape):
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        yield TopoDS.Face_s(explorer.Current())
        explorer.Next()


def palette_color(rgb: tuple[float, float, float]) -> tuple[float, float, float]:
    return tuple(max(0.0, min(1.0, round(float(value), 3))) for value in rgb)


def xml_attr(value) -> str:
    return saxutils.escape(str(value), {'"': "&quot;"})


class ChunkWriter:
    MAX_HEADER = 80

    def __init__(self, assets_dir: Path, assets_rel: str, stem: str, max_faces: int):
        self.assets_dir = assets_dir
        self.assets_rel = assets_rel
        self.stem = stem
        self.max_faces = max_faces
        self.chunk_index = 0
        self.current_name = ""
        self.current_header = b""
        self.file = None
        self.buffer = bytearray()
        self.faces_in_chunk = 0
        self.total_faces = 0
        self.chunks = []
        self.bbox = None

    def _open_chunk(self):
        self.current_name = f"{self.stem}_{self.chunk_index:03d}.stl"
        header = f"RMUC2027 visual {self.stem} chunk {self.chunk_index}".encode("ascii")
        self.current_header = header[: self.MAX_HEADER].ljust(self.MAX_HEADER, b" ")
        self.file = open(self.assets_dir / self.current_name, "wb")
        self.file.write(self.current_header)
        self.file.write(b"\x00\x00\x00\x00")
        self.buffer = bytearray()
        self.faces_in_chunk = 0

    def _close_chunk(self):
        if self.file is None:
            return
        if self.buffer:
            self.file.write(self.buffer)
            self.buffer.clear()
        self.file.seek(0)
        self.file.write(self.current_header)
        self.file.write(struct.pack("<I", self.faces_in_chunk))
        self.file.close()
        self.file = None
        self.chunks.append((f"{self.assets_rel}/{self.current_name}", self.faces_in_chunk))
        self.chunk_index += 1

    def add_triangle(self, p1, p2, p3):
        if self.faces_in_chunk >= self.max_faces:
            self._close_chunk()
        if self.file is None:
            self._open_chunk()
        ux, uy, uz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
        vx, vy, vz = p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        norm = math.sqrt(nx * nx + ny * ny + nz * nz)
        if norm > 1e-12:
            nx, ny, nz = nx / norm, ny / norm, nz / norm
        else:
            nx = ny = nz = 0.0
        self.buffer.extend(
            struct.pack(
                "<12fH",
                nx, ny, nz,
                p1[0], p1[1], p1[2],
                p2[0], p2[1], p2[2],
                p3[0], p3[1], p3[2],
                0,
            )
        )
        self.faces_in_chunk += 1
        self.total_faces += 1
        if len(self.buffer) >= 1_000_000:
            self.file.write(self.buffer)
            self.buffer.clear()
        xmin = min(p1[0], p2[0], p3[0])
        ymin = min(p1[1], p2[1], p3[1])
        zmin = min(p1[2], p2[2], p3[2])
        xmax = max(p1[0], p2[0], p3[0])
        ymax = max(p1[1], p2[1], p3[1])
        zmax = max(p1[2], p2[2], p3[2])
        if self.bbox is None:
            self.bbox = (xmin, ymin, zmin, xmax, ymax, zmax)
        else:
            box = self.bbox
            self.bbox = (
                min(box[0], xmin),
                min(box[1], ymin),
                min(box[2], zmin),
                max(box[3], xmax),
                max(box[4], ymax),
                max(box[5], zmax),
            )

    def finish(self):
        self._close_chunk()


def read_step(step_path: Path):
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.InitDocument(doc)
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    reader.SetLayerMode(False)
    started = time.time()
    status = reader.ReadFile(str(step_path))
    if str(status) != "IFSelect_ReturnStatus.IFSelect_RetDone":
        raise RuntimeError(f"STEP 读取失败：{status}")
    print(f"STEP 读取文件 {time.time() - started:.1f}s", flush=True)
    if not reader.Transfer(doc):
        raise RuntimeError("STEP XCAF 传输失败")
    print(f"STEP 传输 {time.time() - started:.1f}s rss={rss_mb():.0f}MB", flush=True)
    del reader
    gc.collect()
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    color_tool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    return doc, shape_tool, color_tool


def collect_instances(shape_tool, color_tool):
    ref_labels = []
    ref_shapes = []
    instances = []
    groups = []
    nonidentity_refs = 0
    nonidentity_components = 0

    def shape_index(ref_label, ref_shape):
        for index, existing in enumerate(ref_labels):
            if existing.IsEqual(ref_label):
                return index
        ref_labels.append(ref_label)
        ref_shapes.append(ref_shape)
        return len(ref_labels) - 1

    def walk_ref(ref_label, loc, path_names, base_rgba, top_index):
        nonlocal nonidentity_refs, nonidentity_components
        if shape_tool.IsAssembly_s(ref_label):
            components = TDF_LabelSequence()
            shape_tool.GetComponents_s(ref_label, components)
            for index in range(1, components.Length() + 1):
                comp = components.Value(index)
                comp_loc = shape_tool.GetLocation_s(comp)
                if not comp_loc.IsIdentity():
                    nonidentity_components += 1
                if not shape_tool.GetLocation_s(ref_label).IsIdentity():
                    nonidentity_refs += 1
                ref = TDF_Label()
                if not shape_tool.GetReferredShape_s(comp, ref):
                    ref = comp
                cname = label_name(comp)
                rname = label_name(ref)
                hint = cname if cname and cname != "Next assembly relationship" else rname
                child_base = label_rgba(color_tool, comp) or label_rgba(color_tool, ref) or base_rgba
                walk_ref(
                    ref,
                    loc.Multiplied(comp_loc),
                    path_names + [hint or f"part_{index}"],
                    child_base,
                    top_index,
                )
            return
        ref_shape = shape_tool.GetShape_s(ref_label)
        if ref_shape.IsNull():
            return
        instances.append(
            {
                "shape_index": shape_index(ref_label, ref_shape),
                "location": loc,
                "top_index": top_index,
                "path": tuple(path_names),
                "base_rgba": base_rgba,
            }
        )

    free = TDF_LabelSequence()
    shape_tool.GetFreeShapes(free)
    for index in range(1, free.Length() + 1):
        root = free.Value(index)
        if shape_tool.IsAssembly_s(root):
            components = TDF_LabelSequence()
            shape_tool.GetComponents_s(root, components)
            for comp_index in range(1, components.Length() + 1):
                comp = components.Value(comp_index)
                comp_loc = shape_tool.GetLocation_s(comp)
                if not comp_loc.IsIdentity():
                    nonidentity_components += 1
                ref = TDF_Label()
                if not shape_tool.GetReferredShape_s(comp, ref):
                    ref = comp
                cname = label_name(comp)
                rname = label_name(ref)
                hint = cname if cname and cname != "Next assembly relationship" else rname
                base = label_rgba(color_tool, comp) or label_rgba(color_tool, ref) or label_rgba(color_tool, root)
                top_index = len(groups)
                groups.append({"name": hint or f"component_{comp_index}", "ref_name": rname})
                walk_ref(ref, comp_loc, [hint or f"component_{comp_index}"], base, top_index)
        else:
            ref_shape = shape_tool.GetShape_s(root)
            if ref_shape.IsNull():
                continue
            top_index = len(groups)
            groups.append({"name": label_name(root) or "root", "ref_name": label_name(root)})
            instances.append(
                {
                    "shape_index": shape_index(root, ref_shape),
                    "location": TopLoc_Location(),
                    "top_index": top_index,
                    "path": (label_name(root) or "root",),
                    "base_rgba": label_rgba(color_tool, root),
                }
            )
    if nonidentity_refs:
        print(f"警告：遇到非单位引用形状位置 {nonidentity_refs} 次", flush=True)
    print(
        f"XCAF 分组数={len(groups)} 唯一形状数={len(ref_shapes)} 实例数={len(instances)} "
        f"非单位分量={nonidentity_components}",
        flush=True,
    )
    return groups, ref_labels, ref_shapes, instances


def group_source_bboxes(shape_tool, ref_shapes, instances, groups):
    boxes = [None] * len(groups)
    for instance in instances:
        shape = ref_shapes[instance["shape_index"]].Moved(instance["location"])
        box = bbox_of(shape)
        index = instance["top_index"]
        boxes[index] = union_box(boxes[index], box)
    for index, group in enumerate(groups):
        box = boxes[index]
        print(
            f"组[{index + 1:02d}] {group['name']!r} ref={group['ref_name']!r} "
            f"bbox_mm={tuple(round(v, 1) for v in box)}",
            flush=True,
        )
    return boxes


def check_ground(group_boxes, groups):
    ground_index = next(
        (index for index, group in enumerate(groups) if "战场大地面" in group["name"]),
        0,
    )
    box = group_boxes[ground_index]
    center_y = 0.5 * (box[1] + box[4])
    floor_z = box[5]
    print(
        f"地面组[{ground_index + 1:02d}] 推导 center_y={center_y:.4f}mm "
        f"floor_z={floor_z:.4f}mm 期望=({FIXED_CENTER_Y_MM:.3f}, {FIXED_FLOOR_Z_MM:.3f})mm",
        flush=True,
    )
    if abs(center_y - FIXED_CENTER_Y_MM) > 0.05 or abs(floor_z - FIXED_FLOOR_Z_MM) > 0.05:
        raise RuntimeError("源地面包围盒与文档记录的变换常量不一致")
    if abs(box[0] + 14000.0) > 0.1 or abs(box[3] - 14000.0) > 0.1:
        raise RuntimeError("源地面 x 范围与 [-14000, 14000] mm 不一致")
    return ground_index


def group_names(group_boxes, groups):
    names = []
    existing = set()
    for index, group in enumerate(groups):
        base, needs_side = GROUP_BASES[index] if index < len(GROUP_BASES) else (f"group_{index + 1:02d}", False)
        if needs_side:
            box = group_boxes[index]
            center_x = 0.5 * (box[0] + box[3])
            side = "red" if center_x > 0.25 else "blue" if center_x < -0.25 else "central"
            name = f"{side}_{base}"
        else:
            name = base
        while name in existing:
            name += f"_{index + 1}"
        existing.add(name)
        names.append(name)
    return names


def build_palette(color_tool, ref_shapes, instances_by_shape):
    counts = Counter()
    for shape_index, shape_instances in instances_by_shape.items():
        shape = ref_shapes[shape_index]
        shape_counts = Counter()
        uncolored = 0
        for face in iter_faces(shape):
            rgba = face_rgba(color_tool, face)
            if rgba is None:
                uncolored += 1
            else:
                shape_counts[palette_color(rgba[:3])] += 1
        multiplicity = len(shape_instances)
        for color, number in shape_counts.items():
            counts[color] += number * multiplicity
        if uncolored:
            base_counts = Counter(
                palette_color(instance["base_rgba"][:3])
                for instance in shape_instances
                if instance["base_rgba"] is not None
            )
            if base_counts:
                for color, number in base_counts.items():
                    counts[color] += uncolored * number
            else:
                counts[palette_color(FALLBACK_RGBA[:3])] += uncolored * multiplicity
    palette = []
    for color, _ in sorted(counts.items(), key=lambda item: (-item[1], item[0])):
        if all(math.dist(color, existing) > 0.12 for existing in palette):
            palette.append(color)
        if len(palette) >= 12:
            break
    if not palette:
        palette.append(palette_color(FALLBACK_RGBA[:3]))
    print(f"调色板={len(palette)} 种颜色：{palette}", flush=True)
    return palette


def convert(args):
    step_path = Path(args.step)
    scene_dir = Path(args.scene_dir)
    assets_dir = scene_dir / "assets"
    assets_dir.mkdir(parents=True, exist_ok=True)
    for old_file in assets_dir.glob("rmuc27_*.stl"):
        old_file.unlink()

    started = time.time()
    print(f"源文件={step_path} rss={rss_mb():.0f}MB", flush=True)
    doc, shape_tool, color_tool = read_step(step_path)
    groups, ref_labels, ref_shapes, instances = collect_instances(shape_tool, color_tool)
    group_boxes = group_source_bboxes(shape_tool, ref_shapes, instances, groups)
    ground_index = check_ground(group_boxes, groups)
    slugs = group_names(group_boxes, groups)
    for index, slug in enumerate(slugs):
        print(f"slug[{index + 1:02d}]={slug}", flush=True)

    instances_by_shape = defaultdict(list)
    for instance in instances:
        instances_by_shape[instance["shape_index"]].append(instance)

    palette = build_palette(color_tool, ref_shapes, instances_by_shape)
    color_cache = {}

    def color_index(rgba):
        key = palette_color(rgba[:3])
        if key not in color_cache:
            color_cache[key] = min(
                range(len(palette)),
                key=lambda i: sum((key[c] - palette[i][c]) ** 2 for c in range(3)),
            )
        return color_cache[key]

    writers = {}
    group_faces = Counter()

    def writer_for(group_index, material_index):
        key = (group_index, material_index)
        if key not in writers:
            stem = f"rmuc27_{slugs[group_index]}_m{material_index:02d}"
            writers[key] = ChunkWriter(assets_dir, "assets", stem, args.max_faces)
        return writers[key]

    missing_by_shape = Counter()
    for shape_index in sorted(instances_by_shape):
        shape = ref_shapes[shape_index]
        shape_instances = instances_by_shape[shape_index]
        shape_started = time.time()
        BRepMesh_IncrementalMesh(shape, args.linear_deflection, False, args.angular_deflection, True)
        for instance in shape_instances:
            group_index = instance["top_index"]
            location = instance["location"]
            instance_trsf = None if location.IsIdentity() else location.Transformation()
            for face in iter_faces(shape):
                raw_rgba = face_rgba(color_tool, face) or instance["base_rgba"] or FALLBACK_RGBA
                material_index = color_index(raw_rgba)
                face_loc = TopLoc_Location()
                triangulation = BRep_Tool.Triangulation_s(face, face_loc)
                if triangulation is None:
                    missing_by_shape[shape_index] += 1
                    continue
                face_trsf = None if face_loc.IsIdentity() else face_loc.Transformation()
                nodes = [None] * (triangulation.NbNodes() + 1)
                for node_index in range(1, triangulation.NbNodes() + 1):
                    point = triangulation.Node(node_index)
                    if face_trsf is not None:
                        point = point.Transformed(face_trsf)
                    if instance_trsf is not None:
                        point = point.Transformed(instance_trsf)
                    nodes[node_index] = (
                        point.X() * 0.001,
                        (point.Y() - FIXED_CENTER_Y_MM) * 0.001,
                        (point.Z() - FIXED_FLOOR_Z_MM) * 0.001,
                    )
                reversed_face = face.Orientation() == TopAbs_REVERSED
                writer = writer_for(group_index, material_index)
                for triangle_index in range(1, triangulation.NbTriangles() + 1):
                    a, b, c = triangulation.Triangle(triangle_index).Get()
                    p1, p2, p3 = nodes[a], nodes[b], nodes[c]
                    if reversed_face:
                        p2, p3 = p3, p2
                    writer.add_triangle(p1, p2, p3)
                    group_faces[group_index] += 1
        try:
            BRepTools.Clean_s(shape)
        except Exception:
            pass
        print(
            f"已网格化形状[{shape_index + 1:02d}/{len(ref_shapes)}] "
            f"{label_name(ref_labels[shape_index])!r} instances={len(shape_instances)} "
            f"time={time.time() - shape_started:.1f}s rss={rss_mb():.0f}MB",
            flush=True,
        )

    for writer in writers.values():
        writer.finish()
    if missing_by_shape:
        print(f"警告：缺少三角化 {missing_by_shape}", flush=True)

    palette_rgba = [(color[0], color[1], color[2], 1.0) for color in palette]
    material_names = [f"rmuc_v{index:02d}" for index in range(len(palette))]
    lines = [
        '<?xml version="1.0"?>',
        '<visual version="1" name="rmuc_2027">',
        '    <!-- Generated by tools/rmuc_2027/convert_visual.py from the official STEP. -->',
        '    <!-- STL vertices are already in the MuJoCo world frame (m, +Z up, floor z=0);',
        '         pos and quat are therefore identity for every entry. -->',
        f'    <source file="{xml_attr(step_path.name)}" units="m" up="+Z" '
        f'center_y_mm="{FIXED_CENTER_Y_MM}" floor_z_mm="{FIXED_FLOOR_Z_MM}"/>',
        '    <materials>',
    ]
    for name, rgba in zip(material_names, palette_rgba):
        lines.append(
            f'        <material name="{name}" rgba="{rgba[0]:.6f} {rgba[1]:.6f} {rgba[2]:.6f} 1.000000"/>'
        )
    lines.extend(['    </materials>', '    <meshes>'])
    total_bytes = 0
    xml_mesh_count = 0
    for (group_index, material_index), writer in sorted(writers.items()):
        rgba = palette_rgba[material_index]
        group = groups[group_index]
        for relative_path, faces in writer.chunks:
            stem = Path(relative_path).stem
            total_bytes += (assets_dir / Path(relative_path).name).stat().st_size
            label = group["name"]
            lines.append(
                f'        <mesh name="{stem}" file="{relative_path}" component="{slugs[group_index]}" '
                f'label="{xml_attr(label)}" material="{material_names[material_index]}" '
                f'rgba="{rgba[0]:.6f} {rgba[1]:.6f} {rgba[2]:.6f} 1.000000" '
                f'pos="0 0 0" quat="1 0 0 0" faces="{faces}"/>'
            )
            xml_mesh_count += 1
    lines.extend(['    </meshes>', '</visual>', ''])
    visual_xml = scene_dir / "visual.xml"
    visual_xml.write_text("\n".join(lines), encoding="utf-8")

    import xml.etree.ElementTree as ET
    ET.parse(visual_xml)

    print("=== 汇总 ===", flush=True)
    chunk_count = sum(len(writer.chunks) for writer in writers.values())
    print(f"分组={len(groups)} 调色板={len(palette)} stl_chunks={chunk_count} xml_meshes={xml_mesh_count}", flush=True)
    print(f"三角形={sum(group_faces.values())} assets_bytes={total_bytes} assets_MiB={total_bytes / 1048576:.2f}", flush=True)
    for index, slug in enumerate(slugs):
        faces = group_faces[index]
        box_mm = group_boxes[index]
        box_m = (
            box_mm[0] * 0.001,
            (box_mm[1] - FIXED_CENTER_Y_MM) * 0.001,
            (box_mm[2] - FIXED_FLOOR_Z_MM) * 0.001,
            box_mm[3] * 0.001,
            (box_mm[4] - FIXED_CENTER_Y_MM) * 0.001,
            (box_mm[5] - FIXED_FLOOR_Z_MM) * 0.001,
        )
        print(
            f"  {index + 1:02d} {slug:24s} 面数={faces:8d} "
            f"bbox_m=({box_m[0]:.3f},{box_m[1]:.3f},{box_m[2]:.3f}).."
            f"({box_m[3]:.3f},{box_m[4]:.3f},{box_m[5]:.3f})",
            flush=True,
        )
    print(f"视觉清单={visual_xml} 耗时={time.time() - started:.1f}s maxrss={rss_mb():.0f}MB", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step", default=str(DEFAULT_STEP), help="Official RMUC 2027 STEP file")
    parser.add_argument("--scene-dir", default=str(DEFAULT_SCENE_DIR), help="RMUC scene output directory")
    parser.add_argument("--linear-deflection", type=float, default=8.0, help="OCP linear deflection in mm")
    parser.add_argument("--angular-deflection", type=float, default=0.8, help="OCP angular deflection in rad")
    parser.add_argument("--max-faces", type=int, default=180000, help="Maximum triangles per STL chunk")
    args = parser.parse_args()
    if args.max_faces >= 200000:
        parser.error("--max-faces 必须小于 MuJoCo 4.1.0 的 STL 上限 200000")
    convert(args)


if __name__ == "__main__":
    main()
