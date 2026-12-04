#!/usr/bin/env python3
"""Align a MuJoCo XML scene against GlobalMap.pcd and write scene_meta.json."""

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import minimize


SKIP_BODY_NAMES = {"base_link", "diff_drive_base_link"}


def read_pcd_xyz(path: Path) -> np.ndarray:
    with path.open("rb") as f:
        points = 0
        fields = []
        sizes = []
        types = []
        data_mode = "binary"
        while True:
            raw_line = f.readline()
            if not raw_line:
                raise ValueError(f"Unexpected EOF in PCD header: {path}")
            line = raw_line.decode("ascii", errors="ignore").strip()
            if line.startswith("FIELDS"):
                fields = line.split()[1:]
            elif line.startswith("SIZE"):
                sizes = [int(x) for x in line.split()[1:]]
            elif line.startswith("TYPE"):
                types = line.split()[1:]
            elif line.startswith("POINTS"):
                points = int(line.split()[1])
            elif line.startswith("DATA"):
                data_mode = line.split()[1].lower()
                break

        if points <= 0:
            return np.zeros((0, 3), dtype=np.float32)

        ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
        if data_mode == "ascii":
            arr = np.loadtxt(f, dtype=np.float32, usecols=(ix, iy, iz))
            if arr.ndim == 1:
                arr = arr.reshape(1, 3)
            return arr

        if data_mode != "binary":
            raise ValueError(f"Unsupported PCD DATA mode {data_mode!r} in {path}")

        if not sizes:
            sizes = [4] * len(fields)
        if not types:
            types = ["F"] * len(fields)
        dtype_map = {
            ("F", 4): "<f4",
            ("F", 8): "<f8",
            ("I", 1): "<i1",
            ("I", 2): "<i2",
            ("I", 4): "<i4",
            ("U", 1): "<u1",
            ("U", 2): "<u2",
            ("U", 4): "<u4",
        }
        dt = np.dtype({
            "names": fields,
            "formats": [dtype_map[(t, s)] for t, s in zip(types, sizes)],
        })
        raw = f.read(points * dt.itemsize)
        rec = np.frombuffer(raw, dtype=dt, count=points)
        pts = np.column_stack((rec["x"], rec["y"], rec["z"])).astype(np.float32)
        mask = np.isfinite(pts).all(axis=1)
        return pts[mask]


def quat_wxyz_to_matrix(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def parse_local_transform(elem: ET.Element, angle_unit: str) -> tuple[np.ndarray, np.ndarray]:
    pos = np.fromstring(elem.attrib.get("pos", "0 0 0"), sep=" ")
    if pos.size != 3:
        pos = np.zeros(3)
    rot = np.eye(3)
    if "quat" in elem.attrib:
        q = np.fromstring(elem.attrib["quat"], sep=" ")
        if q.size == 4:
            rot = quat_wxyz_to_matrix(q)
    elif "euler" in elem.attrib:
        e = np.fromstring(elem.attrib["euler"], sep=" ")
        if e.size == 3:
            if angle_unit == "degree":
                e = np.radians(e)
            rot = rpy_to_matrix(float(e[0]), float(e[1]), float(e[2]))
    return pos, rot


def has_joint(body: ET.Element) -> bool:
    return body.find("freejoint") is not None or body.find("joint") is not None


def collect_static_geoms(
    xml_path: Path,
    parent_pos: np.ndarray,
    parent_rot: np.ndarray,
    visited: set[Path],
    angle_unit: str = "radian",
) -> list[dict]:
    resolved = xml_path.resolve()
    if resolved in visited or not resolved.is_file():
        return []
    visited = visited | {resolved}

    root = ET.parse(resolved).getroot()
    compiler = root.find("compiler")
    if compiler is not None and "angle" in compiler.attrib:
        angle_unit = compiler.attrib["angle"].lower()

    geoms: list[dict] = []

    def walk_container(container: ET.Element, cur_pos: np.ndarray, cur_rot: np.ndarray):
        for child in container:
            tag = child.tag
            if tag == "include":
                rel = child.attrib.get("file", "")
                if rel:
                    inc_path = (resolved.parent / rel).resolve()
                    geoms.extend(collect_static_geoms(inc_path, cur_pos, cur_rot, visited, angle_unit))
            elif tag == "body":
                if child.attrib.get("name", "") in SKIP_BODY_NAMES or has_joint(child):
                    continue
                lpos, lrot = parse_local_transform(child, angle_unit)
                npos = cur_pos + cur_rot @ lpos
                nrot = cur_rot @ lrot
                walk_container(child, npos, nrot)
            elif tag == "geom":
                if child.attrib.get("group", "0") == "3":
                    continue
                gtype = child.attrib.get("type", "sphere")
                if gtype not in {"plane", "box", "cylinder", "capsule", "sphere"}:
                    continue
                size = np.fromstring(child.attrib.get("size", "1 1 1"), sep=" ")
                if "fromto" in child.attrib and gtype in {"cylinder", "capsule"}:
                    ft = np.fromstring(child.attrib["fromto"], sep=" ")
                    if ft.size == 6:
                        p0, p1 = ft[:3], ft[3:]
                        lpos = 0.5 * (p0 + p1)
                        d = p1 - p0
                        length = float(np.linalg.norm(d))
                        lrot = np.eye(3)
                        if length > 1e-8:
                            z_axis = d / length
                            ref = np.array([1.0, 0.0, 0.0]) if abs(z_axis[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
                            x_axis = np.cross(ref, z_axis)
                            x_axis /= np.linalg.norm(x_axis)
                            y_axis = np.cross(z_axis, x_axis)
                            lrot = np.column_stack((x_axis, y_axis, z_axis))
                        r = float(size[0]) if size.size >= 1 else 0.1
                        size = np.array([r, 0.5 * length])
                    else:
                        lpos, lrot = parse_local_transform(child, angle_unit)
                else:
                    lpos, lrot = parse_local_transform(child, angle_unit)
                gpos = cur_pos + cur_rot @ lpos
                grot = cur_rot @ lrot
                geoms.append({
                    "name": child.attrib.get("name", ""),
                    "type": gtype,
                    "pos": gpos,
                    "rot_T": grot.T,
                    "size": size,
                })

    if root.tag == "mujocoinclude":
        walk_container(root, parent_pos, parent_rot)
    elif root.tag == "mujoco":
        wb = root.find("worldbody")
        if wb is not None:
            walk_container(wb, parent_pos, parent_rot)

    return geoms


def dist_to_geoms(pts_m: np.ndarray, geoms: list[dict]) -> np.ndarray:
    dmin = np.full(len(pts_m), 1e9, dtype=np.float64)
    for g in geoms:
        local = (pts_m - g["pos"]) @ g["rot_T"].T
        gtype = g["type"]
        size = g["size"]
        if gtype == "plane":
            d = np.abs(local[:, 2])
        elif gtype == "box":
            half = size[:3] if size.size >= 3 else np.resize(size, 3)
            q = np.abs(local) - half
            outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
            inside = np.minimum(np.max(q, axis=1), 0.0)
            d = np.abs(outside + inside)
        elif gtype == "cylinder":
            r = float(size[0])
            h = float(size[1]) if size.size >= 2 else float(size[0])
            dr = np.hypot(local[:, 0], local[:, 1]) - r
            dz = np.abs(local[:, 2]) - h
            outside = np.hypot(np.maximum(dr, 0.0), np.maximum(dz, 0.0))
            inside = np.minimum(np.maximum(dr, dz), 0.0)
            d = np.abs(outside + inside)
        elif gtype == "capsule":
            r = float(size[0])
            h = float(size[1]) if size.size >= 2 else float(size[0])
            clamped_z = np.clip(local[:, 2], -h, h)
            d = np.abs(np.sqrt(local[:, 0] ** 2 + local[:, 1] ** 2 + (local[:, 2] - clamped_z) ** 2) - r)
        elif gtype == "sphere":
            r = float(size[0])
            d = np.abs(np.linalg.norm(local, axis=1) - r)
        else:
            continue
        dmin = np.minimum(dmin, d)
    return dmin


def mujoco_bounds_xy(geoms: list[dict]) -> tuple[np.ndarray, np.ndarray]:
    lows, highs = [], []
    for g in geoms:
        if g["type"] == "plane":
            continue
        p = g["pos"]
        s = g["size"]
        rad = float(np.max(s)) * 1.5
        lows.append(p[:2] - rad)
        highs.append(p[:2] + rad)
    if not lows:
        return np.zeros(2), np.zeros(2)
    return np.min(lows, axis=0), np.max(highs, axis=0)


def apply_inverse_transform(pts_map: np.ndarray, params: np.ndarray) -> np.ndarray:
    tx, ty, tz, roll, pitch, yaw = params
    rot = rpy_to_matrix(float(roll), float(pitch), float(yaw))
    return (pts_map - np.array([tx, ty, tz])) @ rot


def select_xml_file(map_dir: Path, explicit_xml: str | None) -> Path:
    if explicit_xml:
        candidate = (map_dir / explicit_xml).resolve()
        if not candidate.is_file():
            raise FileNotFoundError(f"XML file not found: {candidate}")
        return candidate
    if (map_dir / "scene.xml").is_file():
        return map_dir / "scene.xml"
    xmls = sorted(p for p in map_dir.glob("*.xml") if p.is_file())
    if not xmls:
        raise FileNotFoundError(f"No .xml files found in {map_dir}")
    # Prefer scene/world xml over single body files when multiple exist.
    for p in xmls:
        if "scene" in p.name.lower() or "slope" in p.name.lower() or "world" in p.name.lower():
            return p
    return xmls[0]


def main() -> int:
    parser = argparse.ArgumentParser(description="Align MuJoCo XML scene to GlobalMap.pcd.")
    parser.add_argument("map_dir", help="Map directory containing GlobalMap.pcd and MuJoCo XML.")
    parser.add_argument("--xml", default=None, help="Relative XML filename inside map_dir.")
    parser.add_argument("--pcd", default="GlobalMap.pcd", help="Point cloud filename (default: GlobalMap.pcd).")
    parser.add_argument("--samples", type=int, default=20000, help="Number of PCD points for fitting.")
    parser.add_argument(
        "--init",
        nargs=4,
        type=float,
        metavar=("X", "Y", "Z", "YAW_DEG"),
        default=None,
        help="Optional manual initial guess (x, y, z, yaw_deg).",
    )
    args = parser.parse_args()

    map_dir = Path(args.map_dir).expanduser().resolve()
    xml_path = select_xml_file(map_dir, args.xml)
    pcd_path = map_dir / args.pcd
    if not pcd_path.is_file():
        raise FileNotFoundError(f"Point cloud not found: {pcd_path}")

    geoms = collect_static_geoms(xml_path, np.zeros(3), np.eye(3), set())
    if not geoms:
        raise RuntimeError(f"No static geoms found in {xml_path}")

    pts = read_pcd_xyz(pcd_path)
    if len(pts) == 0:
        raise RuntimeError(f"Empty point cloud: {pcd_path}")

    rng = np.random.default_rng(0)
    sample = pts if len(pts) <= args.samples else pts[rng.choice(len(pts), args.samples, replace=False)]
    coarse = sample[: min(4000, len(sample))]

    if args.init is not None:
        candidates = [np.array([args.init[0], args.init[1], args.init[2], 0.0, 0.0, math.radians(args.init[3])])]
    else:
        ground_path = map_dir / "GroundMap.pcd"
        if ground_path.is_file():
            gpts = read_pcd_xyz(ground_path)
            z0 = float(np.median(gpts[:, 2])) if len(gpts) > 0 else float(np.percentile(pts[:, 2], 5))
        else:
            z0 = float(np.percentile(pts[:, 2], 5))

        pcd_low = np.percentile(pts[:, :2], 1, axis=0)
        pcd_high = np.percentile(pts[:, :2], 99, axis=0)
        pcd_center = 0.5 * (pcd_low + pcd_high)
        m_low, m_high = mujoco_bounds_xy(geoms)
        m_center = 0.5 * (m_low + m_high)

        candidates = []
        for yaw_deg in (0.0, 90.0, 180.0, 270.0):
            yaw = math.radians(yaw_deg)
            rot2 = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
            t_bbox = pcd_center - rot2 @ m_center
            candidates.append(np.array([t_bbox[0], t_bbox[1], z0, 0.0, 0.0, yaw]))
            candidates.append(np.array([0.0, 0.0, z0, 0.0, 0.0, yaw]))

    def coarse_loss(p: np.ndarray) -> float:
        d = dist_to_geoms(apply_inverse_transform(coarse, p), geoms)
        return float(np.mean(np.minimum(d, 1.0) ** 2))

    best_init = min(candidates, key=coarse_loss)

    def fine_loss(p: np.ndarray) -> float:
        d = dist_to_geoms(apply_inverse_transform(sample, p), geoms)
        return float(np.mean(np.minimum(d, 0.5) ** 2))

    res = minimize(
        fine_loss,
        best_init,
        method="Nelder-Mead",
        options={"maxiter": 600, "xatol": 1e-4, "fatol": 1e-6},
    )
    best = res.x
    errs = dist_to_geoms(apply_inverse_transform(sample, best), geoms)

    meta = {
        "xml": str(xml_path.relative_to(map_dir)),
        "transform": {
            "x": round(float(best[0]), 6),
            "y": round(float(best[1]), 6),
            "z": round(float(best[2]), 6),
            "roll": round(float(best[3]), 6),
            "pitch": round(float(best[4]), 6),
            "yaw": round(float(best[5]), 6),
        },
    }
    out_path = map_dir / "scene_meta.json"
    out_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    print(f"Wrote {out_path}")
    print(f"XML: {meta['xml']} ({len(geoms)} static geoms)")
    print(f"Transform (MuJoCo -> ROS map): {meta['transform']} (yaw={math.degrees(best[5]):.2f} deg)")
    print(
        f"Alignment error: median={np.median(errs):.4f} m, "
        f"inliers<0.2m={np.mean(errs < 0.2) * 100:.1f}%, "
        f"inliers<0.5m={np.mean(errs < 0.5) * 100:.1f}%"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
