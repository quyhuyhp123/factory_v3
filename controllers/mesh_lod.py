"""Lighter copies of the robot's visual meshes for on-screen rendering.

The G1 + Inspire hand STL files hold ~930k triangles (one Inspire palm alone 90k).
They are display-only (class "visual": density 0, no contacts; collisions use
capsules and the sensors do not see them), yet the viewer draws them twice per
frame (shadow map + image): ~60 ms of a ~95 ms frame on an integrated GPU, so the
viewer showed ~10 frames/s. With these copies (~210k triangles) a frame takes ~45 ms.

`simplify()` is vertex clustering with quadric error placement (Lindstrom 2000):
vertices are merged per grid cell and each merged vertex goes where it best fits
the planes of its faces, so edges and flat faces stay sharp. Vertices only merge
when their surfaces face the same way, so the two sides of a thin shell (thinner
than a cell) never collapse into each other. Shading normals are taken from the
original surface. Pure numpy, ~3 s for all meshes; the copies are written as OBJ
next to the originals (`lod/`), git-ignored, and rebuilt when missing or stale.
"""
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

LOD_DIRNAME = "lod"          # inside the scene's meshdir
LOD_CELL_M = 0.005           # error stays inside one cell; at 0.6 m the result looks like the original
LOD_MIN_FACES = 4000         # smaller meshes are drawn as they are
LOD_STAMP = f"# mesh_lod v1 cell={LOD_CELL_M}"   # first line of every copy: other stamp = rebuild


def stl_face_count(path):
    """Triangle count from a binary STL header (0 for anything else)."""
    with open(path, "rb") as fh:
        head = fh.read(84)
    return struct.unpack_from("<I", head, 80)[0] if len(head) == 84 else 0


def read_stl(path):
    """Vertices (n, 3) float64 and triangles (m, 3) int64 of an STL file (binary or ASCII)."""
    raw = Path(path).read_bytes()
    count = struct.unpack_from("<I", raw, 80)[0] if len(raw) >= 84 else -1
    if len(raw) == 84 + 50 * count:
        rec = np.frombuffer(raw, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                            count=count, offset=84)
        corners = rec["v"].astype(np.float64)
    else:
        words = raw.decode("ascii", errors="ignore").split()
        xyz = [words[i + 1:i + 4] for i in range(len(words) - 3) if words[i] == "vertex"]
        corners = np.asarray(xyz, dtype=np.float64).reshape(-1, 3, 3)
    verts, index = np.unique(corners.reshape(-1, 3), axis=0, return_inverse=True)
    return verts, index.reshape(-1, 3).astype(np.int64)


def simplify(verts, faces, cell_m=LOD_CELL_M):
    """Simplified (verts, faces, per-corner normals (m, 3, 3))."""
    p0, p1, p2 = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    normal = np.cross(p1 - p0, p2 - p0)
    area = np.linalg.norm(normal, axis=1)
    unit = np.divide(normal, area[:, None], out=np.zeros_like(normal), where=area[:, None] > 0)
    offset = -(unit * p0).sum(axis=1)

    # Cluster = grid cell + which way the surface faces (dominant axis and its sign).
    vnormal = np.zeros_like(verts)
    for corner in range(3):
        np.add.at(vnormal, faces[:, corner], normal)
    axis = np.argmax(np.abs(vnormal), axis=1)
    facing = axis * 2 + (vnormal[np.arange(len(verts)), axis] < 0)
    origin = verts.min(axis=0)
    key = np.column_stack([np.floor((verts - origin) / cell_m).astype(np.int64), facing])
    cells, cluster = np.unique(key, axis=0, return_inverse=True)
    cluster = cluster.reshape(-1)
    k = len(cells)

    # Area-weighted plane quadrics of the faces around each cluster.
    quad_a = area[:, None, None] * unit[:, :, None] * unit[:, None, :]
    quad_b = (area * offset)[:, None] * unit
    a = np.zeros((k, 3, 3))
    b = np.zeros((k, 3))
    for corner in range(3):
        np.add.at(a, cluster[faces[:, corner]], quad_a)
        np.add.at(b, cluster[faces[:, corner]], quad_b)
    mean = np.zeros((k, 3))
    np.add.at(mean, cluster, verts)
    mean /= np.bincount(cluster, minlength=k)[:, None]
    # Minimise x'Ax + 2b'x from the cluster mean; directions the planes do not
    # constrain (flat or straight regions) keep the mean.
    evals, evecs = np.linalg.eigh(a)
    coef = np.einsum("kji,kj->ki", evecs, -b - np.einsum("kij,kj->ki", a, mean))
    keep = evals > 1e-3 * np.maximum(evals[:, -1:], 1e-30)
    step = np.divide(coef, evals, out=np.zeros_like(coef), where=keep)
    low = origin + cells[:, :3] * cell_m
    placed = np.clip(mean + np.einsum("kij,kj->ki", evecs, step), low, low + cell_m)   # stay in the cell

    tri = cluster[faces]
    tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
    # Drop repeated triangles (same corners, same winding: rotate the smallest first).
    first = np.argmin(tri, axis=1)
    tri = np.unique(np.stack([tri[np.arange(len(tri)), (first + i) % 3] for i in range(3)], axis=1), axis=0)
    normals = _corner_normals(placed, tri, cluster, faces, unit, area)
    used, tri = np.unique(tri, return_inverse=True)
    return placed[used], tri.reshape(-1, 3), normals


def _corner_normals(verts, tri, cluster, faces, unit, area, max_angle_deg=60.0):
    """Shading normal of every corner of the simplified mesh, from the original surface:
    the area-weighted normal of the original faces that touch the corner's cluster and
    face the same way as the new triangle (within `max_angle_deg`: sharp edges stay sharp)."""
    new = np.cross(verts[tri[:, 1]] - verts[tri[:, 0]], verts[tri[:, 2]] - verts[tri[:, 0]])
    length = np.linalg.norm(new, axis=1, keepdims=True)
    new = np.divide(new, length, out=np.zeros_like(new), where=length > 0)

    # Original faces grouped by the clusters they touch.
    pair_cluster = cluster[faces].reshape(-1)
    order = np.argsort(pair_cluster, kind="stable")
    pair_face = np.repeat(np.arange(len(faces)), 3)[order]
    count = np.bincount(pair_cluster, minlength=len(verts))
    start = np.cumsum(count) - count

    corner_cluster = tri.reshape(-1)
    reps = count[corner_cluster]
    corner = np.repeat(np.arange(len(corner_cluster)), reps)
    within = np.arange(reps.sum()) - np.repeat(np.cumsum(reps) - reps, reps)
    original = pair_face[np.repeat(start[corner_cluster], reps) + within]
    facing = (unit[original] * new[corner // 3]).sum(axis=1) > np.cos(np.radians(max_angle_deg))
    weight = area[original] * facing
    out = np.stack([np.bincount(corner, weights=weight * unit[original, i], minlength=len(corner_cluster))
                    for i in range(3)], axis=1)
    length = np.linalg.norm(out, axis=1, keepdims=True)
    out = np.where(length > 1e-12, out / np.maximum(length, 1e-12), np.repeat(new, 3, axis=0))
    return out.reshape(-1, 3, 3)


def write_obj(path, verts, faces, corner_normals):
    """Wavefront OBJ with per-corner normals (MuJoCo uses given normals as they are)."""
    normals, normal_index = np.unique(np.round(corner_normals.reshape(-1, 3), 4), axis=0, return_inverse=True)
    normal_index = normal_index.reshape(-1, 3) + 1
    lines = [LOD_STAMP]
    lines += [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in verts]
    lines += [f"vn {x:.4f} {y:.4f} {z:.4f}" for x, y, z in normals]
    lines += [f"f {a}//{na} {b}//{nb} {c}//{nc}" for (a, b, c), (na, nb, nc) in zip(faces + 1, normal_index)]
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text("\n".join(lines) + "\n", encoding="ascii")


def lod_path(source_name):
    """Meshdir-relative file of the simplified copy of `source_name`."""
    return f"{LOD_DIRNAME}/{Path(source_name).stem}.obj"


def ensure_lod(mesh_dir, source_name):
    """Build the simplified copy of `source_name` when missing, stale or made by other settings."""
    mesh_dir = Path(mesh_dir)
    source = mesh_dir / source_name
    target = mesh_dir / lod_path(source_name)
    if target.is_file() and target.stat().st_mtime >= source.stat().st_mtime:
        with open(target, encoding="ascii", errors="ignore") as fh:
            if fh.readline().strip() == LOD_STAMP:
                return target
    write_obj(target, *simplify(*read_stl(source)))
    return target


def apply_visual_lod(root, mesh_dir, min_faces=LOD_MIN_FACES):
    """Point every large STL <mesh> of an MJCF tree that only display geoms (class
    "visual") use at its simplified copy. Returns the names of the meshes switched."""
    other_use = {g.get("mesh") for g in root.iter("geom") if g.get("mesh") and g.get("class") != "visual"}
    switched = []
    for mesh in root.find("asset").findall("mesh"):
        file = mesh.get("file", "")
        name = mesh.get("name") or Path(file).stem          # MuJoCo names an unnamed mesh after its file
        source = Path(mesh_dir) / file
        if (name not in other_use and source.suffix.lower() == ".stl" and source.is_file()
                and stl_face_count(source) >= min_faces):
            ensure_lod(mesh_dir, file)
            mesh.set("name", name)
            mesh.set("file", lod_path(file))
            switched.append(name)
    return switched


def ensure_lod_files(scene_path):
    """Build any simplified mesh a scene file refers to that is missing (fresh checkout)."""
    scene_path = Path(scene_path)
    root = ET.parse(scene_path).getroot()
    compiler = root.find("compiler")
    mesh_dir = scene_path.parent / (compiler.get("meshdir", "") if compiler is not None else "")
    for mesh in root.iter("mesh"):
        file = mesh.get("file", "")
        if file.startswith(LOD_DIRNAME + "/"):
            stem = Path(file).stem
            sources = [p for p in mesh_dir.glob(f"{stem}.*") if p.suffix.lower() == ".stl"]
            if sources:
                ensure_lod(mesh_dir, sources[0].name)
