#!/usr/bin/env python3
"""Generate terrain LOD1 assets. Originals and coral meshes are never written.

Requires numpy, scipy, trimesh and fast-simplification.

Quadric decimation uses fast-simplification (vertex clustering first where edge
collapse stalls). The decimator drops attributes, so normals are recomputed from
the LOD geometry (crease angle 75 degrees). The only UV mesh of the reef, the
seabed, has a planar chart; its UVs are computed from the LOD vertex positions
with that same map. Other UV charts are interpolated from the nearest of 32
source triangles by centroid, and their seams require visual review. Material
runs are simplified independently.
"""
import argparse
from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / 'data/coral_reef'


@dataclass
class Obj:
    vertices: np.ndarray
    uv: np.ndarray
    normals: np.ndarray
    faces: np.ndarray  # face, corner, position/uv/normal; missing attributes are -1
    materials: list
    libraries: list


def read_obj(path):
    pools = [[], [], []]
    faces, materials, libraries = [], [], []
    material = None
    for line in Path(path).read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        kind, values = fields[0], fields[1:]
        if kind in ('v', 'vt', 'vn'):
            pools[('v', 'vt', 'vn').index(kind)].append(list(map(float, values)))
        elif kind == 'mtllib':
            libraries.append(line)
        elif kind == 'usemtl':
            material = line
        elif kind == 'f':
            corners = []
            for value in values:
                indices = value.split('/')
                corner = []
                for i in range(3):
                    n = int(indices[i]) if i < len(indices) and indices[i] else 0
                    corner.append(n - 1 if n > 0 else len(pools[i]) + n if n < 0 else -1)
                corners.append(corner)
            for i in range(1, len(corners) - 1):
                faces.append([corners[0], corners[i], corners[i + 1]])
                materials.append(material)
    obj = Obj(*(np.asarray(p, dtype=float).reshape(-1, n) for p, n in zip(pools, (3, 2, 3))),
              np.asarray(faces, dtype=int), materials, libraries)
    for i, pool in enumerate((obj.vertices, obj.uv, obj.normals)):
        indices = obj.faces[:, :, i]
        if np.any(indices >= len(pool)) or (len(pool) and np.any(indices < 0)):
            raise ValueError(f'{path}: inconsistent OBJ attribute indices')
    return obj


def write_obj(path, obj):
    with Path(path).open('w') as stream:
        stream.write('# Reef visual LOD, SI metres\n')
        for line in obj.libraries:
            stream.write(line + '\n')
        for kind, pool in zip(('v', 'vt', 'vn'), (obj.vertices, obj.uv, obj.normals)):
            for row in pool:
                stream.write(kind + ' ' + ' '.join(f'{v:.9g}' for v in row) + '\n')
        previous = None
        for face, material in zip(obj.faces, obj.materials):
            if material != previous:
                if material:
                    stream.write(material + '\n')
                previous = material
            corners = []
            for v, t, n in face:
                corners.append(f'{v+1}/{t+1}/{n+1}' if t >= 0 else
                               f'{v+1}//{n+1}' if n >= 0 else str(v+1))
            stream.write('f ' + ' '.join(corners) + '\n')


def project(triangles, points):
    """Return approximate closest surface points, triangle indices and distances."""
    from scipy.spatial import cKDTree
    from trimesh.triangles import closest_point
    tree = cKDTree(triangles.mean(axis=1))
    positions, indices, distances = [], [], []
    for start in range(0, len(points), 512):
        p = points[start:start + 512]
        ids = tree.query(p, k=min(32, len(triangles)))[1].reshape(len(p), -1)
        candidates = triangles[ids]
        closest = closest_point(candidates.reshape(-1, 3, 3),
                                np.repeat(p, ids.shape[1], axis=0)).reshape(len(p), -1, 3)
        d = np.linalg.norm(closest - p[:, None], axis=2)
        choice = d.argmin(axis=1)
        positions.append(closest[np.arange(len(p)), choice])
        indices.append(ids[np.arange(len(p)), choice])
        distances.append(d[np.arange(len(p)), choice])
    return np.concatenate(positions), np.concatenate(indices), np.concatenate(distances)


def cluster(vertices, faces, cell):
    """Merge vertices sharing a grid cell; drop collapsed and duplicate faces."""
    ids = np.unique(np.floor(vertices / cell).astype(np.int64), axis=0, return_inverse=True)[1].ravel()
    merged = np.zeros((ids.max() + 1, 3))
    np.add.at(merged, ids, vertices)
    merged /= np.bincount(ids)[:, None]
    f = ids[faces]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    f = f[np.sort(np.unique(np.sort(f, axis=1), axis=0, return_index=True)[1])]
    return merged, f


def decimate(vertices, faces, target):
    """Quadric decimation, with vertex clustering first where it stalls above the target.

    Meshes made of thousands of small disconnected shells cannot be reduced far by
    edge collapse alone. Nearby shells are then welded on a growing grid.
    """
    import fast_simplification
    v, f = fast_simplification.simplify(vertices, faces, target_count=target)
    cell = .004 * np.linalg.norm(np.ptp(vertices, axis=0))
    while len(f) > 1.02 * target:
        v, f = cluster(vertices, faces, cell)
        if len(f) > target:
            v, f = fast_simplification.simplify(v, f, target_count=target)
        cell *= 1.5
    used, f = np.unique(f, return_inverse=True)
    return v[used], f.reshape(-1, 3)


def planar_uv(obj):
    """Return the XY to UV affine map if the UV chart is exactly planar, else None."""
    if not len(obj.uv):
        return None
    xy = obj.vertices[obj.faces[:, :, 0].ravel(), :2]
    design = np.column_stack((xy, np.ones(len(xy))))
    uv = obj.uv[obj.faces[:, :, 1].ravel()]
    coefficients = np.linalg.lstsq(design, uv, rcond=None)[0]
    return coefficients if np.max(abs(design @ coefficients - uv)) < 1e-5 else None


def corner_normals(vertices, faces, crease_deg=75.0):
    """Return unit normals and per-corner indices computed from the LOD geometry.

    A corner averages (area weighted) the faces around its vertex that lie within
    the crease angle of its own face, so thin shells keep outward normals.
    """
    t = vertices[faces]
    area = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    length = np.linalg.norm(area, axis=1)[:, None]
    unit = np.divide(area, length, out=np.tile((0., 0., 1.), (len(area), 1)), where=length > 1e-15)
    corners = faces.ravel()
    order = np.argsort(corners, kind='stable')
    groups = np.split(order, np.flatnonzero(np.diff(corners[order])) + 1)
    normals, index = [], np.zeros(len(corners), dtype=int)
    limit = np.cos(np.radians(crease_deg))
    for group in groups:
        ids = group // 3
        total = (unit[ids] @ unit[ids].T >= limit).astype(float) @ area[ids]
        size = np.linalg.norm(total, axis=1)[:, None]
        total = np.where(size > 1e-15, total / np.maximum(size, 1e-15), unit[ids])
        values, inverse = np.unique(total.round(6), axis=0, return_inverse=True)
        index[group] = len(normals) + inverse.ravel()
        normals.extend(values / np.linalg.norm(values, axis=1)[:, None])
    return np.asarray(normals), index.reshape(-1, 3)


def transfer_uv(obj, source, vertices):
    """Interpolate UVs at the closest source surface point of each LOD vertex."""
    from trimesh.triangles import points_to_barycentric
    triangles = obj.vertices[source[:, :, 0]]
    projected, ids, _ = project(triangles, vertices)
    with np.errstate(divide='ignore', invalid='ignore'):
        weights = points_to_barycentric(triangles[ids], projected)
    # Degenerate source triangles have no barycentric frame: take one corner.
    weights[~np.isfinite(weights).all(axis=1)] = (1, 0, 0)
    return np.einsum('ij,ijk->ik', weights, obj.uv[source[ids, :, 1]])


def simplify(obj, target):
    chart = planar_uv(obj)
    parts = []
    # Preserve material boundaries by processing consecutive material runs.
    starts = [0] + [i for i in range(1, len(obj.faces)) if obj.materials[i] != obj.materials[i-1]] + [len(obj.faces)]
    for a, b in zip(starts, starts[1:]):
        source = obj.faces[a:b]
        used, faces = np.unique(source[:, :, 0], return_inverse=True)
        vertices, faces = decimate(obj.vertices[used], faces.reshape(-1, 3),
                                   max(1, round(target * (b-a) / len(obj.faces))))
        uv, normals = obj.uv[:0], obj.normals[:0]
        uv_index = normal_index = np.full_like(faces, -1)
        if len(obj.uv):
            uv = (np.column_stack((vertices[:, :2], np.ones(len(vertices)))) @ chart
                  if chart is not None else transfer_uv(obj, source, vertices))
            uv_index = faces
        if len(obj.normals):
            normals, normal_index = corner_normals(vertices, faces)
        indexed = np.stack([faces, uv_index, normal_index], axis=2)
        parts.append(Obj(vertices, uv, normals, indexed, [obj.materials[a]] * len(faces), []))
    offsets = np.zeros(3, dtype=int)
    indexed = []
    for part in parts:
        indexed.append(np.where(part.faces >= 0, part.faces + offsets, -1))
        offsets += [len(part.vertices), len(part.uv), len(part.normals)]
    return Obj(*(np.concatenate([getattr(p, name) for p in parts]) for name in ('vertices', 'uv', 'normals')),
               np.concatenate(indexed), sum((p.materials for p in parts), []), obj.libraries)


def surface_error(original, lod, samples=2048):
    """Deterministic bidirectional area-weighted surface samples, not Hausdorff bounds."""
    rng = np.random.default_rng(7)
    distances = []
    for source, target in ((original, lod), (lod, original)):
        tri = source.vertices[source.faces[:, :, 0]]
        areas = np.linalg.norm(np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]), axis=1)
        selected = tri[rng.choice(len(tri), samples, p=areas/areas.sum())]
        uv = rng.random((samples, 2))
        uv[uv.sum(axis=1) > 1] = 1 - uv[uv.sum(axis=1) > 1]
        points = selected[:, 0] + uv[:, :1]*(selected[:, 1]-selected[:, 0]) + uv[:, 1:]*(selected[:, 2]-selected[:, 0])
        distances.extend(project(target.vertices[target.faces[:, :, 0]], points)[2])
    diagonal = np.linalg.norm(np.ptp(original.vertices, axis=0))
    return dict(sample_mean_m=float(np.mean(distances)), sample_max_m=float(np.max(distances)),
                bbox_diagonal_m=float(diagonal), sample_max_relative=float(np.max(distances)/diagonal))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=ROOT)
    args = parser.parse_args()
    report = []
    for name in ('rocks', 'seabed'):
        path = args.root / 'meshes' / 'terrain' / (name + '.obj')
        original = read_obj(path)
        target = round(len(original.faces) * .25)
        if name == 'seabed':
            target = min(target, 20000)
        lod = simplify(original, target)
        output = path.with_name(path.stem + '_lod1.obj')
        write_obj(output, lod)
        check = read_obj(output)
        assert len(check.uv) == len(lod.uv) and len(check.normals) == len(lod.normals)
        row = dict(source=str(path.relative_to(args.root)), output=str(output.relative_to(args.root)),
                   source_sha256=sha256(path.read_bytes()).hexdigest(),
                   output_sha256=sha256(output.read_bytes()).hexdigest(),
                   original_faces=len(original.faces), target_faces=target, faces=len(lod.faces),
                   original_bytes=path.stat().st_size, bytes=output.stat().st_size,
                   uv_count=len(check.uv), normal_count=len(check.normals), **surface_error(original, lod))
        report.append(row)
        print(json.dumps(row), flush=True)
    (args.root / 'lod_report.json').write_text(json.dumps(report, indent=2) + '\n')


if __name__ == '__main__':
    main()
