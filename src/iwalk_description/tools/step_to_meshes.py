#!/usr/bin/env python3
"""Build the iWalk body meshes from the CAD assembly (i-walk_Heavy.step).

Writes two binary STL files, already in the base_link frame and in metres, so the
URDF uses them with origin 0 and scale 1 (no hand-tuned mesh offsets):

  meshes/iwalk_body_visual.stl     solids larger than --visual-min-part, OCC tessellation
  meshes/iwalk_body_collision.stl  solids larger than --collision-min-part (frame, plates, mast,
                                   handles, monitor, ...), coarser OCC tessellation

and prints the numbers that the URDF and experiment.yaml must agree with.

Frames (measured on the STEP, see README "Robot model"):
  CAD: Y up, X towards the front (camera mast), Z lateral, unit metre in the file
       (OpenCASCADE returns millimetres).
  base_link: midpoint of the rear (driven) axle, x forward, y left, z up,
       0.095 m above the floor (= rear wheel radius).

Usage (needs `pip install cadquery-ocp numpy scipy`):
  python3 tools/step_to_meshes.py i-walk_Heavy.step meshes/
"""
import argparse
import hashlib
import struct
from pathlib import Path

import numpy as np

# CAD reference geometry (mm, CAD frame), measured on i-walk_Heavy.step
# sha256 eee20d4cbfe791dc47a282a4cd0a24f1b3892cfddf76305757bbd06870b92dfb:
#   rear wheel: least-squares circle on the tyre rim, centre (x, y) = (168.5, 151.4), r = 94.9
#   rear tyres: z in [-50, -10] and [470, 530]  -> lateral centre z = 240
#   frame side plates z in [-5, 0] and [480, 485] -> same centre z = 240
REAR_AXLE_CAD_MM = np.array([168.5, 151.4, 240.0])
EXPECTED_SHA256 = 'eee20d4cbfe791dc47a282a4cd0a24f1b3892cfddf76305757bbd06870b92dfb'


def cad_to_base_link(p_mm):
    """CAD (x fwd, y up, z lateral) mm -> base_link (x fwd, y left, z up) m."""
    d = (p_mm - REAR_AXLE_CAD_MM) * 1e-3
    # right-handed: y_left = z_up x x_fwd = y_cad x x_cad = -z_cad
    return np.stack([d[..., 0], -d[..., 2], d[..., 1]], axis=-1)


def load_shape(step_path):
    from OCP.STEPControl import STEPControl_Reader
    from OCP.IFSelect import IFSelect_RetDone
    reader = STEPControl_Reader()
    if reader.ReadFile(str(step_path)) != IFSelect_RetDone:
        raise SystemExit(f'cannot read {step_path}')
    reader.TransferRoots()
    return reader.OneShape()


def tessellate(shape, linear_deflection_mm, angular_deflection):
    """Triangles per solid. OCC tessellation vertices lie on the exact CAD surface, so the
    mesh never extends beyond the CAD part (chords only cut slightly inside curved faces)."""
    from OCP.BRepTools import BRepTools
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_SOLID, TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopoDS import TopoDS
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopLoc import TopLoc_Location

    BRepTools.Clean_s(shape)
    BRepMesh_IncrementalMesh(shape, linear_deflection_mm, False, angular_deflection, True)
    solids = []
    solid_it = TopExp_Explorer(shape, TopAbs_SOLID)
    while solid_it.More():
        tris = []
        face_it = TopExp_Explorer(solid_it.Current(), TopAbs_FACE)
        while face_it.More():
            face = TopoDS.Face(face_it.Current())
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, loc)
            if tri is not None:
                tf = loc.Transformation()
                nodes = np.array([tri.Node(i).Transformed(tf).Coord() for i in range(1, tri.NbNodes() + 1)])
                idx = np.array([tri.Triangle(i).Get() for i in range(1, tri.NbTriangles() + 1)]) - 1
                if face.Orientation() == TopAbs_REVERSED:
                    idx = idx[:, [0, 2, 1]]
                tris.append(nodes[idx])
            face_it.Next()
        if tris:
            solids.append(np.concatenate(tris))
        solid_it.Next()
    return solids


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    norm = np.linalg.norm(n, axis=1, keepdims=True)
    n = np.divide(n, norm, out=np.zeros_like(n), where=norm > 0)
    rec = np.zeros(len(tris), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    rec['n'], rec['v'] = n, tris
    with open(path, 'wb') as fh:
        fh.write(b'iwalk body from i-walk_Heavy.step, base_link frame, metres'.ljust(80, b' '))
        fh.write(struct.pack('<I', len(tris)))
        fh.write(rec.tobytes())


def deviation(reference, simplified):
    """Max/95th distance from sampled reference vertices to simplified vertices (upper bound)."""
    from scipy.spatial import cKDTree
    ref = reference.reshape(-1, 3)
    rng = np.random.default_rng(0)
    ref = ref[rng.choice(len(ref), min(len(ref), 200000), replace=False)]
    d, _ = cKDTree(simplified.reshape(-1, 3)).query(ref)
    return float(d.max()), float(np.percentile(d, 95))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('step')
    ap.add_argument('out_dir')
    ap.add_argument('--visual-deflection', type=float, default=2.0, help='mm, OCC linear deflection')
    ap.add_argument('--collision-deflection', type=float, default=8.0, help='mm, OCC linear deflection')
    ap.add_argument('--visual-min-part', type=float, default=0.03,
                    help='visual mesh keeps solids whose bounding-box diagonal is at least this (m)')
    ap.add_argument('--collision-min-part', type=float, default=0.10,
                    help='collision mesh keeps solids whose bounding-box diagonal is at least this (m)')
    args = ap.parse_args()

    digest = hashlib.sha256(Path(args.step).read_bytes()).hexdigest()
    if digest != EXPECTED_SHA256:
        raise SystemExit(f'{args.step}: sha256 {digest} is not the measured STEP; re-measure REAR_AXLE_CAD_MM')

    shape = load_shape(args.step)
    solids = [cad_to_base_link(s) for s in tessellate(shape, 0.5, 0.3)]
    full = np.concatenate(solids)
    height = full[..., 2].max() - full[..., 2].min()
    if not 1.0 < height < 2.0:
        raise SystemExit(f'unexpected robot height {height:.3f} m: unit conversion is wrong')

    diag = [np.linalg.norm(s.reshape(-1, 3).max(0) - s.reshape(-1, 3).min(0)) for s in solids]
    big = [s for s, d in zip(solids, diag) if d >= args.collision_min_part]
    fine = [cad_to_base_link(s) for s in tessellate(shape, args.visual_deflection, 0.5)]
    coarse = [cad_to_base_link(s) for s in tessellate(shape, args.collision_deflection, 0.8)]
    if not len(fine) == len(coarse) == len(solids):
        raise SystemExit('solid count changed between tessellations')
    visual = np.concatenate([s for s, d in zip(fine, diag) if d >= args.visual_min_part])
    collision = np.concatenate([s for s, d in zip(coarse, diag) if d >= args.collision_min_part])
    # The planner footprint is the planar bounding box of these meshes (prepare_scene.py), so
    # dropping small parts must not change the robot's extents.
    for name, mesh in (('visual', visual), ('collision', collision)):
        p = mesh.reshape(-1, 3)
        q = full.reshape(-1, 3)
        gap = np.abs(np.r_[p.min(0) - q.min(0), p.max(0) - q.max(0)])
        if gap[[0, 1, 3, 4]].max() > 0.002 or p[:, 2].min() < q[:, 2].min() - 1e-6:
            raise SystemExit(f'{name} mesh extents differ from the full model: {gap.round(4)}')

    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    write_stl(out / 'iwalk_body_visual.stl', visual)
    write_stl(out / 'iwalk_body_collision.stl', collision)

    for name, mesh in (('full tessellation', full), ('visual', visual), ('collision', collision)):
        p = mesh.reshape(-1, 3)
        print(f'{name:18s} triangles {len(mesh):8d}  min {p.min(0).round(4)}  max {p.max(0).round(4)}')
    print('visual    deviation max/p95 (m): %.4f / %.4f' % deviation(full, visual))
    print('collision deviation max/p95 (m): %.4f / %.4f (vs kept solids)' % deviation(np.concatenate(big), collision))
    print(f'solids: {len(solids)}, kept for visual: {sum(d >= args.visual_min_part for d in diag)}, '
          f'kept for collision: {len(big)}')


if __name__ == '__main__':
    main()
