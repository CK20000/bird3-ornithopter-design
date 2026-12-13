#!/usr/bin/env python3
"""Try the gmsh of the FreeCAD package on B-rep files with several settings and say what comes out.

A diagnostic for the finite-element tests of the connectors (tools/freecad/connector_fea.py): when a part gets no
mesh, export it (and its split variants) to build/fea/probe/ and run

    python tools/mesh_probe.py KitConnector_NA_L_split.brep:0.47 KitConnector_NA_L_nosplit.brep:0.47 [--algorithm 6]

Per file: exit code of gmsh, its warnings and errors, the number of tetrahedra, the smallest element volume and edge
and the number of 10-node tetrahedra whose Jacobian is not positive at an integration point (CalculiX rejects
those).  One line per run goes to build/fea/probe/probe.log as soon as the run has finished.
"""
from __future__ import annotations

import argparse
import os
import re
import subprocess
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PROBE = ROOT / "build/fea/probe"
GMSH = r"D:\FreeCAD\bin\gmsh.exe"
RUNTIME = ROOT / ".tools/gmsh_runtime"          # libomp140.x86_64.dll for gmsh.exe (development log 26)
GAUSS_A, GAUSS_B = 0.58541020, 0.13819660
GAUSS = [(GAUSS_B, GAUSS_B, GAUSS_B), (GAUSS_A, GAUSS_B, GAUSS_B), (GAUSS_B, GAUSS_A, GAUSS_B), (GAUSS_B, GAUSS_B, GAUSS_A)]


def tet10_gradients(xi, eta, zeta):
    """dN/d(xi, eta, zeta) of the ten shape functions: corners 1-4, then the mid-sides 1-2, 2-3, 1-3, 1-4, 2-4, 3-4."""
    l1 = 1.0 - xi - eta - zeta
    grad = np.zeros((10, 3))
    grad[0] = [-(4 * l1 - 1)] * 3
    grad[1] = [4 * xi - 1, 0, 0]
    grad[2] = [0, 4 * eta - 1, 0]
    grad[3] = [0, 0, 4 * zeta - 1]
    grad[4] = [4 * (l1 - xi), -4 * xi, -4 * xi]
    grad[5] = [4 * eta, 4 * xi, 0]
    grad[6] = [-4 * eta, 4 * (l1 - eta), -4 * eta]
    grad[7] = [-4 * zeta, -4 * zeta, 4 * (l1 - zeta)]
    grad[8] = [4 * zeta, 0, 4 * xi]
    grad[9] = [0, 4 * zeta, 4 * eta]
    return grad


def jacobians(coords):
    """Jacobian determinant of every 10-node tetrahedron (elements, 10, 3) at its four integration points."""
    out = np.zeros((len(coords), len(GAUSS)))
    for g, point in enumerate(GAUSS):
        out[:, g] = np.linalg.det(np.einsum("eni,nj->eij", coords, tet10_gradients(*point)))
    return out


def read_msh_tets(path):
    """Coordinates of the 10-node tetrahedra of a gmsh 2.2 ASCII mesh: (elements, 10, 3) in the CalculiX order."""
    lines = Path(path).read_text().split("\n")
    i = lines.index("$Nodes")
    count = int(lines[i + 1])
    ids = np.zeros(count, int)
    xyz = np.zeros((count, 3))
    for k, line in enumerate(lines[i + 2:i + 2 + count]):
        parts = line.split()
        ids[k] = int(parts[0])
        xyz[k] = [float(v) for v in parts[1:4]]
    j = lines.index("$Elements")
    count = int(lines[j + 1])
    tets = []
    for line in lines[j + 2:j + 2 + count]:
        parts = line.split()
        if int(parts[1]) == 11:
            tets.append([int(v) for v in parts[3 + int(parts[2]):]])
    if not tets:
        return np.zeros((0, 10, 3)), len(ids)
    lookup = np.zeros(ids.max() + 1, int)
    lookup[ids] = np.arange(len(ids))
    conn = lookup[np.array(tets)]
    conn = conn[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]        # gmsh: ... 8 = 3-4, 9 = 2-4; CalculiX: 9 = 2-4, 10 = 3-4
    return xyz[conn], len(ids)


def probe(brep, size, algorithm=2, netgen=True, heal=False, timeout=400):
    geo, out = PROBE / "probe.geo", PROBE / "probe.msh"
    if out.exists():
        out.unlink()
    lines = ["General.NumThreads = 4;", "General.Terminal = 1;"]
    if heal:
        lines += ["Geometry.OCCFixDegenerated = 1;", "Geometry.OCCFixSmallEdges = 1;", "Geometry.OCCFixSmallFaces = 1;",
                  "Geometry.Tolerance = 1e-3;"]
    lines += [f'Merge "{brep}";', f"Mesh.CharacteristicLengthMax = {size};",
              f"Mesh.CharacteristicLengthMin = {min(0.15, size / 3.0)};", "Mesh.MeshSizeFromCurvature = 14;",
              "Mesh.ElementOrder = 2;", "Mesh.SecondOrderLinear = 1;", "Mesh.Optimize = 1;",
              f"Mesh.OptimizeNetgen = {1 if netgen else 0};", "Mesh.HighOrderOptimize = 0;",
              f"Mesh.Algorithm = {algorithm};", "Mesh.Algorithm3D = 1;", "Mesh 3;", "Coherence Mesh;",
              "Mesh.MshFileVersion = 2.2;", "Mesh.SaveAll = 1;", f'Save "{out.name}";']
    geo.write_text("\n".join(lines) + "\n")
    environment = dict(os.environ, KMP_DUPLICATE_LIB_OK="TRUE")
    environment["PATH"] = str(RUNTIME) + os.pathsep + environment.get("PATH", "")
    started = time.time()
    try:
        done = subprocess.run([GMSH, "-", str(geo)], cwd=PROBE, env=environment, capture_output=True, text=True, timeout=timeout)
        text, code = done.stdout + done.stderr, done.returncode
    except subprocess.TimeoutExpired:
        text, code = "", "timeout"
    problems = sorted({re.sub(r"\d+", "#", line.strip())[:80] for line in text.splitlines()
                       if ("Warning" in line or "Error" in line) and "Unknown element type" not in line})
    result = {"file": brep, "size": size, "algorithm": algorithm, "netgen": netgen, "heal": heal, "exit": code,
              "seconds": round(time.time() - started, 1), "problems": problems[:5]}
    if out.exists():
        coords, node_count = read_msh_tets(out)
        result.update(nodes=node_count, tets=len(coords))
        if len(coords):
            a, b, c, d = coords[:, 0], coords[:, 1], coords[:, 2], coords[:, 3]
            volume = np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a)) / 6.0
            edges = np.stack([np.linalg.norm(coords[:, i] - coords[:, j], axis=1)
                              for i, j in ((0, 1), (1, 2), (0, 2), (0, 3), (1, 3), (2, 3))])
            result.update(min_volume=float(volume.min()), min_edge=float(edges.min()),
                          rejected_by_ccx=int((jacobians(coords).min(axis=1) <= 0.0).sum()))
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", nargs="+", help="file.brep:size [mm] in build/fea/probe/")
    parser.add_argument("--algorithm", type=int, nargs="+", default=[2], help="gmsh 2D algorithms to try (2, 6, 1, 5)")
    parser.add_argument("--no-netgen", action="store_true", help="without the Netgen optimiser")
    parser.add_argument("--heal", action="store_true", help="with the OpenCASCADE healing options of gmsh")
    parser.add_argument("--timeout", type=float, default=150.0, help="stop a gmsh run after this many seconds")
    args = parser.parse_args()
    log = PROBE / "probe.log"
    for item in args.files:
        name, _, size = item.partition(":")
        for algorithm in args.algorithm:
            result = probe(name, float(size or 0.6), algorithm, not args.no_netgen, args.heal, args.timeout)
            line = time.strftime("%H:%M:%S ") + ", ".join(f"{key} {value}" for key, value in result.items())
            print(line, flush=True)
            with open(log, "a", encoding="utf-8") as handle:
                handle.write(line + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
