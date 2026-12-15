# FreeCAD macro (headless): finite-element tests of the printed connectors of the bird3 frame kit.
#
#     D:\FreeCAD\bin\FreeCADCmd.exe tools\freecad\connector_fea.py
#
# Environment (all optional):
#     FEA_PARTS   comma-separated part names (KitConnector_C71_B, plain_C71_B, ...); default: every part in
#                 build/fea/connectors/manifest.json
#     FEA_KEEP    comma-separated part names whose analysis stays in the saved FreeCAD document
#     FEA_SIZE    largest element edge [mm] (default: from the volume of the part, 0.45 ... 0.9)
#
# Inputs:  build/fea/connectors/*.brep        the parts as they are in cad/bird3_airframe.FCStd (and "plain_*": the
#                                             same node as plain sleeves on a ball, the design before the blends)
#          results/fea/connector_loads.json   forces and moments of every rod on its connector, per load case
#                                             (tools/connector_loads.py, from the frame analysis)
#          results/generative/frame_kit/frame_kit.json   the sockets of every node
# Outputs: results/fea/connectors.json        per part: mesh, peak stresses, where, allowables, margins
#          cad/fea/bird3_fea_connectors.FCStd the analyses named in FEA_KEEP with mesh, loads and results (FEM
#                                             workbench objects: open it in FreeCAD to look at the stress plots)
#          build/fea/run/<part>/              CalculiX input and output of every run
#
# The model of one part (FEM workbench, CalculiX):
#   * material PA12 (MJF / SLS): E 1700 MPa, Poisson 0.40;  second-order tetrahedra (gmsh)
#   * the bore of every socket is a rigid body (the carbon rod glued into it is 65 times stiffer than the nylon)
#     whose reference point is the node point of the connector; the force and the moment of the rod are applied
#     there - all rods of the governing load case at once, so the part is loaded as in the frame;
#   * the seat of a longeron tube in a cup (rear yoke, anchor connector) is loaded in the same way with the end
#     load of the tube; the passage of the torsion bar behind it is left free (the bar does not touch it);
#   * support: the holes of the mount where the part has one (bolt and insert holes, the tube bore of a collar,
#     the axle bore of the tail hub); a free node is held by the bore of its least loaded socket (the loads of
#     the other rods are in equilibrium with it);
#   * load case: the governing one of the part from tools/connector_loads.py - a flight, rare or abnormal case of
#     the frame, or "handling 10 N" on a connector for the cage round the gearbox;
#   * "pure bending" runs (suffix _M100): 100 N mm on the governing socket alone, the other bores fixed - the
#     stress concentration of the sleeve root against the beam formula.
# Peak stresses are reported twice: anywhere in the part, and "outside" = away from the rigid bores (a rigid
# insert ends in a stress singularity at the mouth of its bore; the sleeve root and the blends are outside).
import json
import math
import os
import subprocess
import sys
import time
import traceback

import FreeCAD as App
import Fem
import ObjectsFem
import Part

ROOT = "D:/vector/ornithopter-v4/ornithopter-v3"
CCX = "D:/FreeCAD/bin/ccx.exe"
PA12 = {"E_MPa": 1700.0, "nu": 0.40, "rho_kg_m3": 1010.0}
ALLOWABLE = {"flight": 12.0, "rare": 24.0, "abnormal": 32.0}       # as in tools/frame_kit.py (fatigue / rare / abnormal)
V = App.Vector
LOG = ROOT + "/build/fea/connector_fea.log"
FREE_BORES = (2.2,)            # radii of holes nothing bears on: the passage of the torsion bar behind a tube seat
GMSH_SECONDS = 150             # a mesher run that takes longer is stopped (gmsh can hang on a face it cannot mesh)
# How the part is cut before meshing, tried in this order (FAILURES.md 27, 40, 44): by two planes through its node
# point, not at all, by two planes beside the node point.
SPLITS = (("node", V(0, 0, 0)), ("none", None), ("offset", V(0.0, 0.37, 0.23)))
# element size factor, Netgen optimiser, 2D algorithm of gmsh ("Automatic" hangs on a few faces of the blended
# knees that "Frontal" meshes in seconds: tools/mesh_probe.py, FAILURES.md 44)
MESH_SETTINGS = ((1.0, True, "Automatic"), (1.0, True, "Frontal"), (0.93, False, "Frontal"))
MESH_VOLUME_TOLERANCE = 0.01   # the mesh must have the volume of the part: gmsh can skip pieces of a cut part


def log(message):
    with open(LOG, "a", encoding="utf-8") as handle:
        handle.write(time.strftime("%H:%M:%S ") + message + "\n")


def cylinder_faces(shape):
    """[(face name, radius, point on the axis, axis direction, face)] of every cylindrical face that is a HOLE
    (the material is outside the cylinder: the outward normal of the face points at the axis)."""
    rows = []
    for index, face in enumerate(shape.Faces):
        surface = face.Surface
        if surface.TypeId != "Part::GeomCylinder":
            continue
        axis = V(surface.Axis)
        axis.normalize()
        u0, u1, v0, v1 = face.ParameterRange
        u, v = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
        position = face.valueAt(u, v)
        offset = position - V(surface.Center)
        radial = offset - axis * offset.dot(axis)
        if face.normalAt(u, v).dot(radial) < 0.0:
            rows.append((f"Face{index + 1}", surface.Radius, V(surface.Center), axis, face))
    return rows


def full_bores(cylinders, least_radius=0.9, most_radius=3.4, coverage=300.0):
    """Names of the concave cylindrical faces that together go (nearly) all the way round their axis: bolt, insert,
    tube and cup bores.  A concave fillet is a cylinder too, but covers a quarter turn or less."""
    groups = {}
    for name, radius, centre, axis, face in cylinders:
        if not least_radius <= radius <= most_radius:
            continue
        direction = axis if (axis.x, axis.y, axis.z) > (-axis.x, -axis.y, -axis.z) else axis * -1.0
        foot = centre - direction * centre.dot(direction)            # the point of the axis nearest the origin
        key = (round(radius, 2), round(direction.x, 3), round(direction.y, 3), round(direction.z, 3),
               round(foot.x, 1), round(foot.y, 1), round(foot.z, 1))
        groups.setdefault(key, []).append((name, face, direction, foot))
    names = []
    for members in groups.values():
        direction, foot = members[0][2], members[0][3]
        helper = V(0, 0, 1) if abs(direction.z) < 0.9 else V(1, 0, 0)
        e1 = direction.cross(helper)
        e1.normalize()
        e2 = direction.cross(e1)
        bins = set()
        for name, face, _, _ in members:
            u0, u1, v0, v1 = face.ParameterRange
            steps = max(12, int(math.degrees(abs(u1 - u0)) / 8.0) + 1)        # a point every 8 deg or closer
            for i in range(steps + 1):
                for j in range(3):
                    position = face.valueAt(u0 + (u1 - u0) * i / steps, v0 + (v1 - v0) * (j + 0.5) / 3.0)
                    offset = position - foot
                    bins.add(int(math.degrees(math.atan2(offset.dot(e2), offset.dot(e1))) % 360.0 // 20.0))
        if len(bins) * 20.0 >= coverage:
            names += [name for name, _, _, _ in members]
    return names


def split_for_meshing(shape, point):
    """The part cut by planes through `point` into a compound solid.  gmsh cannot mesh a closed (periodic) face
    that carries a dangling edge or a pole - the blended nodes have such faces; cut in halves and quarters, every
    face has an ordinary boundary.  The pieces share their cut faces: one conforming mesh.  point None: no cut."""
    if point is None:
        return shape
    pieces = shape
    for normal in (V(0, 1, 0), V(0, 0, 1)):
        helper = V(1, 0, 0)
        side = normal.cross(helper)
        corner = point - helper * 60.0 - side * 60.0
        plane = Part.Face(Part.makePolygon([corner, corner + helper * 120.0, corner + helper * 120.0 + side * 120.0,
                                            corner + side * 120.0, corner]))
        pieces = pieces.generalFuse([plane])[0]
    solids = pieces.Solids
    if abs(sum(s.Volume for s in solids) - shape.Volume) > 1.0e-3 * shape.Volume:
        raise RuntimeError("the split for meshing lost volume")
    return Part.CompSolid(solids) if len(solids) > 1 else solids[0]


def socket_faces(cylinders, point, direction, radius, start, depth):
    """Names of the faces of one bore: cylinders of the bore radius on the line through `point` along `direction`."""
    names = []
    for name, r, centre, axis, face in cylinders:
        if abs(r - radius) > 0.02 or abs(abs(axis.dot(direction)) - 1.0) > 1.0e-4:
            continue
        offset = centre - point
        if (offset - direction * offset.dot(direction)).Length > 0.05:
            continue
        along = (face.CenterOfMass - point).dot(direction)
        if start - 0.5 <= along <= start + depth + 0.5:
            names.append(name)
    return names


def gmsh_runtime():
    """gmsh.exe of this FreeCAD package needs libomp140.x86_64.dll (the OpenMP runtime of Visual Studio), which is
    not in the package.  FreeCAD's own libomp.dll exports every function gmsh imports from it: a copy under that
    name in a folder of this project is put on the PATH of the mesher (the FreeCAD installation is not touched)."""
    import shutil
    folder = ROOT + "/.tools/gmsh_runtime"
    target = folder + "/libomp140.x86_64.dll"
    if not os.path.exists(target):
        os.makedirs(folder, exist_ok=True)
        shutil.copyfile("D:/FreeCAD/bin/libomp.dll", target)
    if folder.replace("/", os.sep) not in os.environ.get("PATH", ""):
        os.environ["PATH"] = folder.replace("/", os.sep) + os.pathsep + os.environ.get("PATH", "")
    os.environ["KMP_DUPLICATE_LIB_OK"] = "TRUE"


def run_gmsh(mesh_obj):
    from femmesh.gmshtools import GmshTools
    gmsh_runtime()
    tools = GmshTools(mesh_obj)
    tools.error = False
    tools.load_properties()
    tools.update_mesh_data()
    tools.get_tmp_file_paths()
    tools.get_gmsh_command()
    tools.write_gmsh_input_files()
    try:
        done = subprocess.run([tools.gmsh_bin, "-", tools.model_file], capture_output=True, text=True, timeout=GMSH_SECONDS)
    except subprocess.TimeoutExpired:
        raise RuntimeError(f"gmsh did not finish in {GMSH_SECONDS} s")
    message = "\n".join(line for line in (done.stdout + done.stderr).splitlines()
                        if ("Warning" in line or "Error" in line) and "Unknown element type" not in line)
    if not os.path.exists(tools.temp_file_mesh):
        raise RuntimeError(f"gmsh wrote no mesh (exit {done.returncode}); its messages: {message[:400]!r}")
    tools.read_and_set_new_mesh()
    return message


def tet10_gradients(xi, eta, zeta):
    """dN/d(xi, eta, zeta) of the ten shape functions of the CalculiX C3D10 element."""
    import numpy as np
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


def drop_collapsed_elements(inp_path):
    """Check a CalculiX input file before the solver runs.  Removes the tetrahedra the solver would stop at:
    elements of zero volume (two corners on one point, where two vertices of the part are micrometres apart) and
    slivers whose Jacobian is not positive at an integration point (edges of 0.0002 mm on which the mid-side node
    is not in the middle: seven of 60 928 on the front yoke, each below 5e-6 mm^3; FAILURES.md 32, 46).  What is
    removed is a film thinner than a micrometre whose corner nodes stay shared by its neighbours.
    Returns {"removed": their number, "volume": the volume of the remaining mesh [mm^3], "loose": {node set: number
    of its nodes that belong to no element}} - gmsh can leave whole pieces of a cut part without tetrahedra and
    still write a mesh; a support or a load on such nodes holds nothing (FAILURES.md 51)."""
    import numpy as np
    a_, b_ = 0.58541020, 0.13819660
    gauss = [(b_, b_, b_), (a_, b_, b_), (b_, a_, b_), (b_, b_, a_)]
    with open(inp_path) as handle:
        lines = handle.readlines()
    nodes = {}
    section = None
    element_lines = []                           # (first line index, last line index, node ids)
    node_sets = {}
    current_set = None
    pending = None
    for index, line in enumerate(lines):
        if line.startswith("*"):
            upper = line.upper().replace(" ", "")
            section = "node" if upper.startswith("*NODE,NSET=NALL") else "tet10" if upper.startswith("*ELEMENT,TYPE=C3D10") \
                else "nset" if upper.startswith("*NSET,NSET=") else None
            if section == "nset":
                current_set = line.split("=")[-1].strip()
                node_sets[current_set] = []
            pending = None
            continue
        if section == "node":
            parts = line.split(",")
            if len(parts) >= 4:
                nodes[int(parts[0])] = (float(parts[1]), float(parts[2]), float(parts[3]))
        elif section == "nset":
            node_sets[current_set] += [int(p) for p in line.split(",") if p.strip()]
        elif section == "tet10":
            parts = [p for p in line.split(",") if p.strip()]
            if pending is not None:
                first, parts = pending[0], pending[1] + parts
                pending = None
            else:
                first = index
            if len(parts) < 11:
                pending = (first, parts)
                continue
            element_lines.append((first, index, [int(p) for p in parts[1:11]]))
    if not element_lines:
        return {"removed": 0, "volume": 0.0, "loose": {}}
    coords = np.array([[nodes[n] for n in ids] for _, _, ids in element_lines])
    worst = np.full(len(coords), np.inf)
    for point in gauss:
        worst = np.minimum(worst, np.linalg.det(np.einsum("eni,nj->eij", coords, tet10_gradients(*point))))
    a, b, c, d = coords[:, 0], coords[:, 1], coords[:, 2], coords[:, 3]
    volume = np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a)) / 6.0
    bad = (worst <= 0.0) | (np.abs(volume) < 1.0e-9)
    used = set()
    for keep, (_, _, ids) in zip(~bad, element_lines):
        if keep:
            used.update(ids)
    loose = {}
    for name, members in node_sets.items():
        if name.endswith(("RefNode", "RotNode")):
            continue                              # the reference nodes of the rigid bores are no mesh nodes
        count = sum(1 for n in members if n in nodes and n not in used)
        if count:
            loose[name] = count
    report = {"removed": int(bad.sum()), "volume": float(np.abs(volume[~bad]).sum()), "loose": loose}
    if report["removed"]:
        skip = set()
        for k in np.where(bad)[0]:
            skip.update(range(element_lines[k][0], element_lines[k][1] + 1))
        with open(inp_path, "w") as handle:
            handle.writelines(line for index, line in enumerate(lines) if index not in skip)
    return report


def quantity(value, unit):
    return App.Units.Quantity(f"{value:.9g} {unit}")


def analyse(doc, part_name, shape, node_sockets, loads, case_class, size, tag="", netgen=True, algorithm="Automatic"):
    """One analysis.  node_sockets: [(node name, node point, [(socket name, face names, direction, radius)])];
    loads: {(node, socket): (F, M)} - a socket without an entry is fixed when `fix_unloaded`.  Returns a dict."""
    label = part_name + tag
    feature = doc.addObject("Part::Feature", "Part_" + label)
    feature.Shape = shape
    analysis = ObjectsFem.makeAnalysis(doc, name="Analysis_" + label)
    solver = ObjectsFem.makeSolverCalculiXCcxTools(doc, name="Solver_" + label)
    solver.AnalysisType = "static"
    solver.GeometricalNonlinearity = False       # booleans in FreeCAD 26 (enumerations "linear" in 0.21 / 1.0)
    solver.MaterialNonlinearity = False
    analysis.addObject(solver)
    material = ObjectsFem.makeMaterialSolid(doc, name="PA12_" + label)
    material.Material = {"Name": "PA12 (MJF / SLS)", "YoungsModulus": f"{PA12['E_MPa']} MPa",
                         "PoissonRatio": str(PA12["nu"]), "Density": f"{PA12['rho_kg_m3']} kg/m^3"}
    analysis.addObject(material)

    fixed_faces, rigid_sets = [], []
    for node_name, point, sockets in node_sockets:
        for socket_name, faces, direction, radius in sockets:
            if (node_name, socket_name) in loads:
                rigid_sets.append((node_name, socket_name, point, faces, loads[(node_name, socket_name)]))
            else:
                fixed_faces += faces
    fixed = ObjectsFem.makeConstraintFixed(doc, name="Fixed_" + label)
    fixed.References = [(feature, name) for name in sorted(set(fixed_faces))]
    analysis.addObject(fixed)
    for node_name, socket_name, point, faces, (force, moment) in rigid_sets:
        body = ObjectsFem.makeConstraintRigidBody(doc, name=f"Rod_{node_name}_{socket_name}_{label}"[:60])
        body.References = [(feature, name) for name in faces]
        body.ReferenceNode = point
        for axis, f_value, m_value in zip("XYZ", force, moment):
            setattr(body, "TranslationalMode" + axis, "Load")
            setattr(body, "RotationalMode" + axis, "Load")
            setattr(body, "Force" + axis, quantity(f_value, "N"))
            setattr(body, "Moment" + axis, quantity(m_value, "N*mm"))
        analysis.addObject(body)

    mesh = ObjectsFem.makeMeshGmsh(doc, name="Mesh_" + label)
    mesh.Shape = feature
    mesh.CharacteristicLengthMax = size
    mesh.CharacteristicLengthMin = min(0.15, size / 3.0)
    mesh.ElementOrder = "2nd"
    mesh.SecondOrderLinear = True                # straight-sided: curved tetrahedra came out inverted (FAILURES.md 28)
    if "MeshSizeFromCurvature" in mesh.PropertiesList:
        mesh.MeshSizeFromCurvature = 14
    if "OptimizeNetgen" in mesh.PropertiesList:
        mesh.OptimizeNetgen = netgen             # removes slivers; on some parts gmsh dies in it (FAILURES.md 30, 40)
    if "Algorithm2D" in mesh.PropertiesList:
        mesh.Algorithm2D = algorithm
    analysis.addObject(mesh)
    doc.recompute()
    started = time.time()
    message = run_gmsh(mesh)
    mesh_seconds = time.time() - started
    nodes, volumes = mesh.FemMesh.NodeCount, mesh.FemMesh.VolumeCount
    if volumes == 0:
        raise RuntimeError(f"gmsh made no volume mesh: {message[:300]}")

    import femtools.ccxtools as ccxtools
    workdir = f"{ROOT}/build/fea/run/{label}"
    os.makedirs(workdir, exist_ok=True)
    fea = ccxtools.FemToolsCcx(analysis, solver)
    fea.update_objects()
    fea.setup_working_dir(workdir)
    fea.setup_ccx()
    problems = fea.check_prerequisites()
    if problems:
        raise RuntimeError("prerequisites: " + problems)
    fea.purge_results()
    fea.write_inp_file()
    base = os.path.splitext(fea.inp_file_name)[0]
    check = drop_collapsed_elements(fea.inp_file_name)
    collapsed = check["removed"]
    if abs(check["volume"] / shape.Volume - 1.0) > MESH_VOLUME_TOLERANCE:
        raise RuntimeError(f"gmsh left part of the volume without elements: the mesh has {check['volume']:.1f} mm^3 of "
                           f"{shape.Volume:.1f}; its messages: {message[:200]!r}")
    if check["loose"]:
        raise RuntimeError(f"gmsh: constrained nodes that belong to no element: {check['loose']}")
    started = time.time()
    environment = dict(os.environ, OMP_NUM_THREADS="4")
    done = subprocess.run([CCX, "-i", base], cwd=workdir, env=environment, capture_output=True, text=True)
    solve_seconds = time.time() - started
    errors = [line.strip() for line in done.stdout.splitlines() if "*ERROR" in line]
    if errors or done.returncode != 0 or not os.path.exists(base + ".frd"):
        raise RuntimeError(f"CalculiX failed (exit {done.returncode}): " + " | ".join(errors[:3]) + done.stdout[-300:])
    fea.load_results()
    results = [obj for obj in analysis.Group if obj.isDerivedFrom("Fem::FemResultObject")]
    if not results or len(results[0].vonMises) == 0:
        raise RuntimeError("no stresses in the result object after the import of the .frd file")
    result = results[0]

    # where the stress is: anywhere, and "outside" = not within about 0.6 mm of a constrained face (rigid bore or
    # fixed hole: a rigid boundary ends in a stress singularity that the real bond line does not have)
    cell = 0.6
    constrained = set()
    all_nodes = mesh.FemMesh.Nodes
    for name in set(fixed_faces) | {name for _, _, _, faces, _ in rigid_sets for name in faces}:
        for node_id in mesh.FemMesh.getNodesByFace(feature.Shape.getElement(name)):
            p = all_nodes[node_id]
            constrained.add((int(math.floor(p.x / cell)), int(math.floor(p.y / cell)), int(math.floor(p.z / cell))))
    neighbours = [(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)]
    mesh_nodes = result.Mesh.FemMesh.Nodes if result.Mesh is not None else mesh.FemMesh.Nodes
    peak_all = {"vonMises": 0.0}
    peak_out = {"vonMises": 0.0}
    for node_id, von_mises, principal in zip(result.NodeNumbers, result.vonMises, result.PrincipalMax):
        position = mesh_nodes[node_id]
        if von_mises > peak_all["vonMises"]:
            peak_all = {"vonMises": von_mises, "principal_max": principal, "at": [round(position.x, 2), round(position.y, 2), round(position.z, 2)]}
        if von_mises <= peak_out["vonMises"]:
            continue
        key = (int(math.floor(position.x / cell)), int(math.floor(position.y / cell)), int(math.floor(position.z / cell)))
        near = any((key[0] + i, key[1] + j, key[2] + k) in constrained for i, j, k in neighbours)
        if not near:
            peak_out = {"vonMises": von_mises, "principal_max": principal, "at": [round(position.x, 2), round(position.y, 2), round(position.z, 2)]}
    displacement = max(result.DisplacementLengths) if result.DisplacementLengths else 0.0
    if not displacement < 0.5 * shape.BoundBox.DiagonalLength:
        raise RuntimeError(f"gmsh / support: the solution is not bounded (largest displacement {displacement:.3g} mm): "
                           "the part is not held")
    allowable = ALLOWABLE.get(case_class, 0.0)
    row = {"part": part_name, "run": label, "class": case_class, "element_size_mm": round(size, 2), "nodes": nodes,
           "tetrahedra": volumes, "collapsed_elements_removed": collapsed,
           "mesh_volume_over_cad": round(check["volume"] / shape.Volume, 4), "mesh_seconds": round(mesh_seconds, 1), "solve_seconds": round(solve_seconds, 1),
           "fixed_faces": len(set(fixed_faces)), "loaded_sockets": [f"{n}-{s}" for n, s, *_ in rigid_sets],
           "peak_vonMises_MPa": round(peak_all["vonMises"], 2), "peak_at": peak_all.get("at"),
           "outside_vonMises_MPa": round(peak_out["vonMises"], 2), "outside_principal_MPa": round(peak_out.get("principal_max", 0.0), 2),
           "outside_at": peak_out.get("at"), "max_displacement_mm": round(displacement, 4), "allowable_MPa": allowable,
           "margin_outside": round(allowable / peak_out["vonMises"], 2) if peak_out["vonMises"] > 0 and allowable else None}
    return row, [feature, analysis, solver, material, fixed, mesh] + [obj for obj in analysis.Group]


def remove(doc, objects):
    for obj in objects:
        try:
            if doc.getObject(obj.Name) is not None:
                doc.removeObject(obj.Name)
        except Exception:
            pass


def sockets_and_loads(shape, part_name, kit, loads_doc, node_names, gap):
    """The bores of a (cut) part and what acts on them in its governing load case: the rod sockets and tube seats
    of every node printed in this part, the holes of its mount, the loads and the support."""
    cylinders = cylinder_faces(shape)
    node_sockets, taken = [], set()
    for c in kit["connectors"]:
        if part_name.startswith("plain_") and c["name"] != part_name[len("plain_"):]:
            continue
        point = V(*c["xyz"])
        sockets = []
        for member, direction, diameter, start, depth in zip(c["rods"], c["directions"], c["rod_diameter"],
                                                             c["socket_start"], c["socket_depth"]):
            row = kit["members"][member]
            other = node_names[row["b"] if node_names[row["a"]] == c["name"] else row["a"]]
            e = V(*direction)
            faces = socket_faces(cylinders, point, e, diameter / 2.0 + gap, start, depth)
            if faces:
                sockets.append((other, faces, e, diameter / 2.0 + gap))
                taken |= set(faces)
        for other, socket in loads_doc.get(c["name"], {}).get("sockets", {}).items():
            if socket.get("kind") != "tube":
                continue                              # the seat of a longeron tube in a cup
            e = V(*socket["direction"])
            faces = socket_faces(cylinders, point, e, socket["d"] / 2.0, socket["seat"][0], socket["seat"][1])
            if faces:
                sockets.append((other, faces, e, socket["d"] / 2.0))
                taken |= set(faces)
        if sockets:
            node_sockets.append((c["name"], point, sockets))
    if not node_sockets:
        raise RuntimeError("no socket bore found in the part")
    # governing load case of the part: the highest nominal ratio among its nodes
    best = max((loads_doc[name]["governing"]["ratio"], loads_doc[name]["governing"]["case"], name)
               for name, _, _ in node_sockets if name in loads_doc)
    case_name, governing_node = best[1], best[2]
    case_class = loads_doc[governing_node]["cases"][case_name]["class"]
    loads, ratios = {}, {}
    for name, point, sockets in node_sockets:
        block = loads_doc.get(name, {}).get("cases", {}).get(case_name, {"sockets": {}})["sockets"]
        for socket_name, faces, direction, radius in sockets:
            if socket_name in block:
                loads[(name, socket_name)] = (block[socket_name]["F"], block[socket_name]["M"])
                ratios[(name, socket_name)] = block[socket_name]["ratio"]
    free = {name for name, radius, _, _, _ in cylinders if any(abs(radius - r) < 0.02 for r in FREE_BORES)}
    mount_faces = [name for name in full_bores(cylinders) if name not in taken and name not in free]
    support = "mount holes"
    own = next((c for c in kit["connectors"] if part_name in ("KitConnector_" + c["name"], "plain_" + c["name"])), None)
    kind = own["mount"].get("type") if own is not None else None
    if kind == "arch_knee":
        # a knee of the arch with a camera ear: the hole of the ear carries a camera of a few grams, not the node -
        # the part is tested as the free node it is (held at the bore of its least loaded socket)
        mount_faces = []
    if kind == "head":
        # the head frame: its snap holes and its window carry nothing.  A crash load comes in where the rim of the
        # TPU head bears on the frame - the shoulder of the rear wall round the plug - and that is where it is held
        forward = [(index, face) for index, face in enumerate(shape.Faces)
                   if face.Surface.TypeId == "Part::GeomPlane" and face.normalAt(0.5, 0.5).x > 1.0 - 1.0e-6]
        plug_x = own["mount"]["plug_x"]
        plug = [face.BoundBox for _, face in forward if abs(face.CenterOfMass.x - plug_x) < 0.05]
        if not plug:
            raise RuntimeError("the front of the plug of the head frame was not found")
        y_low, y_high = min(b.YMin for b in plug), max(b.YMax for b in plug)
        z_low, z_high = min(b.ZMin for b in plug), max(b.ZMax for b in plug)
        mount_faces = []
        for index, face in forward:
            box = face.BoundBox
            beside = box.YMin < y_low - 0.3 or box.YMax > y_high + 0.3 or box.ZMin < z_low - 0.3 or box.ZMax > z_high + 0.3
            if face.CenterOfMass.x < plug_x - 0.5 and beside:
                mount_faces.append(f"Face{index + 1}")
        if not mount_faces:
            raise RuntimeError("the shoulder of the head frame was not found")
        support = "shoulder of the rear wall (where the rim of the head bears)"
    if mount_faces:
        sockets_run = node_sockets + [("mount", V(0, 0, 0), [("holes", mount_faces, V(0, 0, 1), 0.0)])]
    else:
        weakest = min(ratios, key=ratios.get)
        del loads[weakest]
        support = f"bore of the socket {weakest[0]}-{weakest[1]}"
        sockets_run = node_sockets
    return {"sockets": node_sockets, "sockets_run": sockets_run, "loads": loads, "class": case_class, "case": case_name,
            "governing_node": governing_node, "mount_faces": mount_faces, "support": support}


def main():
    os.makedirs(ROOT + "/build/fea/run", exist_ok=True)
    os.makedirs(ROOT + "/cad/fea", exist_ok=True)
    os.makedirs(ROOT + "/results/fea", exist_ok=True)
    manifest = json.load(open(ROOT + "/build/fea/connectors/manifest.json"))
    loads_doc = json.load(open(ROOT + "/results/fea/connector_loads.json"))["connectors"]
    kit = json.load(open(ROOT + "/results/generative/frame_kit/frame_kit.json"))
    node_names = [n["name"] for n in kit["nodes"]]
    gap = manifest["gap"]
    wanted = [p for p in os.environ.get("FEA_PARTS", "").split(",") if p] or list(manifest["parts"])
    keep = set(p for p in os.environ.get("FEA_KEEP", "KitConnector_C71_B,plain_C71_B").split(",") if p)
    results_path = ROOT + "/results/fea/connectors.json"
    rows = json.load(open(results_path))["runs"] if os.path.exists(results_path) else []
    rows = [row for row in rows if row["part"] not in wanted]
    doc = App.newDocument("bird3_fea_connectors")
    log(f"start: {len(wanted)} parts")
    for part_name in wanted:
        try:
            whole = Part.Shape()
            whole.read(f"{ROOT}/build/fea/connectors/{part_name}.brep")
            base_name = part_name[len("plain_"):] if part_name.startswith("plain_") else part_name[len("KitConnector_"):]
            anchor = next((V(*c["xyz"]) for c in kit["connectors"] if c["name"] == base_name), whole.BoundBox.Center)
            if whole.ShapeType != "Solid" and len(whole.Solids) == 1:
                whole = whole.Solids[0]
            whole.removeInternalWires(0.02)          # imprinted scars (a 0.003 mm wide lens on C71_B): they make slivers
            size = float(os.environ.get("FEA_SIZE", "0") or 0) or min(0.9, max(0.45, (whole.Volume * 8.5 / 60000.0) ** (1.0 / 3.0)))
            started = time.time()
            row = None
            netgen = True
            for split_name, split_offset in SPLITS:
                shape = split_for_meshing(whole, None if split_offset is None else anchor + split_offset)
                setup = sockets_and_loads(shape, part_name, kit, loads_doc, node_names, gap)
                for factor, netgen, algorithm in MESH_SETTINGS:
                    try:
                        row, objects = analyse(doc, part_name, shape, setup["sockets_run"], setup["loads"], setup["class"],
                                               size * factor, netgen=netgen, algorithm=algorithm)
                        size = size * factor
                        break
                    except RuntimeError as error:
                        if "jacobian" not in str(error) and "gmsh" not in str(error):
                            raise
                        log(f"{part_name}: no usable mesh (cut '{split_name}', size {size * factor:.3f} mm, Netgen optimiser "
                            f"{netgen}, {algorithm}): {str(error)[:110]!r}; next setting")
                        for obj in list(doc.Objects):
                            if obj.Name.endswith("_" + part_name) or obj.Name.startswith(("CCX_", "Pipeline_", "ccx_dat")):
                                remove(doc, [obj])
                if row is not None:
                    row["cut_for_meshing"] = split_name
                    row["mesh_algorithm_2d"] = algorithm
                    break
            if row is None:
                raise RuntimeError(f"no usable mesh with {len(SPLITS) * len(MESH_SETTINGS)} mesher settings")
            node_sockets, loads, mount_faces = setup["sockets"], setup["loads"], setup["mount_faces"]
            case_name, governing_node, support = setup["case"], setup["governing_node"], setup["support"]
            governing = loads_doc[governing_node]["governing"]
            row.update({"load_case": case_name, "support": support, "governing_socket": f"{governing_node}-{governing['socket']}",
                        "nominal_sleeve_MPa": round(governing["ratio"] * ALLOWABLE[governing["class"]], 3)})
            rows.append(row)
            log(f"{part_name}: {row['nodes']} nodes, outside {row['outside_vonMises_MPa']} MPa, peak {row['peak_vonMises_MPa']} MPa, "
                f"margin {row['margin_outside']}, {time.time() - started:.0f} s")
            if part_name not in keep:
                remove(doc, objects)
            # pure bending of the governing socket: every free node, blended and plain
            if not mount_faces:
                g_socket = (governing_node, governing["socket"])
                socket_row = next(s for name, point, sockets in node_sockets if name == governing_node for s in sockets
                                  if s[0] == governing["socket"])
                moment = V(*loads_doc[governing_node]["cases"][case_name]["sockets"][governing["socket"]]["M"])
                direction = socket_row[2]
                bending = moment - direction * moment.dot(direction)
                if bending.Length < 1.0e-9:
                    bending = direction.cross(V(0, 0, 1))
                bending.normalize()
                unit = {g_socket: ([0.0, 0.0, 0.0], [bending.x * 100.0, bending.y * 100.0, bending.z * 100.0])}
                row2, objects2 = analyse(doc, part_name, shape, node_sockets, unit, "", size, tag="_M100", netgen=netgen,
                                         algorithm=algorithm)
                outer, inner = 2.0 * (socket_row[3] + manifest["wall"]), 2.0 * socket_row[3]
                nominal = 100.0 / (math.pi * (outer ** 4 - inner ** 4) / (32.0 * outer))
                row2.update({"load_case": "pure bending 100 N mm on " + "-".join(g_socket), "support": "the other bores",
                             "nominal_sleeve_MPa": round(nominal, 3), "kt_outside": round(row2["outside_vonMises_MPa"] / nominal, 2)})
                rows.append(row2)
                log(f"{part_name} M100: outside {row2['outside_vonMises_MPa']} MPa, Kt {row2['kt_outside']}")
                if part_name not in keep:
                    remove(doc, objects2)
        except Exception:
            log(f"{part_name}: FAILED\n{traceback.format_exc()}")
            rows.append({"part": part_name, "run": part_name, "error": traceback.format_exc().splitlines()[-1]})
        with open(results_path, "w") as handle:
            json.dump({"_doc": "Finite-element tests of the printed connectors (tools/freecad/connector_fea.py): PA12, "
                               "second-order tetrahedra, CalculiX.  'outside' = away from the rigid bores.",
                       "material": PA12, "allowable_MPa": ALLOWABLE, "runs": rows}, handle, indent=1)
    doc.recompute()
    target = ROOT + "/cad/fea/bird3_fea_connectors.FCStd"
    kept = [obj for obj in doc.Objects if obj.isDerivedFrom("Fem::FemResultObject")]
    if kept:
        doc.saveAs(target)
        log(f"saved {target} ({len(kept)} result objects)")
    log("done")


try:
    main()
except Exception:
    log("FATAL\n" + traceback.format_exc())
