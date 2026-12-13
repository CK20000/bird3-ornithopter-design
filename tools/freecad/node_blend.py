# FreeCAD helper: the printed sockets of one frame node as ONE blended body.
#
# A node of the frame kit is a set of glued sockets ("sleeves": cylinders around the rod directions, starting on the
# node point).  Plain cylinders meet in sharp re-entrant creases, and two rods closer than about 45 degrees leave a
# slit a fraction of a millimetre wide between their sleeves - neither can be printed cleanly, and both are notches.
#
#   cluster     sleeves closer than CLUSTER_ANGLE are merged into their convex hull (a twin or triple socket with a
#               roof-shaped mouth, every bore still square to its own mouth facet).  The hull is assembled from
#               pieces that touch on shared PLANE faces (half cylinders, wedge slabs, ball sectors), so its faces
#               are exactly tangent to each other: no crease, nothing to fillet, no slit.
#   fillet      every re-entrant crease that is left (between sleeves and clusters further apart) is rounded with
#               the CAD kernel's rolling-ball fillet, FILLET_RADII tried in turn, all creases at once and then one
#               chain after the other.  What could not be rounded is returned so the caller can report it.
#
#     body, report = blended_node(point, [(direction, outer_radius, length), ...])
#
# report["lengths"] are the sleeve lengths actually built: the sleeves of a cluster share the longest one, so the
# caller must cut the bores to these mouths.  Lengths in mm.  The bores, bleed holes and mounting features are cut by the caller (build_frame_kit.py).
import hashlib
import itertools
import json
import math
import os

import FreeCAD as App
import Part

V = App.Vector
CLUSTER_ANGLE = 45.0                  # sleeves closer than this are merged into one hull [deg]
FILLET_RADII = (1.2, 1.0, 0.8, 0.6)
SMOOTH_ANGLE = 0.06                   # faces meeting flatter than this are a tangent seam, not a crease [rad]


def _unit(vector):
    result = V(vector)
    result.normalize()
    return result


def _moved(shape, matrix):
    """Rigid motion that keeps planes, cylinders and spheres what they are (transformGeometry makes splines)."""
    moved = shape.copy()
    moved.transformShape(matrix)
    return moved


def _half_space(point, outward, size=200.0):
    """Big box on the outward side of the plane through `point` (to cut with)."""
    outward = _unit(outward)
    helper = V(1, 0, 0) if abs(outward.x) < 0.9 else V(0, 1, 0)
    ex = _unit(outward.cross(helper))
    ey = outward.cross(ex)
    corner = point - ex * (size / 2.0) - ey * (size / 2.0)
    matrix = App.Matrix(ex.x, ey.x, outward.x, corner.x,
                        ex.y, ey.y, outward.y, corner.y,
                        ex.z, ey.z, outward.z, corner.z,
                        0, 0, 0, 1)
    return _moved(Part.makeBox(size, size, size), matrix)


def _sector_prism(point, axis, start, sweep_normal, angle, radius, length):
    """Sector of a cylinder: the disc sector from direction `start`, turning by `angle` [rad] about `axis`
    (towards sweep_normal x ... right-handed about `axis`), extruded by `length` along `axis`."""
    axis, start = _unit(axis), _unit(start)
    side = axis.cross(start)
    middle = start * math.cos(angle / 2.0) + side * math.sin(angle / 2.0)
    end = start * math.cos(angle) + side * math.sin(angle)
    arc = Part.Arc(point + start * radius, point + middle * radius, point + end * radius).toShape()
    wire = Part.Wire([Part.makeLine(point, point + start * radius), arc, Part.makeLine(point + end * radius, point)])
    return Part.Face(wire).extrude(axis * length)


def _ball_sector(point, pole, start, angle, radius):
    """Wedge of a ball between two half planes through the line `pole`: from `start`, turning by `angle` [rad]
    right-handed about `pole`."""
    pole, start = _unit(pole), _unit(start)
    side = pole.cross(start)
    ball = Part.makeSphere(radius, V(0, 0, 0), V(0, 0, 1), -90.0, 90.0, math.degrees(angle))
    matrix = App.Matrix(start.x, side.x, pole.x, point.x,
                        start.y, side.y, pole.y, point.y,
                        start.z, side.z, pole.z, point.z,
                        0, 0, 0, 1)
    return _moved(ball, matrix)


def _fuse(shapes):
    result = shapes[0]
    if len(shapes) > 1:
        result = result.multiFuse(list(shapes[1:]))
    return result.removeSplitter()


def pair_hull(point, sleeve_a, sleeve_b):
    """Convex hull of two sleeves of equal radius and of the ball on the node: outer half cylinders, the wedge
    slab between the axes (cut square to each rod at its mouth), the ball sector behind."""
    (e1, radius, length1), (e2, _, length2) = sleeve_a, sleeve_b
    e1, e2 = _unit(e1), _unit(e2)
    normal = _unit(e1.cross(e2))
    out1 = _unit(e1.cross(normal))
    if out1.dot(e2) > 0:
        out1 = out1 * -1.0
    out2 = _unit(e2.cross(normal))
    if out2.dot(e1) > 0:
        out2 = out2 * -1.0
    pieces = []
    for axis, out, length in ((e1, out1, length1), (e2, out2, length2)):
        start = normal if axis.dot(normal.cross(out)) > 0 else normal * -1.0      # half disc on the outer side
        pieces.append(_sector_prism(point, axis, start, None, math.pi, radius, length))
    reach = 3.0 * max(length1, length2)
    base = point - normal * radius
    triangle = Part.Face(Part.makePolygon([base, base + e1 * reach, base + e2 * reach, base]))
    slab = triangle.extrude(normal * (2.0 * radius))
    slab = slab.cut(_half_space(point + e1 * length1, e1)).cut(_half_space(point + e2 * length2, e2))
    pieces.append(slab)
    theta = e1.getAngle(e2)
    back = (e1 + e2) * -1.0
    pole = _unit(out1.cross(back))
    pieces.append(_ball_sector(point, pole, out1, math.pi - theta, radius))
    return _fuse(pieces)


def triple_hull(point, sleeves):
    """Convex hull of three sleeves of equal radius that do not lie in one plane, and of the ball on the node."""
    (e1, radius, _), _, _ = sleeves
    directions = [_unit(s[0]) for s in sleeves]
    lengths = [s[2] for s in sleeves]
    centre = _unit(directions[0] + directions[1] + directions[2])
    reach = 3.0 * max(lengths)
    pieces = []
    # core: the cone between the three axes, cut square to every rod at its mouth
    corners = [point + d * reach for d in directions]
    faces = [Part.Face(Part.makePolygon([point, corners[i], corners[j], point])) for i, j in ((0, 1), (1, 2), (2, 0))]
    faces.append(Part.Face(Part.makePolygon(corners + [corners[0]])))
    core = Part.makeSolid(Part.makeShell(faces))
    if core.Volume < 0:
        core.reverse()
    mouths = [_half_space(point + d * length, d) for d, length in zip(directions, lengths)]
    for mouth in mouths:
        core = core.cut(mouth)
    pieces.append(core)
    outward = {}
    for i, j in ((0, 1), (1, 2), (2, 0)):
        k = 3 - i - j
        normal = _unit(directions[i].cross(directions[j]))
        if normal.dot(directions[k]) > 0:                  # away from the third sleeve
            normal = normal * -1.0
        outward[(i, j)] = outward[(j, i)] = normal
        triangle = Part.Face(Part.makePolygon([point, point + directions[i] * reach, point + directions[j] * reach, point]))
        slab = triangle.extrude(normal * radius)
        for mouth in mouths:
            slab = slab.cut(mouth)
        pieces.append(slab)
    for i in range(3):
        j, k = (i + 1) % 3, (i + 2) % 3
        start, end = outward[(i, j)], outward[(i, k)]
        angle = start.getAngle(end)
        axis = directions[i]
        if axis.dot(start.cross(end)) < 0:                 # turn right-handed about the axis, the short way round
            start, end = end, start
        pieces.append(_sector_prism(point, axis, start, None, angle, radius, lengths[i]))
    ball = Part.makeSphere(radius, point)
    for d in directions:
        ball = ball.cut(_half_space(point, d))
    pieces.append(ball)
    return _fuse(pieces)


def clusters(sleeves, angle=CLUSTER_ANGLE):
    """Groups of sleeve indices that are closer than `angle` to each other (connected components)."""
    count = len(sleeves)
    parent = list(range(count))

    def find(i):
        while parent[i] != i:
            i = parent[i]
        return i

    for i, j in itertools.combinations(range(count), 2):
        if math.degrees(_unit(sleeves[i][0]).getAngle(_unit(sleeves[j][0]))) < angle:
            parent[find(i)] = find(j)
    groups = {}
    for i in range(count):
        groups.setdefault(find(i), []).append(i)
    return list(groups.values())


def concave_edges(shape, step=0.02, least_angle=SMOOTH_ANGLE):
    """Re-entrant creases of a solid: [(edge, angle between the face normals)]."""
    faces_of = {}
    for face in shape.Faces:
        for edge in face.Edges:
            faces_of.setdefault(edge.hashCode(), []).append(face)
    found = []
    for edge in shape.Edges:
        faces = faces_of.get(edge.hashCode(), [])
        if len(faces) != 2 or edge.Length < 1e-6:
            continue
        parameter = 0.5 * (edge.FirstParameter + edge.LastParameter)
        middle = edge.valueAt(parameter)
        tangent = edge.tangentAt(parameter)
        normals = []
        for face in faces:
            u, v = face.Surface.parameter(middle)
            normals.append(face.normalAt(u, v))
        angle = normals[0].getAngle(normals[1])
        if angle < least_angle:
            continue
        in_face = normals[0].cross(tangent)
        if in_face.Length < 1e-9:
            continue
        in_face.normalize()
        if faces[0].distToShape(Part.Vertex(middle + in_face * step))[0] > step * 0.5:
            in_face = in_face * -1.0
        if in_face.dot(normals[1]) > 1e-6:
            found.append((edge, angle))
    return found


def clean(shape):
    """True when the kernel's strict check (the one the boolean operations rely on) finds nothing: no
    self-intersection, no tiny edge, no curve off its surface.  A fillet can pass isValid() and still fail here -
    and then the bores cannot be cut."""
    try:
        shape.check(True)
        return True
    except Exception:
        return False


def _accept(candidate, before):
    return (candidate.isValid() and len(candidate.Solids) == 1 and candidate.Volume > before.Volume
            and clean(candidate))


def fillet_creases(shape, radii=FILLET_RADII, keep=None, budget_seconds=45.0):
    """Round the re-entrant creases; `keep(edge)` may exclude edges.  All creases at once with the largest radius
    that works; failing that, one crease after the other (longest first) until nothing more can be rounded or the
    time budget is used up.  Returns (shape, {"creases", "radius", "left": [(length mm, angle deg), ...]})."""
    import time

    def wanted(current):
        return [(e, a) for e, a in concave_edges(current) if keep is None or keep(e)]

    started = time.time()
    creases = wanted(shape)
    if not creases:
        return shape, {"creases": 0, "radius": None, "left": []}
    count = len(creases)
    for radius in radii:
        try:
            candidate = shape.makeFillet(radius, [e for e, _ in creases])
        except Exception:
            continue
        if _accept(candidate, shape):
            return candidate, {"creases": count, "radius": radius, "left": []}
    used, failed = [], set()

    def signature(edge):                       # an edge that failed stays failed while its neighbourhood is unchanged
        middle = edge.valueAt(0.5 * (edge.FirstParameter + edge.LastParameter))
        return (round(middle.x, 2), round(middle.y, 2), round(middle.z, 2), round(edge.Length, 2))

    while time.time() - started < budget_seconds:
        pending = [e for e, _ in sorted(wanted(shape), key=lambda item: -item[0].Length) if signature(e) not in failed]
        if not pending:
            break
        edge = pending[0]
        done = False
        for radius in radii:
            try:
                candidate = shape.makeFillet(radius, [edge])
            except Exception:
                continue
            if _accept(candidate, shape):
                shape, done = candidate, True
                used.append(radius)
                break
        if not done:
            failed.add(signature(edge))
    left = [(round(e.Length, 2), round(math.degrees(a), 1)) for e, a in wanted(shape)]
    return shape, {"creases": count, "radius": min(used) if used else None, "left": left,
                   "seconds": round(time.time() - started, 1)}


def blended_node(point, sleeves, ball_extra=0.0, fillet=True, cluster_angle=CLUSTER_ANGLE):
    """One body for the sockets of a node.  sleeves: [(direction, outer radius, length)].
    Returns (shape, report); report["left"] lists creases that could not be rounded (length mm, angle deg)."""
    point = V(point)
    sleeves = [(_unit(V(*d) if not isinstance(d, App.Vector) else d), r, length) for d, r, length in sleeves]
    r_max = max(s[1] for s in sleeves)
    bodies, merged, lengths = [], [], [s[2] for s in sleeves]
    for group in clusters(sleeves, cluster_angle):
        members = [sleeves[i] for i in group]
        same_radius = max(m[1] for m in members) - min(m[1] for m in members) < 1e-6
        if len(group) in (2, 3) and same_radius:
            # one length for the cluster (the longest socket): the mouth is then a convex roof, one facet square
            # to each rod, without a slit or a step
            length = max(m[2] for m in members)
            members = [(d, r, length) for d, r, _ in members]
            for i in group:
                lengths[i] = length
            bodies.append(pair_hull(point, *members) if len(group) == 2 else triple_hull(point, members))
            merged.append(group)
        else:
            bodies += [Part.makeCylinder(r, length, point, d) for d, r, length in members]
    if len(merged) != 1 or len(merged[0]) != len(sleeves) or ball_extra > 0.0:
        bodies.append(Part.makeSphere(r_max + ball_extra, point))      # the knee between sleeves far apart
    blank = _fuse(bodies)
    report = {"sleeves": len(sleeves), "merged": merged, "lengths": lengths, "valid": blank.isValid(),
              "solids": len(blank.Solids), "ball_extra": ball_extra}
    if not fillet:
        report.update({"creases": len(concave_edges(blank)), "radius": None, "left": [], "clean": clean(blank)})
        return blank, report
    shape, done = fillet_creases(blank)
    report.update(done)
    report["clean"] = clean(shape)
    return shape, report


def best_blended_node(point, sleeves, ball_extras=(0.0, 0.6, 0.9, 0.3, 1.2)):
    """blended_node with the ball on the node grown in steps until every crease is rounded and the body is clean
    (a slightly larger ball swallows the sliver faces where three sleeves meet).  Returns the first perfect
    result, else the best one: clean before complete."""
    best = None
    for ball_extra in ball_extras:
        shape, report = blended_node(point, sleeves, ball_extra=ball_extra)
        score = (0 if report["clean"] else 1, len(report["left"]))
        if best is None or score < best[0]:
            best = (score, shape, report)
        if score == (0, 0):
            break
    return best[1], best[2]


def cached_node(point, sleeves, cache_dir, ball_extras=(0.0, 0.6, 0.9, 0.3, 1.2)):
    """best_blended_node, kept on disk: rounding a node can take minutes, and the frame kit is rebuilt often.  The
    key holds the node, the options and this file, so a change of the method rebuilds everything."""
    with open(__file__, "rb") as handle:
        method = hashlib.sha1(handle.read()).hexdigest()
    key_data = [[round(v, 4) for v in point],
                [[[round(v, 5) for v in (d[0], d[1], d[2])], round(r, 4), round(length, 4)] for d, r, length in sleeves],
                list(ball_extras), method]
    key = hashlib.sha1(json.dumps(key_data).encode()).hexdigest()[:20]
    os.makedirs(cache_dir, exist_ok=True)
    brep, note = os.path.join(cache_dir, f"node_{key}.brep"), os.path.join(cache_dir, f"node_{key}.json")
    if os.path.exists(brep) and os.path.exists(note):
        shape = Part.Shape()
        shape.read(brep)
        with open(note) as handle:
            report = json.load(handle)
        if shape.isValid() and shape.Solids:
            return shape, dict(report, cached=True)
    shape, report = best_blended_node(point, sleeves, ball_extras)
    shape.exportBrep(brep)
    with open(note, "w") as handle:
        json.dump(report, handle)
    return shape, report
