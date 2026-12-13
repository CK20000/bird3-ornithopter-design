# FreeCAD helper: show a chosen set of objects for an off-screen render and put the visibility back afterwards.
#
#     import view_tools
#     with view_tools.only_visible(doc, lambda obj: obj.Name.startswith("KitConnector_")):
#         image(render_view(direction=(1, -1, 0.6), fit=True))
#
# Groups have no shape of their own; an App::Part (MechanismA3) must stay visible for its links to show.
import contextlib

CONTAINERS = ("App::Part", "App::DocumentObjectGroup")


def _chosen(doc, choice):
    if callable(choice):
        return {obj.Name for obj in doc.Objects if choice(obj)}
    return set(choice)


@contextlib.contextmanager
def only_visible(doc, choice, colours=None):
    """Show only the objects chosen (names or a predicate); optional {name: (r, g, b)} recolours them meanwhile."""
    names = _chosen(doc, choice)
    before, colour_before = {}, {}
    for obj in doc.Objects:
        view = getattr(obj, "ViewObject", None)
        if view is None or not hasattr(view, "Visibility"):
            continue
        before[obj.Name] = view.Visibility
        if obj.TypeId in CONTAINERS:
            view.Visibility = any(child.Name in names for child in obj.OutListRecursive)
        else:
            view.Visibility = obj.Name in names
    for name, colour in (colours or {}).items():
        obj = doc.getObject(name)
        if obj is not None and hasattr(obj.ViewObject, "ShapeColor"):
            colour_before[name] = obj.ViewObject.ShapeColor
            obj.ViewObject.ShapeColor = colour
    try:
        yield names
    finally:
        for name, colour in colour_before.items():
            doc.getObject(name).ViewObject.ShapeColor = colour
        # Showing a group shows every child of it, so the containers are put back first and the objects in them
        # last: each object ends as it was (restoring a group after its children made hidden children reappear).
        ordered = sorted(before.items(), key=lambda item: 0 if doc.getObject(item[0]) is not None
                         and doc.getObject(item[0]).TypeId in CONTAINERS else 1)
        for name, visible in ordered:
            obj = doc.getObject(name)
            if obj is not None and obj.ViewObject.Visibility != visible:
                obj.ViewObject.Visibility = visible


def near(doc, centre, radius, exclude=()):
    """Names of the shape objects whose bounding box comes within `radius` of the point `centre`."""
    import FreeCAD as App
    point = App.Vector(*centre)
    names = []
    for obj in doc.Objects:
        if obj.TypeId in CONTAINERS or not hasattr(obj, "Shape") or obj.Shape.isNull():
            continue
        if any(obj.Name.startswith(prefix) for prefix in exclude):
            continue
        box = obj.Shape.BoundBox
        if not box.isValid():
            continue
        dx = max(box.XMin - point.x, 0.0, point.x - box.XMax)
        dy = max(box.YMin - point.y, 0.0, point.y - box.YMax)
        dz = max(box.ZMin - point.z, 0.0, point.z - box.ZMax)
        if (dx * dx + dy * dy + dz * dz) ** 0.5 <= radius:
            names.append(obj.Name)
    return names
