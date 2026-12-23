"""
State:          Bru APEX Control
State type:     bru_apex_control
Description:    Poses the controls of a bru::rig_animate node.
"""

import contextlib
import itertools
import math
import re
import time

import apex
import hou
import numpy as np

import bru_rig_animate as ra

STATE_NAME = "bru_apex_control"
LOG_SOURCE = "Bru APEX Control"
DRAG_MODES = ("plane", "screen", "follow")
DRAG_AXES = ("x", "y")
PARTS = ("translate", "rotate", "scale")
# What each handle part measures.
PART_KINDS = {"translate": "point", "rotate": "orient", "scale": "lengths"}
PART_PARMS = {"translate": ("tx", "ty", "tz"), "rotate": ("rx", "ry", "rz"),
              "scale": ("sx", "sy", "sz", "uniform_scale")}
DRAG_PARMS = {n for names in PART_PARMS.values() for n in names}
# Handle parms the state never uses, kept disabled.
UNUSED_PARMS = ("px", "py", "pz", "pivot_rx", "pivot_ry", "pivot_rz", "shear_xy", "shear_xz", "shear_yz")
HANDLE = "bru_handle"
ROTATE_ORDERS = ("xyz", "xzy", "yxz", "yzx", "zxy", "zyx")
# Radians a component is turned by to see which measured axes turn with it.
ORDER_TURN = 0.1
ORDER_TOL = 1e-3
# The handle's Euler axes match the measured ones within this (1 - |cos|).
AXES_TOL = 1e-6
# A handle follow stops when what's left is below this (relative to the
# measured point's distance from the origin, or the axis lengths).
HANDLE_TOL = 1e-10
NODE_EVENTS = [
    hou.nodeEventType.ParmTupleChanged,
    hou.nodeEventType.SpareParmTemplatesChanged,
    hou.nodeEventType.InputDataChanged,
    hou.nodeEventType.InputRewired,
]
# Events after which the control parameters are scanned again.
PARM_EVENTS = (hou.nodeEventType.SpareParmTemplatesChanged,)
# Events on the layer the state edits, when that isn't the state's node.
TARGET_EVENTS = (
    hou.nodeEventType.ParmTupleChanged,
    hou.nodeEventType.SpareParmTemplatesChanged,
    hou.nodeEventType.NameChanged,
    hou.nodeEventType.FlagChanged,
)
# Ids of Rig builds, unique across rigs.
_BUILD_IDS = itertools.count(1)
PICK_PX = 8
# The corners of a box given as (xmin, xmax, ymin, ymax, zmin, zmax).
BOX_CORNERS = [[x, y, z] for x in (0, 1) for y in (2, 3) for z in (4, 5)]
# Points a fitted projection is checked on against mapToScreen.
PROJECT_CHECKS = 16
BOX_PX = 7
FADE = 0.5
# Boxes are small: they stay clearly visible behind the mesh.
BOX_FADE = 0.8
SHAPE_COLOR = hou.Vector4(1.0, 0.6, 0.1, 1.0)
HOVER_COLOR = hou.Vector4(1.0, 0.95, 0.35, 1.0)
HOVER_WIRE = hou.Color(1.0, 0.95, 0.35)
WHITE = hou.Vector4(1.0, 1.0, 1.0, 1.0)
LIVE_POINT_COLOR = hou.Vector4(0.2, 0.8, 1.0, 1.0)
# Value units per nudge when measuring.
NUDGE = 1e-3
# A nudge moving the measured thing less than this (times its distance from
# the origin, at least 1) counts as no move.
STILL = 1e-6
# The solver ignores a component moving the measured thing less than this
# fraction of the one moving it most.
PRUNE = 1e-4
DAMPING = 1e-4
# Largest solver step, in units of the error it corrects (columns at unit length).
STRETCH = 10.0
# Planes and directions closer than 10 degrees to the view drag as screen.
EDGE_ON = math.sin(math.radians(10.0))
FOLLOW_STEPS = 4
FOLLOW_PX = 0.5
# A click action's snap: passes over all controls, steps per parameter, and
# what's left that counts as off (relative distance, radians).
SNAP_PASSES = 4
SNAP_STEPS = 8
SNAP_TOL = 1e-5
TEXT_OFFSET = (16, 12)
# Names of the outputs the state evaluates: joined into one evaluateOutputs pattern.
_PLAIN_NAME = re.compile(r"[A-Za-z0-9_.]+$")
PLAIN_NAME_TEXT = "letters, digits, _ and ."


def _output(outputs, name, type_name):
    """`name` when it's an output of that type the state can evaluate, else
    None. `outputs`: {name: type name} of the graph's outputs."""
    if outputs.get(name) == type_name and _PLAIN_NAME.match(name):
        return name
    return None


def _matrix(value, name):
    """`value`, the evaluated output `name`, when it's a Matrix4."""
    if not isinstance(value, hou.Matrix4):
        raise hou.OperationFailed(f"The graph output {name} gave no Matrix4.")
    return value


def _components(value, name):
    """Components of `value`, the evaluated output `name`."""
    try:
        return ra.components(value)
    except TypeError:
        raise hou.OperationFailed(f"The graph output {name} gave no value.") from None


def _px_scale(text):
    try:
        value = float(text)
    except (TypeError, ValueError):
        return ra.PX_SCALE
    return value if math.isfinite(value) and value != 0 else ra.PX_SCALE


def _label(node, parm_name):
    parm = node.parm(parm_name)
    return parm.parmTemplate().label() if parm else parm_name


def _listed(text, items):
    return [f"{text}: {', '.join(items)}"] if items else []


def _menu(node, name, default):
    parm = node.parm(name)
    return parm.evalAsString() if parm else default


class Param:
    """A control parameter, its settings tags and what the graph has for it."""

    def __init__(self, outputs, inputs, pt):
        tags = pt.parmTemplate().tags()
        size = len(pt)
        self.name = pt.name()
        self.type_name = ra.TYPE_BY_SIZE[size]
        self.parm_type = ra.parm_type(size)
        self.input_type = inputs.get(self.name)
        self.ok = self.input_type == self.type_name
        self.key = ra.control_key(outputs, self.name, self.type_name)
        self.eff = _output(outputs, f"{self.name}__eff", self.type_name)
        self.drag = tags.get("drag", "plane").strip()
        if self.drag not in DRAG_MODES:
            self.drag = "plane"
        self.px_scale = _px_scale(tags.get("px_scale"))
        self.drag_axis = None
        if self.type_name == "Float":
            self.drag_axis = tags.get("drag_axis", "x").strip()
            if self.drag_axis not in DRAG_AXES:
                self.drag_axis = "x"
        # The handle part a Vector3 answers to.
        self.handle = None
        if self.type_name == "Vector3":
            self.handle = tags.get("handle", "translate").strip()
            if self.handle not in PARTS:
                self.handle = "translate"
            if self.drag == "screen":
                self.drag = "plane"
        # "slider", "pad", "handle", or None for parameter only.
        self.kind = None


class Control:
    """The control parameters sharing a key, and the outputs found for the key."""

    def __init__(self, outputs, key, params):
        self.key = key
        self.params = params
        self.xform = _output(outputs, f"{key}__xform", "Matrix4")
        self.frame = _output(outputs, f"{key}__frame", "Matrix4")
        self.visible = _output(outputs, f"{key}__visible", "Bool")
        # {part: Param}: the first by name of each part; the others, with the
        # one that's dragged, aren't.
        self.handles = {}
        self.duplicates = []
        for p in sorted(params, key=lambda p: p.name):
            if self.xform is None:
                p.kind = None
            elif p.type_name == "Float":
                p.kind = "slider"
            elif p.type_name == "Vector2":
                p.kind = "pad"
            elif p.handle in self.handles:
                self.duplicates.append((p, self.handles[p.handle]))
            else:
                p.kind = "handle"
                self.handles[p.handle] = p

    @property
    def draggable(self):
        return any(p.kind for p in self.params)


class Rig:
    """The graph of a bru::rig_animate node, its controls and a private
    evaluation. `node` (the view) gives the graph, the merged dict, the
    geometry and the drag settings; `target`, the layer the drags write to,
    gives the control parameters and the name of the shapes output."""

    def __init__(self, node, target=None):
        self.node = node
        self.target = target or node
        self.graph = None
        self.graph_id = None
        self.signature = None
        # Set when the spare parameters may have changed: the next refresh
        # scans them again.
        self.parms_dirty = True
        self.build_id = None
        self.params = {}
        self.controls = {}
        # Found once per graph load: {name: type name} of the inputs and the
        # outputs, the names of the Geometry inputs and of the geometry outputs.
        self.inputs = {}
        self.outputs = {}
        self.geo_inputs = []
        self.geo_outputs = []
        self._shape_names = None
        # Warnings about the parameters, found once per build.
        self._build_warnings = []
        self.parms = apex.Dict()
        # The keys set since the graph last got them, or None when it needs
        # the whole dict: sending that is slow with many keys.
        self._changed = None
        # (key, groups): see _output_groups.
        self._groups = None
        # Keys whose __visible was False in the last idle evaluation.
        self.hidden = set()

    def refresh(self):
        """Reloads the graph when it changed, and rebuilds the registry when
        the graph or the parameters changed. The parameters are scanned only
        with parms_dirty or another target."""
        try:
            geo = ra.graph_geometry(self.node)
        except hou.Error:
            self.graph = self.graph_id = self.signature = None
            self.params, self.controls, self.geo_outputs = {}, {}, []
            raise
        graph_id = ra.geometry_id(geo)
        if graph_id != self.graph_id:
            graph = apex.Graph()
            graph.loadFromGeometry(geo)
            graph.compileProgram()
            self.graph, self.graph_id, self.signature = graph, graph_id, None
            self._changed = None
            self._groups = None
            self.inputs = ra.graph_inputs(graph)
            self.outputs = ra.output_types(graph)
            self.geo_inputs = [name for name, t in self.inputs.items() if t == "Geometry"]
            self.geo_outputs = [name for name, t in self.outputs.items() if t in ra.GEO_OUTPUT_TYPES]
            self._shape_names = None
        if self.signature is not None and not self.parms_dirty and self.signature[0] == self.target.sessionId():
            return
        self.parms_dirty = False
        pts = ra.float_parm_tuples(self.target)
        signature = [self.target.sessionId()] + [
            (pt.name(), len(pt), sorted(pt.parmTemplate().tags().items())) for pt in pts]
        if signature != self.signature:
            self._build(pts)
            self.signature = signature

    def _build(self, pts):
        """The controls among the float parm tuples `pts`."""
        self.build_id = next(_BUILD_IDS)
        controls = [pt for pt in pts if ra.is_control(pt)]
        self.params = {pt.name(): Param(self.outputs, self.inputs, pt) for pt in controls}
        by_key = {}
        for p in self.params.values():
            if p.ok:
                by_key.setdefault(p.key, []).append(p)
        self.controls = {key: Control(self.outputs, key, ps) for key, ps in by_key.items()}
        params = self.params.values()
        self._build_warnings = _listed("No graph input", [p.name for p in params if p.input_type is None])
        self._build_warnings += _listed("Type doesn't match the graph input", [
            f"{p.name} ({p.parm_type}, input is {p.input_type})"
            for p in params if p.input_type is not None and not p.ok])
        self._build_warnings += _listed("Not a control, use Add Parameter to adopt it", [
            pt.name() for pt in pts
            if not ra.is_control(pt) and self.inputs.get(pt.name()) == ra.TYPE_BY_SIZE[len(pt)]])

    def read_parms(self):
        """The merged dict from DICT, plus the Geometry input's packed prims for
        the graph's geometry inputs, bound by name as apex::invokegraph does."""
        parms = apex.Dict()
        sop = self.node.node("DICT")
        geo = sop.geometry()
        if geo is None:
            raise hou.OperationFailed((sop.errors() or ("The parms dict failed to cook.",))[0])
        if geo.findGlobalAttrib("parms"):
            parms.updateFromDetail(geo, "parms")
        # Not inputGeometry(): it would also cook the mesh of the layer below.
        prims = self.node.node(ra.GEO_SOP).geometry()
        if prims is not None and prims.findPrimAttrib("name"):
            wanted = set(self.geo_inputs)
            for i, name in enumerate(prims.primStringAttribValues("name")):
                if name in wanted:
                    prim = prims.prim(i)
                    if isinstance(prim, hou.PackedGeometry):
                        parms.set(name, prim.getEmbeddedGeometry())
        self.parms = parms
        self._changed = None

    def set_parm(self, name, value):
        """Writes `value` into the dict until the next read_parms. The graph
        gets it with the next evaluation."""
        self.parms.set(name, value)
        if self._changed is not None:
            self._changed.set(name, value)

    def _output_groups(self):
        """[(pattern, names, wanted by)] of the outputs evaluated together,
        when a name in `wanted by` is asked for: the draggable controls'
        __xform and __frame; bind_geo with the shapes outputs (a drag draws
        both); the shapes outputs. The graph prepares each new output pattern,
        at about the cost of evaluating everything it reaches (0.1 s at 50k
        nodes), and keeps it: so the state asks for these few patterns only."""
        shapes = self.shapes_outputs()
        geo = self.geometry_output(self.node.evalParm("bind_geo"))
        key = (self.build_id, tuple(shapes), geo)
        if self._groups is None or self._groups[0] != key:
            controls = [c for c in self.controls.values() if c.draggable]
            xforms = [c.xform for c in controls] + [c.frame for c in controls if c.frame is not None]
            geos = list(dict.fromkeys(([geo] if geo is not None else []) + shapes))
            groups = [(xforms, xforms), (geos, [geo] if geo is not None else []), (shapes, shapes)]
            self._groups = (key, [(" ".join(names), set(names), set(by)) for names, by in groups if by])
        return self._groups[1]

    def evaluate(self, outputs, overrides=None):
        """Values of the graph outputs named `outputs`. `overrides` ({input:
        value}) are written into the dict and stay until the next read_parms."""
        for key, value in (overrides or {}).items():
            self.set_parm(key, value)
        if self._changed is None:
            self.graph.setParms(self.parms)
        elif len(self._changed):
            self.graph.setParms(self._changed, False)
        self._changed = apex.Dict()
        if not outputs:
            return []
        values = {}
        rest = list(dict.fromkeys(outputs))
        for pattern, names, wanted_by in self._output_groups():
            if any(n in wanted_by for n in rest):
                out = self.graph.evaluateOutputs(pattern)
                values.update({n: out.get(f"/output:{n}") for n in rest if n in names})
                rest = [n for n in rest if n not in names]
        # The others (__eff outputs) reach little of the graph: cheap to prepare.
        if rest:
            out = self.graph.evaluateOutputs(" ".join(rest))
            values.update({n: out.get(f"/output:{n}") for n in rest})
        return [values.get(n) for n in outputs]

    def value(self, name, type_name):
        """Components of `name` in the dict: zeros when it's missing or of
        another type."""
        if self.parms.contains(name) and self.parms.getDataType(name) == type_name:
            return ra.components(self.parms.get(name))
        return [0.0] * ra.PARM_SIZES[type_name]

    def geometry_output(self, name):
        """`name` when it's a geometry output the state can evaluate, else None."""
        if name in self.geo_outputs and _PLAIN_NAME.match(name):
            return name
        return None

    def shapes_outputs(self):
        return [n for n in map(self.geometry_output, ra.controls_geo(self.target)) if n is not None]

    def shape_names(self):
        """The prim names a control shape can have: the key of every Float,
        Vector2 and Vector3 graph input, and the key with __marker."""
        if self._shape_names is None:
            keys = {ra.control_key(self.outputs, name, t)
                    for name, t in self.inputs.items() if t in ra.PARM_SIZES}
            self._shape_names = keys | {f"{key}__marker" for key in keys}
        return self._shape_names

    def to_world(self):
        """World transform of the object holding the node."""
        obj = self.node.creator()
        return obj.worldTransform() if isinstance(obj, hou.ObjNode) else hou.hmath.identityTransform()

    def evaluate_idle(self):
        """{key: __xform} of every shown draggable control, and [(output,
        geometry)] of the controls_geo outputs. Sets hidden."""
        controls = [c for c in self.controls.values() if c.draggable]
        flagged = [c for c in self.controls.values() if c.visible is not None]
        values = self.evaluate([c.xform for c in controls] + [c.visible for c in flagged])
        self.hidden = {c.key for c, v in zip(flagged, values[len(controls):]) if v is not None and not v}
        names = self.shapes_outputs()
        sources = [(n, g) for n, g in zip(names, self.evaluate(names)) if isinstance(g, hou.Geometry)]
        xforms = {c.key: m for c, m in zip(controls, values)
                  if isinstance(m, hou.Matrix4) and c.key not in self.hidden}
        return xforms, sources

    def shown(self):
        """{key: Control} without the hidden ones."""
        return {k: c for k, c in self.controls.items() if k not in self.hidden}

    def check(self, key):
        """Warnings about the control `key`'s parameters. Run after read_parms."""
        control = self.controls.get(key)
        if control is None:
            return []
        parms = self.parms
        warnings = []
        for p in control.params:
            if parms.contains(p.name) and parms.getDataType(p.name) != p.type_name:
                warnings.append(f"{p.name}: incoming dict key is a {parms.getDataType(p.name)}, "
                                "left as it came")
        warnings += [f"{p.name}: {first.name} has the same handle part ({p.handle}), not dragged"
                     for p, first in control.duplicates]
        return warnings

    def check_rig(self, sources):
        """Warnings about the rig as a whole: parameters that are no control,
        the dict, the geometry inputs and outputs, and the control shapes.
        Run after read_parms; `sources` as evaluate_idle gives them."""
        parms = self.parms

        def dict_type(name):
            return parms.getDataType(name) if parms.contains(name) else None

        warnings = list(self._build_warnings)
        geo_outputs = self.geo_outputs
        bind_geo = self.node.evalParm("bind_geo")
        if bind_geo not in geo_outputs:
            warnings.append(f"{_label(self.node, 'bind_geo')} '{bind_geo}' isn't a geometry output of the graph")
        elif not _PLAIN_NAME.match(bind_geo):
            warnings.append(f"{_label(self.node, 'bind_geo')} '{bind_geo}': the state evaluates only outputs "
                            f"named with {PLAIN_NAME_TEXT}, no preview while dragging")
        warnings += _listed("Geometry inputs with no prim in the Geometry input and none in the dict", [
            name for name in self.geo_inputs if dict_type(name) != "Geometry"])

        # The default name without such an output: a rig without shapes.
        shapes_names = ra.controls_geo(self.target)
        label = _label(self.target, "controls_geo")
        warnings += _listed(f"{label}: not a geometry output of the graph, its controls are boxes", [
            n for n in shapes_names if n not in geo_outputs and n != ra.CONTROLS_GEO])
        warnings += _listed(f"{label}: the state evaluates only outputs named with {PLAIN_NAME_TEXT}, "
                            "its controls are boxes", [
                                n for n in shapes_names if n in geo_outputs and not _PLAIN_NAME.match(n)])
        for name, geo in sources:
            if not geo.primCount():
                continue
            names = set(geo.primStringAttribValues("name")) if geo.findPrimAttrib("name") else {""}
            warnings += _listed(f"Prims in {name} named after no graph input",
                                sorted(n or "(unnamed)" for n in names - self.shape_names()))
        return warnings


def _has_cd(geo):
    return any(find("Cd") for find in (
        geo.findPointAttrib, geo.findPrimAttrib, geo.findVertexAttrib, geo.findGlobalAttrib))


def _in_world(geo, to_world):
    """`geo` in world space, with a default Cd: `geo` itself when it needs neither."""
    moved = to_world != hou.hmath.identityTransform()
    colored = _has_cd(geo)
    if not moved and colored:
        return geo
    world = hou.Geometry(geo)
    if moved:
        world.transform(to_world)
    if not colored:
        world.addAttrib(hou.attribType.Prim, "Cd", tuple(SHAPE_COLOR)[:3])
    return world


def _merged(geos):
    """One geometry of `geos`, in order, or None without any."""
    if len(geos) < 2:
        return geos[0] if geos else None
    merged = hou.Geometry()
    for geo in geos:
        merged.merge(geo)
    return merged


def _kept(geo, prims):
    """A copy of `geo` with only the prims numbered in `prims` and their points."""
    if not prims:
        return hou.Geometry()
    blast = hou.sopNodeTypeCategory().nodeVerb("blast")
    blast.setParms({"group": " ".join(map(str, prims)), "grouptype": 4, "negate": 1})
    kept = hou.Geometry()
    blast.execute(kept, [geo])
    return kept


def _with_normals(geo, cusp_angle):
    """A copy of `geo` with vertex normals, as the node's Normal SOP makes them."""
    normal = hou.sopNodeTypeCategory().nodeVerb("normal")
    normal.setParms({"type": 1, "cuspangle": cusp_angle})
    out = hou.Geometry()
    normal.execute(out, [geo])
    return out


def _positions(geo):
    return np.frombuffer(geo.pointFloatAttribValuesAsString("P"), dtype=np.float32).reshape(-1, 3)


def _projector(to_screen, origin, view, distance, check):
    """A numpy version of `to_screen` for (n, 3) world points, giving (screen
    points (n, 2), in front of the camera (n,)), fitted to it on points
    `distance` along the unit `view` from `origin`; None when it doesn't
    match it on those and on up to PROJECT_CHECKS of the points `check`."""
    side = view.cross(hou.Vector3(0.0, 1.0, 0.0))
    if side.length() < 1e-3:
        side = view.cross(hou.Vector3(1.0, 0.0, 0.0))
    side = side.normalized()
    up = view.cross(side).normalized()
    world = [origin + view * (distance * d) + (side * a + up * b) * (0.3 * distance * d)
             for d in (0.5, 1.0, 2.0) for a, b in ((1, 1), (1, -1), (-1, 1), (-1, -1))]
    x = np.array([tuple(to_screen(p)) for p in world], dtype=np.float64)
    world = np.array([tuple(p) for p in world], dtype=np.float64)
    # Fitted on centred, scaled points: a direct linear transform.
    world_c, x_c = world.mean(0), x.mean(0)
    world_s, x_s = np.abs(world - world_c).max() or 1.0, np.abs(x - x_c).max() or 1.0
    wh = np.c_[(world - world_c) / world_s, np.ones(len(world))]
    xn = (x - x_c) / x_s
    rows = np.zeros((2 * len(world), 12))
    rows[0::2, 0:4] = wh
    rows[0::2, 8:12] = -xn[:, :1] * wh
    rows[1::2, 4:8] = wh
    rows[1::2, 8:12] = -xn[:, 1:] * wh
    matrix = np.linalg.svd(rows)[2][-1].reshape(3, 4)
    if (wh @ matrix[2]).mean() < 0:
        matrix = -matrix

    def project(points):
        h = np.c_[(points - world_c) / world_s, np.ones(len(points))] @ matrix.T
        front = h[:, 2] > 1e-12
        w = np.where(front, h[:, 2], 1.0)
        return h[:, :2] / w[:, None] * x_s + x_c, front

    fitted, front = project(world)
    if not front.all() or np.abs(fitted - x).max() > 1e-3:
        return None
    check = check[np.linspace(0, len(check) - 1, min(len(check), PROJECT_CHECKS)).astype(int)]
    fitted, front = project(check)
    wanted = np.array([tuple(to_screen(hou.Vector3(*p))) for p in check[front].tolist()]).reshape(-1, 2)
    if len(wanted) and np.abs(fitted[front] - wanted).max() > 1e-2:
        return None
    return project


def _ranges(numbers):
    """A group pattern of sorted `numbers`, runs written as ranges."""
    runs = []
    for n in numbers:
        if runs and n == runs[-1][1] + 1:
            runs[-1][1] = n
        else:
            runs.append([n, n])
    return " ".join(str(a) if a == b else f"{a}-{b}" for a, b in runs)


def _ray_segment_param(origin, direction, a, b):
    """Parameter of the point on segment a-b nearest the ray, or None when
    they're parallel."""
    u = b - a
    w = a - origin
    uu, ud, dd = u.dot(u), u.dot(direction), direction.dot(direction)
    denom = uu * dd - ud * ud
    if denom <= 1e-12 * uu * dd:
        return None
    t = (ud * direction.dot(w) - dd * u.dot(w)) / denom
    return min(max(t, 0.0), 1.0)


class Grab:
    """A point on a control's pickable geometry, found again after every
    evaluation: (u, v, w) on a prim, a parameter along an edge, the prim's
    first point (a packed prim's pivot), or the box."""

    def __init__(self, key, prim=-1, uvw=None, edge=None):
        self.key = key
        self.prim = prim
        self.uvw = uvw
        # (vertex index, t) from that vertex to the next one.
        self.edge = edge

    def position(self, shapes):
        """World position in `shapes`, or None when it's gone."""
        if self.prim < 0:
            return shapes.boxes.get(self.key)
        if self.prim >= shapes.geo.primCount():
            return None
        return self.position_on(shapes.geo.prim(self.prim))

    def position_on(self, prim):
        """The same parametric position on `prim`, or None."""
        if self.uvw is not None:
            return prim.positionAtInterior(*self.uvw)
        vertices = prim.vertices()
        if self.edge is None:
            return vertices[0].point().position()
        i, t = self.edge
        if i >= len(vertices):
            return None
        a = vertices[i].point().position()
        b = vertices[(i + 1) % len(vertices)].point().position()
        return a + (b - a) * t


class Shapes:
    """The controls_geo prims of the controls in `keys`, in world space,
    split by name into each control's shape (`<key>`) and marker
    (`<key>__marker`), and a box at __xform for a control without prims."""

    def __init__(self, sources, xforms, to_world, keys):
        """`sources`: [(output, geometry)] of the controls_geo outputs;
        `xforms`: {key: __xform} of the draggable controls."""
        self.prims = {}
        self.keep = []
        self._keys = set(keys)
        self._xform_keys = set(xforms)
        # One-point polygons, drawn as points.
        self._dots = set()
        geo = _merged([g for _, g in sources])
        if geo is not None and geo.primCount():
            names = (geo.primStringAttribValues("name") if geo.findPrimAttrib("name")
                     else ("",) * geo.primCount())
            shown = {n for key in keys for n in (key, f"{key}__marker")}
            self.keep = [i for i, n in enumerate(names) if n in shown]
            parts = {}
            for key in xforms:
                parts[key] = (key, "shape")
                parts[f"{key}__marker"] = (key, "marker")
            for n in self.keep:
                prim = geo.prim(n)
                if isinstance(prim, hou.Polygon) and prim.numVertices() == 1:
                    self._dots.add(n)
                found = parts.get(names[n])
                if found:
                    key, part = found
                    self.prims.setdefault(key, {}).setdefault(part, []).append(n)
        self._box_keys = [key for key in xforms if key not in self.prims]
        # A click picks the markers, else the shape.
        self.pickable = {key: p.get("marker") or p["shape"] for key, p in self.prims.items()}

        # What picking needs: the prims a ray can hit (closed polygons and
        # other prim types), the packed prims (also picked by their box on
        # screen), and by point numbers per polygon edge (prim, vertex index,
        # its point, the next point) and per one-point prim (prim, point), as
        # indices into _pick_points.
        self._owner = {}
        rayed, edges, lone, self._packed = [], [], [], []
        for key, numbers in self.pickable.items():
            for n in numbers:
                prim = geo.prim(n)
                self._owner[n] = key
                if isinstance(prim, hou.PackedPrim):
                    self._packed.append(n)
                if not isinstance(prim, hou.Polygon):
                    rayed.append(n)
                    continue
                points = [v.point().number() for v in prim.vertices()]
                closed = prim.isClosed() and len(points) > 2
                if len(points) == 1:
                    lone.append((n, points[0]))
                for i in range(len(points) if closed else len(points) - 1):
                    edges.append((n, i, points[i], points[(i + 1) % len(points)]))
                if closed:
                    rayed.append(n)
        # A pattern for intersect(), parsed on every pick: empty for all prims.
        self._ray_any = bool(rayed)
        self._rayed = "" if geo is not None and len(rayed) == geo.primCount() else _ranges(sorted(rayed))
        edges = np.array(edges, dtype=np.int64).reshape(-1, 4)
        lone = np.array(lone, dtype=np.int64).reshape(-1, 2)
        self._pick_points, inverse = np.unique(
            np.concatenate([edges[:, 2], edges[:, 3], lone[:, 1]]), return_inverse=True)
        count = len(edges)
        self._edges = np.c_[edges[:, :2], inverse[:count], inverse[count:2 * count]]
        self._lone = np.c_[lone[:, :1], inverse[2 * count:]]
        self._place(sources, geo, xforms, to_world)

    def _place(self, sources, geo, xforms, to_world):
        """The positions of an evaluation: `geo` is the merged `sources`."""
        self.sources = sources
        self.geo = _in_world(geo, to_world) if geo is not None else hou.Geometry()
        self.boxes = {key: xforms[key].extractTranslates() * to_world for key in self._box_keys}
        self._box_positions = None
        self._packed_corners = None
        self._points = None

    def moved(self, sources, xforms, to_world, keys):
        """These shapes in a later evaluation with the same prims and
        controls, reusing the split and the pick data; None when they
        changed."""
        counts = [(n, g.primCount(), g.pointCount()) for n, g in sources]
        if (counts != [(n, g.primCount(), g.pointCount()) for n, g in self.sources]
                or self._xform_keys != set(xforms) or self._keys != set(keys)):
            return None
        shapes = Shapes.__new__(Shapes)
        shapes.__dict__.update(self.__dict__)
        shapes._place(sources, _merged([g for _, g in sources]), xforms, to_world)
        return shapes

    def origin(self, src):
        """(output, its geometry, prim number in it) of prim `src` of the
        merged sources."""
        for name, geo in self.sources:
            if src < geo.primCount():
                return name, geo, src
            src -= geo.primCount()
        raise IndexError(src)

    def prims_of(self, key):
        parts = self.prims.get(key, {})
        return parts.get("shape", []) + parts.get("marker", [])

    def drawn(self, key=None):
        """The shown prims, or the control `key`'s."""
        prims = self.keep if key is None else self.prims_of(key)
        return self.geo if len(prims) == self.geo.primCount() else _kept(self.geo, prims)

    def dots(self, prims):
        """The one-point polygons among the prims numbered in `prims`, or None."""
        dots = [n for n in prims if n in self._dots] if self._dots else []
        return _kept(self.geo, dots) if dots else None

    def pick(self, origin, direction, mouse, to_screen, fit=None):
        """(key, Grab) of what a click at `mouse` picks, or None. A ray hit
        wins; else the nearest edge or point within PICK_PX on screen, or a
        packed prim whose box on screen, grown by PICK_PX, holds the mouse:
        the one nearest the camera. `fit` gives a projection as _projector
        does (it may reuse one)."""
        if self._ray_any:
            pos, normal, uvw = hou.Vector3(), hou.Vector3(), hou.Vector3()
            hit = self.geo.intersect(origin, direction, pos, normal, uvw,
                                     pattern=self._rayed or None, min_hit=0.0)
            if hit >= 0:
                key = self._owner[hit]
                return key, Grab(key, hit, uvw=tuple(uvw))

        view = direction.normalized()
        if self._box_positions is None:
            self._box_positions = np.array([tuple(p) for p in self.boxes.values()],
                                           dtype=np.float64).reshape(-1, 3)
        if self._packed_corners is None:
            bounds = np.array([self.geo.prim(n).intrinsicValue("bounds") for n in self._packed],
                              dtype=np.float64).reshape(-1, 6)
            self._packed_corners = bounds[:, BOX_CORNERS]
        if self._points is None:
            self._points = _positions(self.geo)[self._pick_points].astype(np.float64)
        points = self._points
        everything = np.concatenate([points, self._box_positions, self._packed_corners.reshape(-1, 3)])
        if not len(everything):
            return None
        ahead = max(float((everything.mean(0) - np.array(tuple(origin))) @ np.array(tuple(view))), 1e-3)
        project = (fit or _projector)(to_screen, origin, view, ahead, everything)
        if project is not None:
            screen, front = project(everything)
        else:
            screen = np.array([tuple(to_screen(hou.Vector3(*p))) for p in everything.tolist()])
            front = np.ones(len(everything), dtype=bool)
        m = np.array(tuple(mouse), dtype=np.float64)
        count = len(points)
        boxes_end = count + len(self._box_positions)
        found = []

        def near(key, position, distance, grab):
            found.append(((position - origin).dot(view), distance, grab))

        if len(self._edges):
            a, b = screen[self._edges[:, 2]], screen[self._edges[:, 3]]
            ab = b - a
            length2 = (ab * ab).sum(1)
            s = np.where(length2 > 0, ((m - a) * ab).sum(1) / np.where(length2 > 0, length2, 1.0), 0.0)
            s = np.clip(s, 0.0, 1.0)
            distance = np.linalg.norm(a + ab * s[:, None] - m, axis=1)
            close = (distance <= PICK_PX) & front[self._edges[:, 2]] & front[self._edges[:, 3]]
            for k in np.flatnonzero(close):
                n, i, pa, pb = self._edges[k].tolist()
                a3, b3 = hou.Vector3(*points[pa].tolist()), hou.Vector3(*points[pb].tolist())
                t = _ray_segment_param(origin, direction, a3, b3)
                t = float(s[k]) if t is None else t
                near(self._owner[n], a3 + (b3 - a3) * t, float(distance[k]), Grab(self._owner[n], n, edge=(i, t)))
        for n, p in self._lone.tolist():
            distance = float(np.linalg.norm(screen[p] - m))
            if distance <= PICK_PX and front[p]:
                near(self._owner[n], hou.Vector3(*points[p].tolist()), distance,
                     Grab(self._owner[n], n, edge=(0, 0.0)))
        if self.boxes:
            distance = np.linalg.norm(screen[count:boxes_end] - m, axis=1)
            keys = list(self.boxes)
            for k in np.flatnonzero((distance <= PICK_PX) & front[count:boxes_end]):
                near(keys[k], self.boxes[keys[k]], float(distance[k]), Grab(keys[k]))
        if self._packed:
            corners = screen[boxes_end:].reshape(-1, 8, 2)
            low, high = corners.min(1) - PICK_PX, corners.max(1) + PICK_PX
            inside = front[boxes_end:].reshape(-1, 8).all(1) & (m >= low).all(1) & (m <= high).all(1)
            centres = self._packed_corners.mean(1)
            for k in np.flatnonzero(inside):
                n = self._packed[k]
                near(self._owner[n], hou.Vector3(*centres[k].tolist()), float(np.linalg.norm((low[k] + high[k]) / 2 - m)),
                     Grab(self._owner[n], n))
        if not found:
            return None
        key = min(found, key=lambda f: f[0])[2].key
        grab = min((f for f in found if f[2].key == key), key=lambda f: f[1])[2]
        return key, grab


def _length(v):
    return math.sqrt(sum(x * x for x in v))


def _rotation(m):
    """The orthonormal rotation in the upper 3x3 rows of `m`."""
    x = hou.Vector3(m.at(0, 0), m.at(0, 1), m.at(0, 2)).normalized()
    y = hou.Vector3(m.at(1, 0), m.at(1, 1), m.at(1, 2))
    z = x.cross(y).normalized()
    y = z.cross(x)
    return hou.Matrix3((tuple(x), tuple(y), tuple(z)))


def _rotation_vector(m):
    """Axis times angle (radians) of rotation matrix `m`."""
    q = hou.Quaternion(m)
    v = hou.Vector3(q[0], q[1], q[2])
    s = v.length()
    if s < 1e-15:
        return [0.0, 0.0, 0.0]
    angle = 2.0 * math.atan2(s, q[3])
    if angle > math.pi:
        angle -= 2.0 * math.pi
    return list(v * (angle / s))


def _axis_lengths(m):
    return [hou.Vector3(m.at(i, 0), m.at(i, 1), m.at(i, 2)).length() for i in range(3)]


# How sample `a` differs from sample `b`, per kind of target. A sample is
# (point, frame) in world space.
DELTAS = {
    "point": lambda a, b: list(a[0] - b[0]),
    "orient": lambda a, b: _rotation_vector(_rotation(b[1]).inverted() * _rotation(a[1])),
    "lengths": lambda a, b: [x - y for x, y in zip(_axis_lengths(a[1]), _axis_lengths(b[1]))],
}


def _scale(kind, sample):
    """What a tolerance for `kind` is relative to: the point's distance from
    the origin or the longest axis, at least 1; 1 for an orientation."""
    if kind == "point":
        return max(1.0, sample[0].length())
    if kind == "lengths":
        return max([1.0] + _axis_lengths(sample[1]))
    return 1.0


def _error(kind, target, sample):
    """What's left from `sample` to `target`: a point, a rotation (Matrix3)
    or axis lengths."""
    if kind == "point":
        return list(target - sample[0])
    if kind == "orient":
        return _rotation_vector(_rotation(sample[1]).inverted() * target)
    return [t - x for t, x in zip(target, _axis_lengths(sample[1]))]


def _gauss(a, b):
    n = len(b)
    rows = [list(row) + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(rows[r][c]))
        rows[c], rows[p] = rows[p], rows[c]
        for r in range(c + 1, n):
            f = rows[r][c] / rows[c][c]
            for k in range(c, n + 1):
                rows[r][k] -= f * rows[c][k]
    x = [0.0] * n
    for r in reversed(range(n)):
        x[r] = (rows[r][n] - sum(rows[r][k] * x[k] for k in range(r + 1, n))) / rows[r][r]
    return x


def solve(columns, error, damping=DAMPING):
    """Damped least squares: the change per component that moves the
    measured quantity by `error`. `columns` holds per component how the
    quantity moves per unit. A component that barely moves it stays put.
    Columns are solved at unit length, and the damping grows until the step
    is at most STRETCH times the error, so nothing jumps near a singular
    pose."""
    norms = [_length(c) for c in columns]
    top = max(norms, default=0.0)
    use = [i for i, n in enumerate(norms) if n > 0.0 and n > top * PRUNE]
    step = [0.0] * len(columns)
    if not use:
        return step
    unit = [[x / norms[i] for x in columns[i]] for i in use]
    gram = [[sum(x * y for x, y in zip(a, b)) for b in unit] for a in unit]
    b = [sum(x * e for x, e in zip(a, error)) for a in unit]
    limit = STRETCH * _length(error)
    lam = damping ** 2
    for _ in range(24):
        y = _gauss([[g + (lam if i == j else 0.0) for j, g in enumerate(row)]
                    for i, row in enumerate(gram)], b)
        if _length(y) <= limit:
            break
        lam = max(lam * 4.0, 1e-4)
    for i, v in zip(use, y):
        step[i] = v / norms[i]
    return step


def _plane_normal(columns, view):
    """Unit normal of the plane spanned by `columns` (one column: the plane
    along it that faces the camera most), or None within EDGE_ON of
    edge-on. `view` is a unit vector."""
    columns = sorted(columns, key=lambda c: -c.length())
    normal = None
    if len(columns) > 1:
        a, b = columns[0], columns[1]
        n = a.cross(b)
        if n.length() > 1e-3 * a.length() * b.length():
            normal = n
    if normal is None:
        d = columns[0].normalized()
        normal = view - d * view.dot(d)
    if normal.length() < 1e-12:
        return None
    normal = normal.normalized()
    return normal if abs(normal.dot(view)) >= EDGE_ON else None


def _ray_plane(origin, direction, point, normal):
    denom = direction.dot(normal)
    if abs(denom) < 1e-12:
        return None
    t = (point - origin).dot(normal) / denom
    return origin + direction * t if t > 0 else None


def _nearest_on_ray(origin, view, point):
    return origin + view * max((point - origin).dot(view), 0.0)


def _screen_direction(axis, point, view, eps, to_screen, fallback):
    """Unit screen direction of world `axis` at `point`: right (fallback 0)
    or up (1) when it points almost at the camera."""
    default = hou.Vector2(1.0, 0.0) if fallback == 0 else hou.Vector2(0.0, 1.0)
    if axis.length() == 0:
        return default
    axis = axis.normalized()
    if axis.cross(view).length() < EDGE_ON:
        return default
    d = to_screen(point + axis * eps) - to_screen(point)
    return d.normalized() if d.length() > 0 else default


class Probe:
    """The grabbed point, found in one output of an evaluation without
    building Shapes: through the controls_geo prim it came from (a packed
    prim carries it rigidly, others by its parametric position), or for a
    control without a marker carried by __xform. A sample is (point, frame)
    in world space; the frame is None without a packed prim or __xform. With
    `at_origin`, a packed prim or __xform gives its origin instead of the
    grabbed point."""

    def __init__(self, rig, control, grab, shapes, at_origin=False):
        self.to_world = rig.to_world()
        self.grab = grab
        point = grab.position(shapes)
        if point is None:
            raise hou.OperationFailed(f"The grabbed point of {control.key} is gone.")
        marker = "marker" in shapes.prims.get(control.key, {})
        if marker and grab.prim >= 0:
            self.output, geo, self.src = shapes.origin(grab.prim)
            self.count = geo.primCount()
            self.names = geo.findPrimAttrib("name") is not None
            prim = geo.prim(self.src)
            self.name = self._name(prim)
            self.rank = geo.primStringAttribValues("name")[: self.src].count(self.name) if self.names else 0
            if isinstance(prim, hou.PackedPrim):
                self.kind = "packed"
                self.local = (hou.Vector3() if at_origin
                              else point * (prim.fullTransform() * self.to_world).inverted())
            else:
                self.kind = "prim"
        else:
            self.kind = "xform"
            self.output = control.xform
            if at_origin:
                self.local = hou.Vector3()
            else:
                xform = _matrix(rig.evaluate([control.xform])[0], control.xform)
                self.local = point * (xform * self.to_world).inverted()

    def _name(self, prim):
        return prim.attribValue("name") if self.names else ""

    def _find(self, geo):
        """The source prim in `geo`: by its number while the prim count and
        its name still match, else by name."""
        if not isinstance(geo, hou.Geometry):
            return None
        if geo.primCount() == self.count:
            prim = geo.prim(self.src)
            if self._name(prim) == self.name:
                return prim
        if not self.names:
            return None
        found = [i for i, n in enumerate(geo.primStringAttribValues("name")) if n == self.name]
        return geo.prim(found[self.rank]) if self.rank < len(found) else None

    def read(self, out):
        """The sample in the evaluated output `out`, or None."""
        if self.kind == "xform":
            if not isinstance(out, hou.Matrix4):
                return None
            frame = out * self.to_world
            return self.local * frame, frame
        prim = self._find(out)
        if prim is None:
            return None
        if self.kind == "packed":
            frame = prim.fullTransform() * self.to_world
            return self.local * frame, frame
        point = self.grab.position_on(prim)
        return (point * self.to_world, None) if point is not None else None


class Measure:
    """Evaluates the graph with one input changed and samples the probe:
    how far and which way the measured thing moves per unit of each
    component."""

    def __init__(self, rig, param, probe, fixed=None):
        self.rig = rig
        self.name = param.name
        self.type_name = param.type_name
        self.probe = probe
        # The __eff output, or None to use the values as they are.
        self.eff = param.eff
        # Other inputs set with every evaluation: {input: value}.
        self.fixed = fixed or {}
        self.count = 0

    def overrides(self, values):
        return {**self.fixed, self.name: ra.typed_value(self.type_name, values)}

    def evaluate(self, outputs, values):
        self.count += 1
        return self.rig.evaluate(outputs, self.overrides(values))

    def eff_at(self, values):
        return _components(self.evaluate([self.eff], values)[0], self.eff)

    def is_limit(self, values):
        """Whether __eff behaves as a limit at `values` (its own result): it
        gives them back, and each component nudged both ways moves it not at
        all, or one for one on one side and between 0 and 1 on the other (a
        limit closer than the nudge)."""
        if any(abs(a - b) > 1e-6 * max(1.0, abs(b)) for a, b in zip(self.eff_at(values), values)):
            return False
        for i in range(len(values)):
            slopes = []
            for h in (NUDGE, -NUDGE):
                nudged = list(values)
                nudged[i] += h
                slopes.append((self.eff_at(nudged)[i] - values[i]) / h)
            low, high = sorted(slopes)
            if low < -1e-3 or min(abs(high), abs(high - 1.0)) > 1e-3:
                return False
        return True

    def sample(self, values):
        """(sample or None, __eff values or None) at `values`."""
        outputs = [self.probe.output] + ([self.eff] if self.eff is not None else [])
        out = self.evaluate(outputs, values)
        eff = _components(out[1], self.eff) if self.eff is not None else None
        return self.probe.read(out[0]), eff

    def jacobian(self, values, comps, kind="point", nudge=NUDGE):
        """(sample, __eff, columns) at `values`. columns[i] is how the
        quantity of `kind` changes per unit of component i in `comps`, all
        zeros when it doesn't move. A component a limit holds is nudged the
        other way."""
        base, eff = self.sample(values)
        delta = DELTAS[kind]
        columns = {i: [0.0, 0.0, 0.0] for i in comps}
        if base is None or (kind != "point" and base[1] is None):
            return base, eff, columns
        still = STILL * _scale(kind, base)
        for i in comps:
            for h in (nudge, -nudge):
                nudged = list(values)
                nudged[i] += h
                s, e = self.sample(nudged)
                if eff is not None and abs(e[i] - eff[i] - h) > abs(h) * 0.5:
                    continue
                if s is not None and (kind == "point" or s[1] is not None):
                    d = delta(s, base)
                    if _length(d) > still:
                        columns[i] = [x / h for x in d]
                break
        return base, eff, columns


class Track:
    """A parameter in a drag: its merged value at drag start (`raw`), the
    value the drag starts from (`start`: __eff of raw when that's a limit),
    the value set (`values`) and the value the graph uses (`shown`)."""

    def __init__(self, rig, param, probe, fixed=None):
        self.param = param
        self.raw = rig.value(param.name, param.type_name)
        pt = rig.target.parmTuple(param.name)
        self.offset = list(pt.eval()) if pt is not None else None
        self.blend = ra.blend(rig.target)
        if self.blend == 0:
            raise hou.OperationFailed(f"{rig.target.name()}'s Blend is 0")
        self.measure = Measure(rig, param, probe, fixed)
        self.warning = None
        start = self.raw
        if self.measure.eff is not None:
            first = self.measure.eff_at(self.raw)
            if self.measure.is_limit(first):
                start = first
            else:
                self.warning = f"{param.name}__eff isn't a limit, the drag uses its own value"
                self.measure.eff = None
        self.start = list(start)
        self.values = list(start)
        self.shown = list(start)

    @property
    def name(self):
        return self.param.name

    def offset_after(self):
        """The parameter's value after release, as the commit sets it."""
        return [o + (s - r) / self.blend for o, s, r in zip(self.offset, self.shown, self.raw)]

    def overrides(self):
        return self.measure.overrides(self.values)


def _log(name, mode, moves, times):
    """One line with the mean and max times per move."""
    if not times:
        return None
    parts = []
    for part in ("total", "values", "evaluation", "shapes", "drawing"):
        ms = [t[part] * 1000.0 for t in times]
        parts.append(f"{part} {sum(ms) / len(ms):.3f}/{max(ms):.3f}")
    evals = sum(t["evaluations"] for t in times) / len(times)
    return (f"{name} ({mode}): {moves} moves, ms per move (mean/max): "
            f"{', '.join(parts)}; {evals:.1f} measuring evaluations per move")


class Drag(Track):
    """A slider or pad drag: the value from the mouse in the drag mode, the
    value the graph uses (shown and committed), and per-move times."""

    def __init__(self, rig, control, param, grab, shapes, ray, mouse, to_screen, screen_only):
        origin, direction = ray
        super().__init__(rig, param, Probe(rig, control, grab, shapes))
        self.key = control.key
        size = len(self.raw)
        self.mouse = mouse
        self.moves = 0
        self.times = []
        # The drawn shapes of the last evaluation.
        self.shapes = None

        base, _, columns = self.measure.jacobian(self.start, range(size))
        if base is None:
            raise hou.OperationFailed(f"The grabbed point of {self.key} isn't in the evaluation.")
        self.point = base[0]
        self.columns = [columns[i] for i in range(size)]
        self.moving = [i for i in range(size) if any(self.columns[i])]
        view = direction.normalized()
        self.mode = "screen" if screen_only else param.drag
        self.normal = None
        if self.mode != "screen" and self.moving:
            self.normal = _plane_normal([hou.Vector3(self.columns[i]) for i in self.moving], view)
        if self.normal is None:
            self.mode = "screen"

        # Screen directions: the way a component moves the grabbed point,
        # else __xform's x or y.
        xform = _matrix(rig.evaluate([control.xform], self.measure.overrides(self.start))[0], control.xform)
        xform = xform * self.measure.probe.to_world
        eps = 1e-3 * max((self.point - origin).length(), 1e-6)
        self.dirs = []
        for i in range(size):
            axis_index = (1 if param.drag_axis == "y" else 0) if size == 1 else i
            if i in self.moving:
                axis = hou.Vector3(self.columns[i])
            else:
                axis = hou.Vector3(xform.at(axis_index, 0), xform.at(axis_index, 1), xform.at(axis_index, 2))
            self.dirs.append(_screen_direction(axis, self.point, view, eps, to_screen, axis_index))

    def warnings(self):
        return [self.warning] if self.warning else []

    def eff_outputs(self):
        return [self.measure.eff] if self.measure.eff is not None else []

    def shown_tracks(self):
        return [self]

    def changes(self):
        """{name: (end, raw)} to commit."""
        return {self.name: (self.shown, self.raw)} if self.moves else {}

    def evaluations(self):
        return self.measure.count

    def move(self, ray, mouse, to_screen):
        origin, direction = ray
        values = list(self.values)
        shift = mouse - self.mouse
        for i in range(len(values)):
            if self.mode == "screen" or i not in self.moving:
                values[i] = self.start[i] + shift.dot(self.dirs[i]) * self.param.px_scale
        if self.mode == "plane":
            hit = _ray_plane(origin, direction, self.point, self.normal)
            if hit is not None:
                step = solve([self.columns[i] for i in self.moving], list(hit - self.point))
                for i, s in zip(self.moving, step):
                    values[i] = self.start[i] + s
        elif self.mode == "follow":
            self._follow(values, origin, direction, mouse, to_screen)
        self.values = values
        self.moves += 1

    def _follow(self, values, origin, direction, mouse, to_screen):
        """Steps `values` to bring the grabbed point back under the mouse,
        measuring again before every step."""
        view = direction.normalized()
        for _ in range(FOLLOW_STEPS):
            base, eff, columns = self.measure.jacobian(values, self.moving)
            if base is None:
                return
            if eff is not None:
                for i in self.moving:
                    values[i] = eff[i]
            point = base[0]
            if (to_screen(point) - mouse).length() < FOLLOW_PX:
                return
            cols = [columns[i] for i in self.moving]
            if not any(any(c) for c in cols):
                return
            normal = _plane_normal([hou.Vector3(c) for c in cols if any(c)], view)
            hit = _ray_plane(origin, direction, point, normal) if normal is not None else None
            if hit is None:
                hit = _nearest_on_ray(origin, view, point)
            step = solve(cols, list(hit - point))
            if max(abs(s) for s in step) < 1e-12:
                return
            for i, s in zip(self.moving, step):
                values[i] += s

    def evaluated(self, effs):
        """Takes the values of eff_outputs() in the live evaluation."""
        if not effs:
            self.shown = list(self.values)
            return
        eff = effs[0]
        self.shown = list(eff)
        if self.mode == "follow":
            for i in self.moving:
                self.values[i] = eff[i]

    def log(self):
        return _log(self.name, self.mode, self.moves, self.times)


_AXES = (hou.Vector3(1.0, 0.0, 0.0), hou.Vector3(0.0, 1.0, 0.0), hou.Vector3(0.0, 0.0, 1.0))


def _handle_grab(shapes, key):
    """Where a handle probe starts: the control's first marker prim, else its
    shape, else its box."""
    parts = shapes.prims.get(key, {})
    prims = parts.get("marker") or parts.get("shape")
    return Grab(key, prims[0]) if prims else Grab(key)


def _at(m3, point):
    """Matrix4 of rotation `m3` moved to `point`."""
    m = hou.Matrix4(m3)
    for i in range(3):
        m.setAt(3, i, point[i])
    return m


def _euler_order(measure, values, columns):
    """(inner, middle, outer) component indices of a rotation measured as
    Euler angles: the outer axis turns with no other component, the middle
    one only with the outer. None when the axes don't tell."""
    units = [hou.Vector3(c).normalized() for c in columns]
    turns = [[False] * 3 for _ in range(3)]
    for k in range(3):
        turned = None
        for sign in (1.0, -1.0):
            nudged = list(values)
            nudged[k] += sign * ORDER_TURN / _length(columns[k])
            _, eff, cols = measure.jacobian(nudged, range(3), "orient")
            if eff is None or abs(eff[k] - nudged[k]) < 0.5 * abs(nudged[k] - values[k]):
                turned = cols
                break
        if turned is None or not all(any(turned[j]) for j in range(3)):
            return None
        for j in range(3):
            if j != k:
                turns[k][j] = (hou.Vector3(turned[j]).normalized() - units[j]).length() > ORDER_TOL
    counts = [sum(turns[k][j] for k in range(3)) for j in range(3)]
    outer = min(range(3), key=lambda j: counts[j])
    if counts[outer]:
        return None
    a, b = [j for j in range(3) if j != outer]
    if turns[a][b] != turns[b][a]:
        return (b, a, outer) if turns[a][b] else (a, b, outer)
    # Near gimbal lock the inner axis lines up with the outer one and only
    # the middle axis turns with the outer.
    if turns[outer][a] != turns[outer][b]:
        return (b, a, outer) if turns[outer][a] else (a, b, outer)
    return None


def _euler_axes(parent, angles, order):
    """World axes Euler `angles` in `order` turn about, under rotation
    `parent`: the outer one fixed in it, each inner one turned by the
    angles outside it."""
    axes = [None] * 3
    m = parent
    for letter in reversed(order):
        k = "xyz".index(letter)
        axes[k] = _AXES[k] * m
        m = hou.Matrix3(hou.hmath.buildRotateAboutAxis(_AXES[k], angles[k])) * m
    return axes


class HandleSetup:
    """The bound handle for a control with Vector3 parameters, measured at
    the current value: which part drags which parameter, where the handle
    sits, and its parameters.
    - A part drags its parameter when that moves the probe: its point
      (translate), orientation (rotate) or axis lengths (scale).
    - A parameter that moves nothing is dragged by translate when no other
      parameter has it: one unit of value per local unit of __xform (`free`).
    - The handle sits at the probe (a packed marker's origin, else
      __xform's) and shows the probe's frame (else __xform's) inside its
      parent, __frame (else that frame itself); a free control shows
      __xform. The handle's own alignment then gives local, parent and world.
    - Its angles are in a rotate parameter's measured Euler order, so its
      own gimbal mode shows the parameter's axes. When those axes match
      the measured ones (is_euler, checked when a drag starts), each handle
      angle is one component.
    - The parts and the order are measured once per build of the rig and
      probe, and kept in `cache` ({key: measurement}); each setup then only
      places the handle."""

    def __init__(self, rig, control, shapes, cache=None):
        self.key = control.key
        self.to_world = rig.to_world()
        self.probe = Probe(rig, control, _handle_grab(shapes, control.key), shapes, at_origin=True)
        params = control.handles.values()
        raw = {p.name: ra.typed_value(p.type_name, rig.value(p.name, p.type_name)) for p in params}
        current = {}
        for p in params:
            value = raw[p.name]
            if p.eff is not None:
                value = _components(rig.evaluate([p.eff], {p.name: value})[0], p.eff)
            current[p.name] = ra.typed_value(p.type_name, ra.components(value))

        token = (rig.build_id, self.probe.kind, self.probe.output)
        cached = cache.get(self.key) if cache is not None else None
        if cached is not None and cached[0] == token:
            _, self.parts, self.free, self.notes, self.order, self.ordered = cached
        else:
            self._measure(rig, control, current)
            # An order not found (near gimbal lock) is measured again next time.
            if cache is not None and (self.ordered or "rotate" not in self.parts):
                cache[self.key] = (token, self.parts, self.free, self.notes, self.order, self.ordered)

        outputs = [self.probe.output, control.xform] + ([control.frame] if control.frame is not None else [])
        out = rig.evaluate(outputs, current)
        sample = self.probe.read(out[0])
        if sample is None:
            raise hou.OperationFailed(f"The handle of {self.key} isn't in the evaluation.")
        self.point, frame = sample
        self.xform = _matrix(out[1], control.xform) * self.to_world
        local = frame if frame is not None else self.xform
        if self.free and len(self.parts) == 1:
            parent = local = self.xform
        elif control.frame is not None:
            parent = _matrix(out[2], control.frame) * self.to_world
        else:
            parent = local
        parent = _rotation(parent)
        self.parent_rotation = parent
        # The handle turns to the probe's frame inside its parent.
        turn = _rotation(local) * parent.inverted()
        angles = list(turn.extractRotates(self.order))
        for name, value in raw.items():
            rig.set_parm(name, value)

        self.parent = _at(parent, self.point) * self.to_world.inverted()
        self.parms = {
            "tx": 0.0, "ty": 0.0, "tz": 0.0,
            "rx": angles[0], "ry": angles[1], "rz": angles[2],
            "sx": 1.0, "sy": 1.0, "sz": 1.0, "uniform_scale": 1.0,
            "px": 0.0, "py": 0.0, "pz": 0.0,
            "pivot_rx": 0.0, "pivot_ry": 0.0, "pivot_rz": 0.0,
            "shear_xy": 0.0, "shear_xz": 0.0, "shear_yz": 0.0,
            "trs_order": 0, "xyz_order": ROTATE_ORDERS.index(self.order),
            "parent_xfo": 1,
        }
        for i in range(16):
            self.parms[f"parent_xfo{i:02d}"] = self.parent.at(i // 4, i % 4)

    def _measure(self, rig, control, current):
        """Which part drags which parameter, and the rotate parameter's Euler
        order (`ordered` when found), at the values `current`."""
        self.parts = {}
        self.free = False
        self.notes = []
        rotate = None
        still = []
        for part, p in control.handles.items():
            fixed = {k: v for k, v in current.items() if k != p.name}
            measure = Measure(rig, p, self.probe, fixed)
            values = ra.components(current[p.name])
            _, _, columns = measure.jacobian(values, range(3), PART_KINDS[part])
            if any(any(c) for c in columns.values()):
                self.parts[part] = p
                if part == "rotate":
                    rotate = (measure, values, [columns[i] for i in range(3)])
            else:
                still.append(p)
        still.sort(key=lambda p: p.name)
        if still and "translate" not in self.parts:
            p = still.pop(0)
            self.parts["translate"] = p
            self.free = True
            if p.handle != "translate":
                self.notes.append(f"{p.name} moves nothing, tagged {p.handle}: "
                                  f"translate drags it along {self.key}__xform's axes")
        self.notes += [f"{p.name} ({p.handle}) moves nothing and isn't dragged" for p in still]
        self.order, self.ordered = "xyz", False
        if rotate is not None and all(any(c) for c in rotate[2]):
            found = _euler_order(*rotate)
            if found:
                self.order = "".join("xyz"[i] for i in found)
                self.ordered = True

    def is_euler(self, columns, parms):
        """Whether each handle angle, at the handle parameters `parms`, turns
        about the axis the same component of the rotate parameter turns the
        probe about (`columns`, as Measure.jacobian gives them)."""
        if not self.ordered or not all(any(c) for c in columns):
            return False
        angles = [self.value(parms, n) for n in PART_PARMS["rotate"]]
        axes = _euler_axes(self.parent_rotation, angles, self.order)
        return all(1.0 - abs(a.dot(hou.Vector3(c).normalized())) < AXES_TOL for a, c in zip(axes, columns))

    def settings(self):
        """The handle settings that show only the parts with a parameter."""
        return " ".join(f"{part}({int(part in self.parts)})" for part in PARTS)

    def value(self, parms, name):
        return float(parms.get(name, self.parms[name]))

    def matrix(self, parms):
        """World transform of the handle with parameters `parms`."""
        def vector(*names):
            return tuple(self.value(parms, n) for n in names)

        uniform = self.value(parms, "uniform_scale")
        local = hou.hmath.buildTransform({
            "translate": vector("tx", "ty", "tz"),
            "rotate": vector("rx", "ry", "rz"),
            "scale": tuple(s * uniform for s in vector("sx", "sy", "sz")),
            "shear": vector("shear_xy", "shear_xz", "shear_yz"),
            "pivot": vector("px", "py", "pz"),
            "pivot_rotate": vector("pivot_rx", "pivot_ry", "pivot_rz"),
        }, "srt", self.order)
        return local * self.parent * self.to_world

    def changed(self, part, parms, start):
        return any(abs(self.value(parms, n) - self.value(start, n)) > 1e-9 for n in PART_PARMS[part])


class HandleDrag:
    """A drag on the bound handle. Each part's parameter gets a target from
    the handle's change since the drag started (the probe's point moved, its
    frame turned, its axes scaled) and is solved for it, as the parameter's
    drag mode says: `plane` measures once, `follow` on every move. A part is
    measured when it's first moved: a drag usually moves one."""

    def __init__(self, rig, setup, start):
        self.key = setup.key
        self.rig = rig
        self.setup = setup
        self.start = dict(start)
        self.start_inverted = setup.matrix(start).inverted()
        # The parameters' values until their part moves.
        self.raw = {p.name: ra.typed_value(p.type_name, rig.value(p.name, p.type_name))
                    for p in setup.parts.values()}
        # {part: Track} of the moved parts, in the order they moved.
        self.tracks = {}
        self.columns = {}
        self.euler = False
        out = rig.evaluate([setup.probe.output], self.raw)
        self.base = setup.probe.read(out[0])
        if self.base is None:
            raise hou.OperationFailed(f"The handle of {self.key} isn't in the evaluation.")
        self.center = self.base[0]
        self.moves = 0
        self.times = []
        self.shapes = None

    def _track(self, part):
        """The part's Track, measured the first time the part moves."""
        t = self.tracks.get(part)
        if t is not None:
            return t
        setup = self.setup
        p = setup.parts[part]
        fixed = {k: v for k, v in self.overrides().items() if k != p.name}
        t = self.tracks[part] = Track(self.rig, p, setup.probe, fixed)
        if t.param.drag == "plane" and not (setup.free and part == "translate"):
            _, _, columns = t.measure.jacobian(t.start, range(3), PART_KINDS[part])
            self.columns[part] = [columns[i] for i in range(3)]
        if part == "rotate" and setup.ordered:
            columns = self.columns.get("rotate")
            if columns is None:
                _, _, measured = t.measure.jacobian(t.start, range(3), "orient")
                columns = [measured[i] for i in range(3)]
            self.euler = setup.is_euler(columns, self.start)
        return t

    def _fix(self):
        """Each track evaluates with the others' current values."""
        values = self.overrides()
        for t in self.tracks.values():
            t.measure.fixed = {k: v for k, v in values.items() if k != t.name}

    def warnings(self):
        return [t.warning for t in self.tracks.values() if t.warning]

    def overrides(self):
        values = dict(self.raw)
        values.update({t.name: ra.typed_value(t.param.type_name, t.values) for t in self.tracks.values()})
        return values

    def eff_outputs(self):
        return [t.measure.eff for t in self.tracks.values() if t.measure.eff is not None]

    def evaluated(self, effs):
        effs = list(effs)
        for t in self.tracks.values():
            t.shown = list(effs.pop(0)) if t.measure.eff is not None else list(t.values)

    def shown_tracks(self):
        return list(self.tracks.values())

    def changes(self):
        return {t.name: (t.shown, t.raw) for t in self.tracks.values()}

    def evaluations(self):
        return sum(t.measure.count for t in self.tracks.values())

    def log(self):
        return _log(", ".join(t.name for t in self.shown_tracks()), "handle", self.moves, self.times)

    def move(self, parms):
        setup = self.setup
        delta = self.start_inverted * setup.matrix(parms)
        self.center = self.base[0] * delta
        self._fix()
        for part in setup.parts:
            if not setup.changed(part, parms, self.start):
                continue
            t = self._track(part)
            if part == "translate" and setup.free:
                shift = (self.center - self.base[0]) * hou.Matrix3(setup.xform).inverted()
                t.values = [s + d for s, d in zip(t.start, shift)]
                continue
            kind = PART_KINDS[part]
            if part == "translate":
                target = self.center
            elif part == "rotate":
                target = _rotation(self.base[1] * delta)
            else:
                # Handle axis i scales the probe frame's own axis i.
                ratios = [setup.value(parms, n) / (setup.value(self.start, n) or 1.0) for n in PART_PARMS[part]]
                target = [x * r * ratios[3] for x, r in zip(_axis_lengths(self.base[1]), ratios)]
            comps = list(range(3))
            if part == "rotate" and self.euler:
                # The handle's angles are the parameter's: a ring turns its
                # own component only.
                comps = [i for i, n in enumerate(PART_PARMS[part])
                         if abs(setup.value(parms, n) - setup.value(self.start, n)) > 1e-9] or comps
            if part in self.columns:
                step = solve([self.columns[part][i] for i in comps], _error(kind, target, self.base))
                values = list(t.start)
                for i, s in zip(comps, step):
                    values[i] += s
                t.values = values
            else:
                self._follow(t, kind, target, comps)
        self.moves += 1

    def _follow(self, track, kind, target, comps):
        """Steps the track's values towards `target`, measuring again before
        every step, each from __eff."""
        values = list(track.values)
        for _ in range(FOLLOW_STEPS):
            base, eff, columns = track.measure.jacobian(values, comps, kind)
            if base is None or (kind != "point" and base[1] is None):
                break
            if eff is not None:
                for i in comps:
                    values[i] = eff[i]
            error = _error(kind, target, base)
            if _length(error) <= HANDLE_TOL * _scale(kind, base):
                break
            step = solve([columns[i] for i in comps], error)
            if max(abs(s) for s in step) < 1e-12:
                break
            for i, s in zip(comps, step):
                values[i] += s
        track.values = values


class XformProbe:
    """Samples a control's __xform for Measure: (origin, frame) in the
    graph's space."""

    def __init__(self, output):
        self.output = output

    def read(self, out):
        if not isinstance(out, hou.Matrix4):
            return None
        return out.extractTranslates(), out


def _follow_to(measure, values, kind, target):
    """`values` stepped towards `target`, measured again before every step."""
    comps = range(len(values))
    values = list(values)
    for _ in range(SNAP_STEPS):
        base, eff, columns = measure.jacobian(values, comps, kind)
        if base is None or base[1] is None:
            break
        if eff is not None:
            values = list(eff)
        error = _error(kind, target, base)
        if _length(error) <= HANDLE_TOL * _scale(kind, base):
            break
        step = solve([columns[i] for i in comps], error)
        if max(abs(s) for s in step) < 1e-12:
            break
        values = [v + s for v, s in zip(values, step)]
    return values


def snap_values(rig, places):
    """({input: value}, notes): the translate and rotate parameters that put
    each control of `places` ({key: Matrix4 in the graph's space}) onto its
    transform, solved over all of them in turns (parents move children), and
    notes on the controls left off."""
    notes = []
    jobs = []
    for key, target in places.items():
        control = rig.controls.get(key)
        parts = {} if control is None else {k: p for k, p in control.handles.items() if k in ("translate", "rotate")}
        if not parts:
            notes.append(f"{key} not moved: no translate or rotate control parameter")
            continue
        jobs.append((control, parts, target))
    params = {p.name: p for _, parts, _ in jobs for p in parts.values()}
    values = {name: rig.value(name, p.type_name) for name, p in params.items()}

    def typed(skip=None):
        return {n: ra.typed_value(params[n].type_name, v) for n, v in values.items() if n != skip}

    def errors():
        out = rig.evaluate([c.xform for c, _, _ in jobs], typed())
        result = []
        for (control, _, target), m in zip(jobs, out):
            m = _matrix(m, control.xform)
            off = (m.extractTranslates() - target.extractTranslates()).length()
            turn = _length(_rotation_vector(_rotation(m).inverted() * _rotation(target)))
            result.append((control.key, off / max(1.0, target.extractTranslates().length()), turn))
        return result

    left = []
    for _ in range(SNAP_PASSES):
        for control, parts, target in jobs:
            probe = XformProbe(control.xform)
            for part, kind, goal in (("translate", "point", target.extractTranslates()),
                                     ("rotate", "orient", _rotation(target))):
                p = parts.get(part)
                if p is not None:
                    measure = Measure(rig, p, probe, typed(p.name))
                    values[p.name] = _follow_to(measure, values[p.name], kind, goal)
        left = [e for e in errors() if e[1] > SNAP_TOL or e[2] > SNAP_TOL]
        if not left:
            break
    notes += [f"{key} {off:.2g} from its target, turned {math.degrees(turn):.2g} deg" for key, off, turn in left]
    return typed(), notes


def commit_steps(node, changes, frame):
    """As commit_offsets, keyed: each component keeps its value at `frame`
    - 1 and gets the new one at `frame`."""
    blend = ra.blend(node)
    if blend == 0:
        return [f"{name} ({node.name()}'s Blend is 0)" for name in changes]
    kept = []
    for name, (end, raw) in changes.items():
        pt = node.parmTuple(name)
        if pt is None:
            kept.append(f"{name} (no parameter)")
            continue
        for parm, o, e, r in zip(pt, pt.eval(), end, raw):
            if not ra.set_step(parm, o + (e - r) / blend, frame):
                kept.append(f"{parm.name()} ({'locked' if parm.isLocked() else 'driven by an expression'})")
    return kept


class ActionContext:
    """What a control's click action gets: the control's key, whether to key
    (Shift was held), notes for the prompt, and the rig at the current frame:
    values of the graph inputs (all layers merged), Matrix4 outputs, controls
    solved onto transforms, and changes written through the edited layer."""

    def __init__(self, rig, key, setkeys):
        self.rig = rig
        self.key = key
        self.setkeys = setkeys
        self.notes = []
        rig.read_parms()

    def value(self, name):
        """Components of the Float, Vector2 or Vector3 graph input `name`."""
        type_name = self.rig.inputs.get(name)
        if type_name not in ra.PARM_SIZES:
            raise hou.OperationFailed(f"No Float, Vector2 or Vector3 graph input {name}")
        return self.rig.value(name, type_name)

    @contextlib.contextmanager
    def _inputs(self, inputs):
        """`inputs` ({graph input: value}) set for the evaluations inside,
        nothing committed."""
        if not inputs:
            yield
            return
        missing = [name for name in inputs if name not in self.rig.inputs]
        if missing:
            raise hou.OperationFailed(f"No graph input {', '.join(missing)}")
        for name, value in inputs.items():
            type_name = self.rig.inputs[name]
            if type_name in ra.PARM_SIZES:
                value = ra.typed_value(type_name, ra.components(value))
            self.rig.set_parm(name, value)
        try:
            yield
        finally:
            self.rig.read_parms()

    def xform(self, output, inputs=None):
        """The Matrix4 graph output `output`, or None without one. With
        `inputs` ({graph input: value}) as if those inputs had those values."""
        if _output(self.rig.outputs, output, "Matrix4") is None:
            return None
        with self._inputs(inputs):
            value = self.rig.evaluate([output])[0]
        return value if isinstance(value, hou.Matrix4) else None

    def snap(self, places, inputs=None):
        """{input: value} putting the controls of `places` ({key: Matrix4})
        onto their transforms. With `inputs` ({graph input: value}) solved
        as if those inputs had those values."""
        with self._inputs(inputs):
            values, notes = snap_values(self.rig, places)
        self.notes += notes
        return values

    def commit(self, values):
        """Writes `values` ({graph input: value}) through the edited layer, as a
        drag does; with setkeys as steps keyed on this frame and the one before."""
        self.rig.read_parms()
        changes = {}
        for name, value in values.items():
            changes[name] = (ra.components(value), self.value(name))
        if self.setkeys:
            kept = commit_steps(self.rig.target, changes, int(round(hou.frame())))
        else:
            kept = commit_offsets(self.rig.target, changes)
        if kept:
            self.notes.append(f"Kept their value: {', '.join(kept)}")


def commit_offsets(node, changes):
    """Release: each control parameter in `changes` ({name: (end, raw)})
    gets offset += (end - raw) / Blend, in one undo group. Returns the
    components that kept their value."""
    blend = ra.blend(node)
    if blend == 0:
        return [f"{name} ({node.name()}'s Blend is 0)" for name in changes]
    kept = []
    with hou.undos.group(f"Bru APEX Control: drag {', '.join(changes)}"):
        for name, (end, raw) in changes.items():
            pt = node.parmTuple(name)
            if pt is None:
                kept.append(f"{name} (no parameter)")
                continue
            want = [o + (e - r) / blend for o, e, r in zip(pt.eval(), end, raw)]
            for parm, w in zip(pt, want):
                if not ra.set_value(parm, w) and abs(parm.eval() - w) > 1e-9 * max(1.0, abs(w)):
                    kept.append(f"{parm.name()} ({'locked' if parm.isLocked() else 'driven by an expression'})")
    return kept


def _shape_drawable(scene_viewer, name, wire_color=None):
    """Control shapes drawn through other geometry, hidden without node guides."""
    drawable = hou.SimpleDrawable(scene_viewer, hou.Geometry(), name)
    if wire_color is None:
        drawable.setDisplayMode(hou.drawableDisplayMode.CurrentViewportMode)
    else:
        drawable.setDisplayMode(hou.drawableDisplayMode.WireframeMode)
        drawable.setWireframeColor(wire_color)
    drawable.setIsControl(True)
    drawable.setXray(True)
    drawable.setSnappable(False)
    drawable.enable(True)
    return drawable


def _show(drawable, geo):
    """`geo` in `drawable`, hidden without prims."""
    if geo is None or not geo.primCount():
        drawable.show(False)
        return
    drawable.setGeometry(geo)
    drawable.show(True)


def _numbers(values):
    return ", ".join(f"{v:.3f}" for v in values)


def _set_points(drawable, positions):
    geo = hou.Geometry()
    geo.createPoints(list(positions))
    drawable.setGeometry(geo)
    drawable.show(geo.pointCount() > 0)


class State(object):
    def __init__(self, state_name, scene_viewer):
        self.state_name = state_name
        self.sv = scene_viewer
        self.node = None
        self.rig = None
        self.shapes = None
        self.hover = None
        self._pending = False
        point = {"style": hou.drawableGeometryPointStyle.SmoothCircle}
        self.layer = _shape_drawable(scene_viewer, "bru_shapes")
        self.hover_layer = _shape_drawable(scene_viewer, "bru_hover", HOVER_WIRE)
        dots = {**point, "fade_factor": FADE}
        self.dots = hou.GeometryDrawable(
            scene_viewer, hou.drawableGeometryType.Point, "bru_dots",
            params={**dots, "color1": WHITE, "use_cd": True, "radius": 5})
        self.hover_dots = hou.GeometryDrawable(
            scene_viewer, hou.drawableGeometryType.Point, "bru_hover_dots",
            params={**dots, "color1": HOVER_COLOR, "use_cd": False, "radius": 7})
        box = {"style": hou.drawableGeometryPointStyle.SmoothCircle, "use_cd": False, "fade_factor": BOX_FADE}
        self.boxes = hou.GeometryDrawable(
            scene_viewer, hou.drawableGeometryType.Point, "bru_boxes",
            params={**box, "color1": SHAPE_COLOR, "radius": BOX_PX})
        self.hover_box = hou.GeometryDrawable(
            scene_viewer, hou.drawableGeometryType.Point, "bru_hover_box",
            params={**box, "color1": HOVER_COLOR, "radius": BOX_PX + 2})
        # While dragging: the live bind_geo output, its points when it has no
        # faces (a skeleton), and the value next to the cursor.
        self.live = hou.SimpleDrawable(scene_viewer, hou.Geometry(), "bru_live")
        self.live.setDisplayMode(hou.drawableDisplayMode.CurrentViewportMode)
        self.live.enable(True)
        self.live_points = hou.GeometryDrawable(
            scene_viewer, hou.drawableGeometryType.Point, "bru_live_points",
            params={**point, "color1": LIVE_POINT_COLOR, "radius": 4})
        self.text = hou.TextDrawable(scene_viewer, "bru_value")
        self._text = {}
        self.drag = None
        self._lines_only = None
        self._hidden = []
        # The graph the drawn shapes came from.
        self._drawn_graph = None
        # The last clicked control, the only one the prompt is about, and
        # messages from its last drag.
        self.focus = None
        self.notes = []
        # Rig-wide warnings, logged when they change.
        self._rig_warnings = None
        # The selected handle control, its HandleSetup, the control and parts
        # the handle shows, and the handle's parameters as last set or reported.
        self.handle = hou.Handle(scene_viewer, HANDLE)
        self.active = None
        self.setup = None
        self._settings = None
        self._handle_parms = {}
        self._handle_begun = False
        # Set when a handle drag is cancelled: its remaining events are ignored.
        self._ignore_handle = False
        # The edited layer below, while its events are watched.
        self._watched = None
        self._target_event = lambda **kwargs: self.onNodeChangeEvent(kwargs)
        # The bound node events can miss a change while the node hasn't cooked.
        self._node_event = lambda **kwargs: self.onNodeChangeEvent(kwargs)
        # {key: measurement} of the handle controls, see HandleSetup.
        self._handle_cache = {}
        # (view key, projection) of the last pick.
        self._fitted = None

    def onEnter(self, kwargs):
        self.node = kwargs["node"]
        self.node.addEventCallback(PARM_EVENTS, self._node_event)
        self.rig = Rig(self.node)
        self._handle_cache = {}
        self.focus = None
        self.notes = []
        self._rig_warnings = None
        self.update()

    def onExit(self, kwargs):
        if self.drag is not None:
            self._end_drag(keep=False, update=False)
        self._watch(None)
        try:
            self.node.removeEventCallback(PARM_EVENTS, self._node_event)
        except hou.Error:
            pass
        self.node = None
        self._hide()
        self.sv.clearPromptMessage()

    def onCommand(self, kwargs):
        # The move, rotate and scale tool keys pick the handle's mode.
        if kwargs["command"] == "switchHandleTool":
            args = kwargs["command_args"]["args"]
            tool = args.get("tool_name")
            if tool and self.setup is not None:
                self.handle.applySettings(tool)
            args["ret"] = 1

    def onStateToHandle(self, kwargs):
        if kwargs["handle"] == HANDLE and self.setup is not None:
            kwargs["parms"].update(self.setup.parms)
            self._handle_parms = dict(self.setup.parms)

    def onBeginHandleToState(self, kwargs):
        if kwargs["handle"] != HANDLE:
            return
        if isinstance(self.drag, HandleDrag):
            self._end_drag(keep=True)
        self._handle_begun = True
        self._ignore_handle = False

    def onHandleToState(self, kwargs):
        if kwargs["handle"] != HANDLE:
            return
        parms = kwargs["parms"]
        start = {**self._handle_parms, **(kwargs.get("prev_parms") or {})}
        self._handle_parms.update(parms)
        changed = sorted(DRAG_PARMS.intersection(kwargs.get("mod_parms") or ()))
        ui_event = kwargs.get("ui_event")
        reason = ui_event.reason() if ui_event is not None else None
        if not changed:
            return
        # Only a drag of the handle changes a value: the handle can also
        # report changes of its own (after a view change).
        if not self._handle_begun or reason not in (hou.uiEventReason.Active, hou.uiEventReason.Picked):
            if self.drag is None:
                values = ", ".join(f"{n} {start.get(n, 0.0):.4g} -> {parms[n]:.4g}" for n in changed)
                hou.logging.log(hou.logging.LogEntry(
                    f"Handle change outside a drag ignored ({reason}): {values}"), LOG_SOURCE)
            return
        if self.setup is None or self._ignore_handle or isinstance(self.drag, Drag):
            return
        if self.drag is None and not self._start_handle_drag(start):
            return
        self._move_handle(parms)

    def onEndHandleToState(self, kwargs):
        if kwargs["handle"] != HANDLE:
            return
        cancelled = self._ignore_handle
        self._handle_begun = False
        self._ignore_handle = False
        if isinstance(self.drag, HandleDrag):
            self._end_drag(keep=True)
        elif cancelled and self.setup is not None:
            # Back from where the cancelled drag left it.
            self.handle.update(True)

    def onDraw(self, kwargs):
        handle = kwargs["draw_handle"]
        if self._guides():
            for drawable in (self.dots, self.boxes, self.hover_dots, self.hover_box):
                drawable.draw(handle)
        if self.drag is not None:
            self.live_points.draw(handle)
            self.text.draw(handle, self._text)

    def onDrawInterrupt(self, kwargs):
        # Tumbling the view or scrubbing the timeline interrupts the state.
        self.onDraw(kwargs)

    def onMouseEvent(self, kwargs):
        ui_event = kwargs["ui_event"]
        reason = ui_event.reason()
        device = ui_event.device()
        if self.drag is not None:
            if device.isRightButton():
                self._cancel()
                return True
            if isinstance(self.drag, HandleDrag):
                return False
            if reason == hou.uiEventReason.Active:
                self._move(ui_event)
            elif reason in (hou.uiEventReason.Changed, hou.uiEventReason.Picked):
                self._end_drag(keep=True)
            return True
        if reason == hou.uiEventReason.Located:
            hit = self.pick(ui_event)
            self._set_hover(hit[0] if hit else None)
        elif reason == hou.uiEventReason.Start and device.isLeftButton():
            return self._click(ui_event)
        elif reason == hou.uiEventReason.Picked and not (device.isRightButton() or device.isMiddleButton()):
            # A quick click comes as Picked, without Start.
            return self._click(ui_event, drag=False)
        return False

    def onKeyEvent(self, kwargs):
        if self.drag is not None and kwargs["ui_event"].device().keyString() == "Esc":
            self._cancel()
            return True
        return False

    def onPlaybackChangeEvent(self, kwargs):
        if self.drag is not None:
            self._cancel()
        else:
            self.update()

    def onNodeChangeEvent(self, kwargs):
        if kwargs.get("event_type") in PARM_EVENTS and self.rig is not None:
            self.rig.parms_dirty = True
        # One edit can send several events: update once, after they are handled.
        if self._pending:
            return
        self._pending = True
        if hou.isUIAvailable():
            import hdefereval
            hdefereval.executeDeferred(self._deferred_update)
        else:
            self._deferred_update()

    def _deferred_update(self):
        # A drag ends with an update of its own.
        if self._pending and self.node is not None and self.drag is None:
            self.update()
            self.sv.curViewport().draw()

    def _click(self, ui_event, drag=True):
        """Selects the picked control when it has handle parameters, else
        deselects; with `drag`, then starts a slider or pad drag on it, else
        runs its click action, if it has one."""
        if self.shapes is None:
            # The prompt says why nothing is drawn.
            return False
        hit = self.pick(ui_event)
        control = self.rig.controls.get(hit[0]) if hit else None
        focus = control.key if control is not None else None
        if focus != self.focus:
            self.focus = focus
            self.notes = []
        key = focus if control is not None and control.handles else None
        if key != self.active:
            self.active = key
            self.update()
            ui_event.curViewport().draw()
        else:
            self._show_prompt()
        if drag and control is not None and any(p.kind in ("slider", "pad") for p in control.params):
            return self._start_drag(ui_event)
        if not drag and control is not None and self.run_action(control.key, ui_event.device().isShiftKey()):
            ui_event.curViewport().draw()
        return control is not None

    def run_action(self, key, setkeys=False):
        """Runs the click action of control `key` (see ra.control_action) in
        one undo step, and shows its message. False without one."""
        found = ra.control_action(self.rig.graph, key)
        if found is None:
            return False
        path, settings = found
        try:
            function = ra.action_function(path)
            context = ActionContext(self.rig, key, setkeys)
            with hou.undos.group(f"Bru APEX Control: {key} action"):
                message = function(context, settings)
        # The action is any Python function: its error goes to the prompt.
        except Exception as e:
            self.update()
            self._prompt_error(e)
            return True
        self.notes = ([str(message)] if message else []) + context.notes
        self.update()
        return True

    def _cancel(self):
        if isinstance(self.drag, HandleDrag):
            self._ignore_handle = True
        self._end_drag(keep=False)

    def _start_drag(self, ui_event):
        """Starts a slider or pad drag on what the click picks."""
        hit = self.pick(ui_event)
        if hit is None:
            return False
        key, grab = hit
        control = self.rig.controls.get(key)
        param = next((p for p in control.params if p.kind in ("slider", "pad")), None) if control else None
        if param is None:
            return False
        viewport = ui_event.curViewport()
        ray = ui_event.ray()
        self.notes = []
        try:
            self.rig.read_parms()
            self.drag = Drag(self.rig, control, param, grab, self.shapes, ray,
                             viewport.mapToScreen(ray[0]), viewport.mapToScreen,
                             _menu(self.node, "drag_mode", "per_control") == "screen")
        except (hou.Error, RuntimeError) as e:
            self._prompt_error(e)
            return True
        self._seed_drag_shapes()
        self.notes += self.drag.warnings()
        self.hover = key
        self._lines_only = None
        self._show_cooked(False)
        try:
            self._draw_drag(self.drag.mouse)
        except (hou.Error, RuntimeError) as e:
            self._end_drag(keep=False)
            self._prompt_error(e)
            return True
        self.sv.setPromptMessage(
            ". ".join([f"{self._title()}: dragging {param.name} ({self.drag.mode})"] + self.notes),
            hou.promptMessageType.Warning if self.notes else hou.promptMessageType.Message)
        viewport.draw()
        return True

    def _move(self, ui_event):
        drag = self.drag
        viewport = ui_event.curViewport()
        ray = ui_event.ray()
        mouse = viewport.mapToScreen(ray[0])
        count = drag.evaluations()
        start = time.perf_counter()
        try:
            drag.move(ray, mouse, viewport.mapToScreen)
            values = time.perf_counter()
            times = self._draw_drag(mouse)
        except (hou.Error, RuntimeError) as e:
            self._end_drag(keep=False)
            self._prompt_error(e)
            return
        times.update(total=time.perf_counter() - start, values=values - start,
                     evaluations=drag.evaluations() - count)
        drag.times.append(times)
        viewport.draw()

    def _start_handle_drag(self, start):
        """Starts a drag of the selected control by the handle, whose
        parameters were `start`."""
        self.notes = []
        try:
            self.rig.read_parms()
            self.drag = HandleDrag(self.rig, self.setup, start)
        except (hou.Error, RuntimeError) as e:
            self._ignore_handle = True
            self._prompt_error(e)
            return False
        ra.hold_cache_fill()
        self._seed_drag_shapes()
        self.hover = self.setup.key
        self._lines_only = None
        self._show_cooked(False)
        self._handle_prompt()
        return True

    def _handle_prompt(self):
        self.sv.setPromptMessage(
            ". ".join([f"{self._title()}: dragging the {self.setup.key} handle"] + self.notes),
            hou.promptMessageType.Warning if self.notes else hou.promptMessageType.Message)

    def _seed_drag_shapes(self):
        """The idle shapes, for the drag to move instead of splitting them again."""
        if self.shapes is not None and self._drawn_graph == self.rig.graph_id:
            self.drag.shapes = self.shapes

    def _move_handle(self, parms):
        drag = self.drag
        viewport = self.sv.curViewport()
        count = drag.evaluations()
        start = time.perf_counter()
        try:
            drag.move(parms)
            values = time.perf_counter()
            times = self._draw_drag(viewport.mapToScreen(drag.center))
        except (hou.Error, RuntimeError) as e:
            self._cancel()
            self._prompt_error(e)
            return
        # Parts are measured when they first move, warnings with them.
        new = [w for w in drag.warnings() if w not in self.notes]
        if new:
            self.notes += new
            self._handle_prompt()
        times.update(total=time.perf_counter() - start, values=values - start,
                     evaluations=drag.evaluations() - count)
        drag.times.append(times)
        viewport.draw()

    def _draw_drag(self, mouse):
        """Live evaluation with the dragged value: the bind_geo preview, the
        shapes per Shapes While Dragging and the value next to the cursor.
        Returns its times."""
        drag, rig = self.drag, self.rig
        ra.hold_cache_fill()
        show = _menu(self.node, "drag_shapes", "all")
        start = time.perf_counter()
        controls, shapes_outputs = [], []
        if show != "none":
            controls = [c for c in rig.shown().values()
                        if c.draggable and (show == "all" or c.key == drag.key)]
            shapes_outputs = rig.shapes_outputs()
        geo_output = rig.geometry_output(self.node.evalParm("bind_geo"))
        effs = drag.eff_outputs()
        out = rig.evaluate([c.xform for c in controls], drag.overrides())
        xforms = {c.key: m for c, m in zip(controls, out) if isinstance(m, hou.Matrix4)}
        lives = [geo_output] if geo_output is not None else []
        out = rig.evaluate(lives + shapes_outputs + effs)
        drag.evaluated([_components(v, n) for v, n in zip(out[len(out) - len(effs):], effs)])
        live = out[0] if lives else None
        if isinstance(live, hou.Geometry) and self.node.evalParm("recompute_normals"):
            live = _with_normals(live, self.node.evalParm("cusp_angle"))
        sources = [(n, g) for n, g in zip(shapes_outputs, out[len(lives):]) if isinstance(g, hou.Geometry)]
        evaluated = time.perf_counter()

        # The first evaluation of a drag splits the shapes; later ones reuse that.
        to_world = rig.to_world()
        shapes = None
        if show != "none":
            if drag.shapes is not None:
                shapes = drag.shapes.moved(sources, xforms, to_world, rig.shown())
            if shapes is None:
                shapes = Shapes(sources, xforms, to_world, rig.shown())
        built = time.perf_counter()

        if shapes is None:
            self._hide_shapes()
        else:
            self.shapes = drag.shapes = shapes
            self._draw_shapes(None if show == "all" else drag.key)
            self._show_hover()
        if isinstance(live, hou.Geometry):
            self.live.setGeometry(live)
            self.live.setTransform(to_world)
            self.live.show(True)
            if self._lines_only is None:
                self._lines_only = not any(
                    isinstance(p, hou.Face) and p.isClosed() and p.numVertices() > 2
                    for p in live.iterPrims())
            if self._lines_only:
                self.live_points.setGeometry(live)
                self.live_points.setTransform(to_world)
            self.live_points.show(self._lines_only)
        else:
            self.live.show(False)
            self.live_points.show(False)
        # The value the graph gets, then the parameter's value after release.
        texts = []
        for t in drag.shown_tracks():
            text = f"{t.name}  {_numbers(t.shown)}"
            if t.offset is not None:
                text += f"  ({rig.target.name()} {_numbers(t.offset_after())})"
            texts.append(text)
        self._text = {"text": "    ".join(texts),
                      "translate": hou.Vector3(mouse[0] + TEXT_OFFSET[0], mouse[1] + TEXT_OFFSET[1], 0.0)}
        self.text.show(True)
        return {"evaluation": evaluated - start, "shapes": built - evaluated,
                "drawing": time.perf_counter() - built}

    def _end_drag(self, keep, update=True):
        """Release (`keep`: commit the value) or cancel, then idle again."""
        drag, self.drag = self.drag, None
        ra.release_cache_fill()
        self.live.show(False)
        self.live_points.show(False)
        self.text.show(False)
        self._show_cooked(True)
        message = drag.log()
        if message:
            hou.logging.log(hou.logging.LogEntry(message), LOG_SOURCE)
        changes = drag.changes() if keep else {}
        if changes:
            kept = commit_offsets(self.rig.target, changes)
            if kept:
                self.notes.append(f"Kept their value: {', '.join(kept)}")
        if update:
            self.update()

    def _show_cooked(self, visible):
        """Hides the cooked geometry while dragging, in this viewer only: the
        displayed SOP and the node itself, whichever the viewport shows."""
        if visible:
            for sop in self._hidden:
                try:
                    self.sv.setGeometryVisibility(sop, True)
                except hou.Error:
                    pass
            self._hidden = []
            return
        sops = [self.node]
        obj = self.node.creator()
        shown = obj.displayNode() if isinstance(obj, hou.ObjNode) else None
        if shown is not None and shown != self.node:
            sops.insert(0, shown)
        for sop in sops:
            try:
                self.sv.setGeometryVisibility(sop, False)
                self._hidden.append(sop)
            except hou.Error:
                pass

    def _prompt_error(self, e):
        message = e.instanceMessage() if isinstance(e, hou.Error) else str(e)
        self.sv.setPromptMessage(message, hou.promptMessageType.Error)

    def pick(self, ui_event):
        """(key, Grab) of what a click picks, or None. Nothing while the
        control shapes are hidden with the node guides."""
        if self.shapes is None or not self._guides():
            return None
        origin, direction = ui_event.ray()
        viewport = ui_event.curViewport()
        return self.shapes.pick(origin, direction, viewport.mapToScreen(origin), viewport.mapToScreen,
                                self._fit(viewport))

    def _fit(self, viewport):
        """A _projector that reuses the last fit while the view is the same."""
        key = (viewport.viewTransform().asTuple(), viewport.ndcToCameraTransform().asTuple(),
               tuple(viewport.size()))

        def fit(to_screen, origin, view, distance, check):
            if self._fitted is not None and self._fitted[0] == key:
                project = self._fitted[1]
                # One point checked against the real mapping.
                p = check[len(check) // 2]
                screen, front = project(p[None])
                if front[0] and np.abs(screen[0] - tuple(to_screen(hou.Vector3(*p.tolist())))).max() <= 1e-2:
                    return project
            project = _projector(to_screen, origin, view, distance, check)
            self._fitted = (key, project) if project is not None else None
            return project
        return fit

    def _set_hover(self, key):
        if key == self.hover:
            return
        self.hover = key
        self._show_hover()
        self.sv.curViewport().draw()

    def _guides(self):
        """Whether the viewport shows node guides, which the control shapes go with."""
        return self.sv.curViewport().settings().guideEnabled(hou.viewportGuide.NodeGuides)

    def _draw_shapes(self, key=None):
        """The shapes, or only the control `key`'s, and the boxes."""
        shapes = self.shapes
        _show(self.layer, shapes.drawn(key))
        _show(self.dots, shapes.dots(shapes.keep if key is None else shapes.prims_of(key)))
        _set_points(self.boxes, shapes.boxes.values())

    def _show_hover(self):
        shapes, key = self.shapes, self.hover
        prims = shapes.pickable.get(key, [])
        _show(self.hover_layer, _kept(shapes.geo, prims) if prims else None)
        _show(self.hover_dots, shapes.dots(prims))
        _set_points(self.hover_box, [shapes.boxes[key]] if key in shapes.boxes else [])

    def _hide_shapes(self):
        for drawable in (self.layer, self.hover_layer, self.dots, self.hover_dots, self.boxes, self.hover_box):
            drawable.show(False)

    def _hide(self):
        self.shapes = self.hover = self.setup = None
        self._hide_shapes()
        self._show_handle(False)

    def _show_handle(self, visible):
        try:
            self.handle.show(visible)
        except hou.Error:
            pass

    def _place_handle(self):
        """Measures the selected control and moves the handle to it. Returns
        notes for the prompt."""
        control = self.rig.controls.get(self.active) if self.active else None
        self.setup = None
        if control is None or not control.handles:
            self.active = self._settings = None
            self._show_handle(False)
            return []
        try:
            self.setup = HandleSetup(self.rig, control, self.shapes, self._handle_cache)
        except (hou.Error, RuntimeError) as e:
            self._show_handle(False)
            return [e.instanceMessage() if isinstance(e, hou.Error) else str(e)]
        self._show_parts()
        self.handle.update(True)
        self._show_handle(True)
        return list(self.setup.notes)

    def _log_rig(self, warnings):
        if warnings == self._rig_warnings:
            return
        self._rig_warnings = warnings
        source = self.node.path()
        if self.rig.target != self.node:
            source += f" (editing {self.rig.target.path()})"
        for w in warnings:
            hou.logging.log(hou.logging.LogEntry(
                f"{source}: {w}", severity=hou.severityType.Warning), LOG_SOURCE)

    def _title(self):
        target = self.rig.target
        return "Bru APEX Control" if target == self.node else f"Bru APEX Control (editing {target.name()})"

    def _watch(self, target):
        """Watches `target` for edits: the state's node hears of them only
        when it has cooked since the last one."""
        if target is not None and target == self.node:
            target = None
        try:
            if target == self._watched:
                return
        except hou.ObjectWasDeleted:
            pass
        if self._watched is not None:
            try:
                self._watched.removeEventCallback(TARGET_EVENTS, self._target_event)
            except hou.Error:
                pass
        self._watched = target
        if target is not None:
            target.addEventCallback(TARGET_EVENTS, self._target_event)

    def _show_prompt(self, hints=()):
        """The prompt, about the focused control only."""
        key = self.focus
        if key is None:
            message = f"{self._title()}: click a control"
            if self._rig_warnings:
                message += f". Rig warnings in the Log Viewer ({LOG_SOURCE})"
            self.sv.setPromptMessage(message, hou.promptMessageType.Message)
            return
        warnings = self.rig.check(key) + self.notes
        hints = list(hints)
        if self.shapes is not None and key in self.shapes.boxes:
            hints.append("No shape, drawn as a box")
        self.sv.setPromptMessage(
            ". ".join([f"{self._title()}: {key}"] + warnings + hints),
            hou.promptMessageType.Warning if warnings else hou.promptMessageType.Message)

    def _show_parts(self):
        """Shows only the handle parts the selected control has: the others'
        parms are disabled, which hides them, and the modes are set again
        (enabling parms doesn't restore a mode). Only when the control or its
        parts change, so a mode picked with Y stays."""
        shown = (self.setup.key, tuple(self.setup.parts))
        if shown == self._settings:
            return
        on = [n for part in PARTS if part in self.setup.parts for n in PART_PARMS[part]]
        off = [n for part in PARTS if part not in self.setup.parts for n in PART_PARMS[part]]
        self.handle.disableParms(off + list(UNUSED_PARMS))
        # An empty list would mean every parm.
        if on:
            self.handle.enableParms(on)
        self.handle.applySettings(self.setup.settings())
        self._settings = shown

    def _idle_shapes(self, sources, xforms):
        """Shapes of an idle evaluation: the last ones moved, while the graph
        and the shapes' prims and controls stay the same."""
        to_world = self.rig.to_world()
        shapes = None
        # A new graph can change the topology without changing what moved() compares.
        if self.shapes is not None and self.rig.graph_id == self._drawn_graph:
            shapes = self.shapes.moved(sources, xforms, to_world, self.rig.shown())
        return shapes or Shapes(sources, xforms, to_world, self.rig.shown())

    def update(self):
        """Idle evaluation: the control shapes, the handle, and the rig check
        in the prompt."""
        self._pending = False
        target, reason = ra.edit_target(self.node)
        # A named layer that can't be edited is watched too: unbypassing it fixes that.
        self._watch(target or self.node.parm("edit_layer").evalAsNode())
        if target is None:
            # Editing another layer than the one named would key the wrong one.
            self._hide()
            self.sv.setPromptMessage(f"Bru APEX Control: {reason}", hou.promptMessageType.Warning)
            return
        self.rig.target = target
        try:
            self.rig.refresh()
            self.rig.read_parms()
            xforms, sources = self.rig.evaluate_idle()
            rig_warnings = self.rig.check_rig(sources)
            shapes = self._idle_shapes(sources, xforms)
        except (hou.Error, RuntimeError) as e:
            self._hide()
            self._prompt_error(e)
            return
        self._log_rig(rig_warnings)
        self.shapes = shapes
        if self.hover not in shapes.pickable and self.hover not in shapes.boxes:
            self.hover = None
        if self.focus not in self.rig.shown():
            self.focus = None
            self.notes = []
        if self.active in self.rig.hidden:
            self.active = None
        self._drawn_graph = self.rig.graph_id
        self._draw_shapes()
        self._show_hover()
        self._show_prompt(self._place_handle())


def createViewerStateTemplate():
    hou.logging.createSource(LOG_SOURCE)
    template = hou.ViewerStateTemplate(
        STATE_NAME, "Bru APEX Control", hou.sopNodeTypeCategory()
    )
    template.bindFactory(State)
    template.bindPlaybackChangeEvent()
    template.bindNodeChangeEvent(NODE_EVENTS)
    template.bindHandle("xform", HANDLE, cache_previous_parms=True)
    template.bindIcon("MISC_python")
    return template
