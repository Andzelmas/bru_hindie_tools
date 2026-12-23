"""Logic of the bru::rig_animate HDA: graph lookups (shared with its viewer
state), the control list the merge reads, the layers it can edit, Add
Parameter, the layer tools, Zero Controls and the controls' click actions."""

import collections
import importlib
import re
import time

import apex
import hou

CONTROL_TAG = "control"
CONTROLS_LABEL = "Controls"
PARM_SIZES = {"Float": 1, "Vector2": 2, "Vector3": 3}
TYPE_BY_SIZE = {size: name for name, size in PARM_SIZES.items()}
CHANNEL_SUFFIXES = ("_t", "_r", "_s")
TRANSFORM_CHANNELS = ("t", "r", "s")
HANDLE_PARTS = {"t": "translate", "r": "rotate", "s": "scale"}
GEO_OUTPUT_TYPES = ("Geometry", "ApexGraphHandle")
CONTROLS_GEO = "Control.shp"
PARMS_INPUT = 1
PARMS_OUTPUT = 1
EVALUATED_OUTPUT = 0
# Inner node holding the Geometry input.
GEO_SOP = "output3"
PX_SCALE = 0.01
_PARM_NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*$")


# Graph

def graph_geometry(node):
    sop = node.node("GRAPH")
    geo = sop.geometry()
    if sop.errors():
        raise hou.OperationFailed(sop.errors()[0])
    return geo


def geometry_id(geo):
    """Stays the same when a recook gives the same data, unlike vexAttribDataId()."""
    return (geo.topologyDataId(), geo.primitiveIntrinsicsDataId()) + tuple(
        (a.name(), a.dataId())
        for attribs in (geo.pointAttribs(), geo.vertexAttribs(), geo.primAttribs(), geo.globalAttribs())
        for a in attribs)


def load_graph(node):
    graph = apex.Graph()
    graph.loadFromGeometry(graph_geometry(node))
    return graph


def graph_inputs(graph):
    """{name: type name} of the graph's inputs."""
    return {graph.portName(p): graph.portTypeName(p) for p in graph.inputPorts()}


def output_types(graph):
    """{name: type name} of the graph's outputs."""
    return {graph.portName(p): graph.portTypeName(p) for p in graph.outputPorts()}


def geometry_outputs(graph):
    return [graph.portName(p) for p in graph.outputPorts()
            if graph.portTypeName(p) in GEO_OUTPUT_TYPES]


def controls_geo(node):
    """Names of the graph outputs holding the control shapes, without repeats."""
    parm = node.parm("controls_geo")
    text = parm.evalAsString() if parm else CONTROLS_GEO
    return list(dict.fromkeys(text.split()))


def control_key(outputs, name, type_name):
    """`name`, or for a Vector3 `name` without a trailing _t/_r/_s when the
    graph has no `<name>__xform` / `<name>__frame` output. `outputs` holds
    the names of the graph's outputs."""
    def found(key):
        return f"{key}__xform" in outputs or f"{key}__frame" in outputs

    if type_name == "Vector3" and not found(name):
        for suffix in CHANNEL_SUFFIXES:
            if name.endswith(suffix) and found(name[: -len(suffix)]):
                return name[: -len(suffix)]
    return name


def transform_target(graph, name):
    """(node, channel) of the TransformObject `t`/`r`/`s` port that graph input
    `name` feeds, following wires through nodes with one wired input.
    None unless exactly one is found."""
    port = graph.findGraphInputPort(name)
    if not graph.isValidPortID(port):
        return None
    found = set()
    seen = set()
    todo = list(graph.connectedPorts(port))
    while todo:
        port = todo.pop()
        node = graph.portNode(port)
        if graph.callbackName(node) == "TransformObject":
            if graph.portName(port) in TRANSFORM_CHANNELS:
                found.add((node, graph.portName(port)))
            continue
        if node in seen:
            continue
        seen.add(node)
        wired = [p for p in graph.getInputPorts(node) if graph.connectedPorts(p)]
        if len(wired) == 1:
            for out in graph.getOutputPorts(node):
                todo += graph.connectedPorts(out)
    return found.pop() if len(found) == 1 else None


# Controls

def _is_tagged(tmpl):
    return tmpl.tags().get(CONTROL_TAG, "0") not in ("", "0")


def is_control(pt):
    return _is_tagged(pt.parmTemplate())


def parm_type(size):
    return "float" if size == 1 else f"float{size}"


def float_parm_tuples(node):
    """Spare float parm tuples of size 1 to 3, in any folder."""
    result = []
    for pt in node.parmTuples():
        if not pt.isSpare():
            continue
        tmpl = pt.parmTemplate()
        if tmpl.type() == hou.parmTemplateType.Float and tmpl.numComponents() in TYPE_BY_SIZE:
            result.append(pt)
    return result


def control_parm_tuples(node):
    """The float_parm_tuples tagged `control`."""
    return [pt for pt in float_parm_tuples(node) if is_control(pt)]


def components(value):
    if isinstance(value, (int, float)):
        return [float(value)]
    return [float(v) for v in value]


def typed_value(type_name, values):
    if type_name == "Float":
        return float(values[0])
    if type_name == "Vector2":
        return hou.Vector2(values)
    return hou.Vector3(values)


def sync_control_names(node):
    """Writes the control parameters' names into the hidden `control_names`,
    the parameter filter of the merge's Attribute from Parameters node."""
    parm = node.parm("control_names")
    if parm is None:
        return
    names = " ".join(pt.name() for pt in control_parm_tuples(node))
    if parm.evalAsString() != names:
        parm.set(names)


# Layers

def is_layer(node):
    return node.type().nameComponents()[1:3] == ("bru", "rig_animate")


def _input(node, index):
    """(node, output index) wired into input `index`, through dots."""
    for c in node.inputConnections():
        if c.inputIndex() == index:
            return c.inputNode(), c.outputIndex()
    return None, None


def layers_below(node):
    """Layers whose offsets reach `node`'s Parms input unchanged, nearest
    first, lazily: through layers (Parms to Parms, bypassed ones too) and
    Nulls only."""
    node, out = _input(node, PARMS_INPUT)
    while node is not None:
        if is_layer(node) and out == PARMS_OUTPUT:
            yield node
            node, out = _input(node, PARMS_INPUT)
        elif node.type().name() == "null":
            node, out = _input(node, 0)
        else:
            return


def blend(node):
    """The layer's Blend: what its control parameters are scaled by in the merge."""
    parm = node.parm("blend")
    return parm.eval() if parm is not None else 1.0


def edit_target(node):
    """(layer the state edits, None), or (None, why there is none)."""
    parm = node.parm("edit_layer")
    path = parm.evalAsString().strip()
    target = parm.evalAsNode() if path else node
    if target is None:
        return None, f"Edit Layer: no node '{path}'"
    if target != node:
        if target not in layers_below(node):
            return None, f"{target.name()} isn't a layer below {node.name()}"
        if target.isBypassed():
            return None, f"{target.name()} is bypassed"
    if blend(target) == 0:
        return None, f"{target.name()}'s Blend is 0"
    return target, None


# Add Parameter

# Property of the node named <key> holding its controls' settings.
SETTINGS_PROP = "bructrl_settings"
SETTING_TAGS = ("drag", "px_scale", "drag_axis", "handle")
FOLDER_SETTING = "folder"
# Inputs Add Parameter never adopts (snap targets).
HIDDEN_SETTING = "hidden"
# Asks before adding more new parameters than this.
CONFIRM_COUNT = 500
LISTED = 10

ControlInput = collections.namedtuple("ControlInput", "name type_name key tags folder")


def default_tags(graph, name, type_name):
    tags = {CONTROL_TAG: "1", "drag": "plane"}
    if type_name == "Vector3":
        # The handle part from the TransformObject port the input feeds.
        target = transform_target(graph, name)
        tags["handle"] = HANDLE_PARTS[target[1]] if target else "translate"
    else:
        tags["px_scale"] = str(PX_SCALE)
    return tags


def _as_dict(value):
    if isinstance(value, apex.Dict):
        value = value.asDict()
    return value if isinstance(value, dict) else {}


def control_settings(graph, nodes, name, key):
    """Settings of graph input `name`: the settings property of the node
    `key` ({name: node}), with its entry under `name` over them."""
    node = nodes.get(key)
    if node is None:
        return {}
    props = graph.getNodeProperties(node)
    if not props.contains(SETTINGS_PROP):
        return {}
    found = _as_dict(props.get(SETTINGS_PROP))
    settings = {k: v for k, v in found.items() if not isinstance(v, dict)}
    settings.update(_as_dict(found.get(name)))
    return settings


def folder_parts(text):
    return tuple(p.strip() for p in str(text).split("/") if p.strip())


def control_inputs(graph):
    """ControlInputs of the graph inputs that can be controls, with the tags
    and folder parts (None without) of their settings."""
    outputs = output_types(graph)
    nodes = {graph.nodeName(n): n for n in graph.matchNodes("/*")}
    result = []
    for name, type_name in graph_inputs(graph).items():
        if type_name not in PARM_SIZES:
            continue
        key = control_key(outputs, name, type_name)
        settings = control_settings(graph, nodes, name, key)
        if settings.get(HIDDEN_SETTING):
            continue
        tags = {k: str(settings[k]) for k in SETTING_TAGS if k in settings}
        folder = folder_parts(settings.get(FOLDER_SETTING, "")) or None
        result.append(ControlInput(name, type_name, key, tags, folder))
    return result


def _folder_match(word, folder):
    want = folder_parts(word)
    return len(folder) >= len(want) and all(
        hou.text.patternMatch(w, f, ignore_case=True) for w, f in zip(want, folder))


def matches(pattern, name, folder):
    """Whether the Houdini pattern `pattern` matches input `name`. Its words
    starting with / match `folder`, the input's folder parts, and subfolders."""
    hit = False
    for word in pattern.split():
        exclude = word.startswith("^")
        if exclude:
            word = word[1:]
        if word.startswith("/"):
            found = folder is not None and _folder_match(word, folder)
        else:
            found = hou.text.patternMatch(word, name)
        if found:
            hit = not exclude
    return hit


def _is_folder(tmpl):
    return tmpl.type() == hou.parmTemplateType.Folder


def _find_folder(entries, label):
    for tmpl in entries:
        if _is_folder(tmpl):
            if tmpl.label() == label:
                return tmpl
            found = _find_folder(tmpl.parmTemplates(), label)
            if found:
                return found
    return None


def _all_names(entries):
    names = set()
    for tmpl in entries:
        names.add(tmpl.name())
        if _is_folder(tmpl):
            names |= _all_names(tmpl.parmTemplates())
    return names


def _folder_chains(entries, chain=()):
    """{parameter name: ((label, name) of each folder holding it, outermost first)}."""
    result = {}
    for tmpl in entries:
        if _is_folder(tmpl):
            result.update(_folder_chains(tmpl.parmTemplates(), chain + ((tmpl.label(), tmpl.name()),)))
        else:
            result[tmpl.name()] = chain
    return result


def _below_controls(chain):
    """The part of `chain` inside the Controls folder, None outside it."""
    labels = [label for label, _ in chain]
    if CONTROLS_LABEL not in labels:
        return None
    return chain[labels.index(CONTROLS_LABEL) + 1:]


def _free_name(is_taken, base):
    name, i = base, 1
    while is_taken(name):
        i += 1
        name = f"{base}{i}"
    return name


def _new_controls_folder(ptg):
    return hou.FolderParmTemplate(
        _free_name(ptg.find, "controls"), CONTROLS_LABEL, folder_type=hou.folderType.Tabs)


def _new_folder(label, taken):
    base = re.sub(r"[^A-Za-z0-9_]", "_", label)
    if not _PARM_NAME.match(base):
        base = f"_{base}"
    name = _free_name(taken.__contains__, f"{base}_folder")
    taken.add(name)
    return hou.FolderParmTemplate(name, label, folder_type=hou.folderType.Collapsible)


def _insert_before_state(ptg, tmpl):
    """Before the State folder, found by its drag_mode parm, since instances
    rename their asset folders."""
    try:
        anchor = ptg.containingFolder("drag_mode")
    except hou.OperationFailed:
        anchor = None
    if anchor:
        ptg.insertBefore(anchor, tmpl)
    else:
        ptg.append(tmpl)


def _tree_add(tree, labels, tmpl):
    for label in labels:
        tree = tree.setdefault(label, {})
    tree.setdefault(None, []).append(tmpl)


def _merged(folder, tree, taken):
    """`folder` with `tree` added: subtrees by folder label, created when
    missing, and the parameter templates under None."""
    entries = list(folder.parmTemplates())
    folders = {}
    for i, e in enumerate(entries):
        if _is_folder(e):
            folders.setdefault(e.label(), i)
    for label, sub in tree.items():
        if label is None:
            continue
        i = folders.get(label)
        if i is None:
            entries.append(_merged(_new_folder(label, taken), sub, taken))
        else:
            entries[i] = _merged(entries[i], sub, taken)
    entries += tree.get(None, [])
    folder.setParmTemplates(entries)
    return folder


def _remove_emptied(ptg, chains):
    """Removes the folders of `chains` inside Controls that are empty, innermost first."""
    for chain in chains:
        for _, name in reversed(_below_controls(chain) or ()):
            folder = ptg.find(name)
            if folder is None or folder.parmTemplates():
                break
            ptg.remove(name)


def _listed_text(items):
    text = ", ".join(items[:LISTED])
    return text + (f" and {len(items) - LISTED} more" if len(items) > LISTED else "")


def add_controls(node, pattern, confirm=None):
    """Creates the control parameters of the graph inputs matching `pattern`,
    adopts spare parameters of their name and type, and applies the graph's
    settings to existing controls. `confirm(count)` is asked before adding
    more than CONFIRM_COUNT. Returns a message, None when not confirmed;
    raises hou.OperationFailed when nothing can be done."""
    pattern = pattern.strip()
    if not pattern:
        raise hou.OperationFailed("Enter a graph input name or pattern.")
    graph = load_graph(node)
    found = [i for i in control_inputs(graph) if matches(pattern, i.name, i.folder)]
    if not found:
        inputs = graph_inputs(graph)
        other = [n for n, t in inputs.items() if t not in PARM_SIZES and matches(pattern, n, None)]
        if len(other) == 1:
            raise hou.OperationFailed(
                f"'{other[0]}' is a {inputs[other[0]]} input. Only Float, Vector2 and Vector3 inputs can be controls.")
        raise hou.OperationFailed(f"No Float, Vector2 or Vector3 graph input matches '{pattern}'.")

    ptg = node.parmTemplateGroup()
    chains = _folder_chains(ptg.entries())
    added, adopted, updated, same, refused = [], [], [], [], []
    moved, replaced = [], []
    tree = {}
    for i in found:
        size = PARM_SIZES[i.type_name]
        # Channels of one transform control (<key>_t, _r, _s) share a folder.
        labels = (i.key,) if i.key != i.name else ()
        if not _PARM_NAME.match(i.name):
            refused.append((i.name, "can't be a parameter name"))
            continue
        pt = node.parmTuple(i.name)
        if pt is None:
            tags = {**default_tags(graph, i.name, i.type_name), **i.tags}
            _tree_add(tree, (i.folder or ()) + labels, hou.FloatParmTemplate(
                i.name, i.name, size, default_value=(0.0,) * size,
                naming_scheme=hou.parmNamingScheme.XYZW, tags=tags))
            added.append(i.name)
            continue
        tmpl = pt.parmTemplate()
        if not pt.isSpare():
            refused.append((i.name, "is one of the node's own parameters"))
            continue
        if tmpl.type() != hou.parmTemplateType.Float or tmpl.numComponents() != size:
            refused.append((i.name, f"exists but isn't a {parm_type(size)} ({i.type_name})"))
            continue
        old = tmpl.tags()
        adopt = not _is_tagged(tmpl)
        if adopt:
            tags = {**default_tags(graph, i.name, i.type_name),
                    **{k: v for k, v in old.items() if k != CONTROL_TAG}, **i.tags}
        else:
            tags = {**old, **i.tags}
        where = i.folder + labels if i.folder else None
        below = _below_controls(chains.get(i.name, ()))
        move = where is not None and (below is None or tuple(label for label, _ in below) != where)
        if tags == old and not move:
            same.append(i.name)
            continue
        tmpl.setTags(tags)
        if move:
            moved.append(i.name)
            _tree_add(tree, where, tmpl)
        else:
            replaced.append(tmpl)
        (adopted if adopt else updated).append(i.name)

    if refused and len(refused) == len(found):
        if len(found) == 1:
            raise hou.OperationFailed(f"'{found[0].name}' {refused[0][1]}.")
        raise hou.OperationFailed(
            f"{len(found)} graph inputs match, none can be added: {_listed_text([f'{n} ({why})' for n, why in refused])}.")
    if len(added) > CONFIRM_COUNT and confirm is not None and not confirm(len(added)):
        return None

    if tree or replaced:
        taken = _all_names(ptg.entries()) | set(added)
        for tmpl in replaced:
            ptg.replace(tmpl.name(), tmpl)
        for name in moved:
            ptg.remove(name)
        _remove_emptied(ptg, {chains[name] for name in moved})
        if tree:
            controls = _find_folder(ptg.entries(), CONTROLS_LABEL)
            if controls is None:
                controls = _new_controls_folder(ptg)
                _insert_before_state(ptg, controls)
            ptg.replace(controls.name(), _merged(controls, tree, taken))
        node.setParmTemplateGroup(ptg)

    if len(found) == 1:
        name = found[0].name
        if added:
            return f"Added control parameter '{name}' ({found[0].type_name})."
        if adopted:
            return f"'{name}' is now a control."
        if updated:
            return f"Applied the graph's settings to '{name}'."
        return f"'{name}' is already a control."
    counts = ((added, "added"), (adopted, "adopted"), (updated, "updated from the graph"),
              (same, "already up to date"))
    message = f"{len(found)} graph inputs match: " + ", ".join(
        f"{len(names)} {what}" for names, what in counts if names) + "."
    if refused:
        message += f" Skipped: {_listed_text([f'{n} ({why})' for n, why in refused])}."
    return message


def _report(message, severity=hou.severityType.Message):
    if not hou.isUIAvailable():
        print(message)
    elif severity == hou.severityType.Message:
        hou.ui.setStatusMessage(message)
    else:
        hou.ui.displayMessage(message, severity=severity)


def _confirm_add(node, count):
    return not hou.isUIAvailable() or hou.ui.displayConfirmation(
        f"Add {count} control parameters to {node.name()}?")


def add_parameter(node):
    """Add Parameter button."""
    def tool():
        message = add_controls(node, node.evalParm("add_name"), lambda count: _confirm_add(node, count))
        if message is None:
            return "Add Parameter cancelled."
        node.parm("add_name").set("")
        return message

    _run("Add Parameter", tool)


# Parms cache

CACHE_PARM = "cache_parms"
CACHE_MAX_PARM = "cache_max_frames"
CACHE_SOP = "parms_cache"
# A fetch slower than this cooked the frame; a cached frame returns in about 0.01 ms.
COOKED_SECONDS = 1e-3
# Most time a tick spends checking frames that are already cached.
TICK_SECONDS = 0.01
# No filling this long after the current frame changed, so scrubbing stays smooth.
QUIET_SECONDS = 0.3
# How often a filled range is checked again: an upstream change clears the cache.
RECHECK_SECONDS = 1.0
HOLD_SECONDS = 2.0


class _Fill:
    """Walks one node's playback range from the current frame forwards,
    then from the start, filling one frame per tick, up to Max Frames."""

    def __init__(self, node):
        self.node = node
        self.key = None
        self.frames = []
        self.pos = 0
        self.done_at = None
        self.cooked = False

    def restart(self, key):
        start, end, current, count = key
        current = min(max(current, start), end)
        self.key = key
        self.frames = (list(range(current, end + 1)) + list(range(start, current)))[:count]
        self.pos = 0
        self.done_at = None
        self.cooked = False


_fills = {}
_held = 0.0
_frame = None
_frame_changed = 0.0


def hold_cache_fill():
    """Pauses filling, e.g. while a drag runs. Expires after HOLD_SECONDS
    unless held again."""
    global _held
    _held = time.perf_counter()


def release_cache_fill():
    global _held
    _held = 0.0


def _status(message):
    try:
        hou.ui.setStatusMessage(message)
    except hou.Error:
        pass


def _fill_step(fill, key, deadline):
    """Advances `fill`. True when it cooked a frame (the tick is spent)."""
    now = time.perf_counter()
    key += (fill.node.evalParm(CACHE_MAX_PARM),)
    if fill.key != key or (fill.done_at is not None and now - fill.done_at > RECHECK_SECONDS):
        fill.restart(key)
    if fill.done_at is not None or not fill.node.evalParm(CACHE_PARM):
        return False
    sop = fill.node.node(CACHE_SOP)
    if sop is None:
        fill.done_at = now
        return False
    while fill.pos < len(fill.frames):
        if time.perf_counter() > deadline:
            return False
        frame = fill.frames[fill.pos]
        start = time.perf_counter()
        try:
            sop.geometryAtFrame(frame)
        except hou.Error:
            pass
        fill.pos += 1
        if time.perf_counter() - start > COOKED_SECONDS:
            fill.cooked = True
            _status(f"{fill.node.name()}: cached parms for {fill.pos} of {len(fill.frames)} frames")
            return True
    fill.done_at = time.perf_counter()
    if fill.cooked:
        _status(f"{fill.node.name()}: cached parms for {len(fill.frames)} frames, done")
    return False


def _tick():
    global _frame, _frame_changed
    now = time.perf_counter()
    frame = int(round(hou.frame()))
    if frame != _frame:
        _frame, _frame_changed = frame, now
    if (now - _held < HOLD_SECONDS or now - _frame_changed < QUIET_SECONDS
            or hou.playbar.isPlaying()):
        return
    start, end = hou.playbar.playbackRange()
    key = (int(start), int(end), frame)
    deadline = now + TICK_SECONDS
    for session_id, fill in list(_fills.items()):
        try:
            if _fill_step(fill, key, deadline):
                return
        except hou.ObjectWasDeleted:
            del _fills[session_id]
        except Exception as e:
            # Raised once, not on every tick: that node stops filling.
            del _fills[session_id]
            _status(f"Parms cache filling stopped: {e}")
    if not _fills:
        _stop_filling()


def _stop_filling():
    try:
        hou.ui.removeEventLoopCallback(_tick)
    except (hou.Error, ValueError):
        pass


def _watch_cache(node):
    """Fills `node`'s cache while Houdini is idle, when its toggle is on."""
    if not hou.isUIAvailable():
        return
    if node.evalParm(CACHE_PARM):
        if not _fills:
            hou.ui.addEventLoopCallback(_tick)
        _fills.setdefault(node.sessionId(), _Fill(node))
    elif _fills.pop(node.sessionId(), None) is not None and not _fills:
        _stop_filling()


def on_cache_toggled(node):
    if not node.evalParm(CACHE_PARM):
        sop = node.node(CACHE_SOP)
        if sop is not None:
            sop.parm("clear").pressButton()
    _watch_cache(node)


# Layer tools

def _zeroed(tmpl):
    tmpl = tmpl.clone()
    size = tmpl.numComponents()
    tmpl.setDefaultValue((0.0,) * size)
    tmpl.setDefaultExpression(("",) * size)
    return tmpl


def _with_controls(ptg, entries, source, names):
    """[(template, replaces one of `entries`)]: the parameters `names` of the
    templates `source`, in folders matched by label and type."""
    result = []
    for tmpl in source:
        if not _is_folder(tmpl):
            if tmpl.name() in names:
                result.append((_zeroed(tmpl), False))
            continue
        folder = next((e for e in entries if _is_folder(e) and e.label() == tmpl.label()
                       and e.folderType() == tmpl.folderType()), None)
        inside = list(folder.parmTemplates()) if folder else []
        changes = _with_controls(ptg, inside, tmpl.parmTemplates(), names)
        if not changes:
            continue
        position = {e.name(): i for i, e in enumerate(inside)}
        for new, replaces in changes:
            if replaces:
                inside[position[new.name()]] = new
            else:
                inside.append(new)
        new = (folder or tmpl).clone()
        if folder is None:
            new.setName(_free_name(ptg.find, tmpl.name()))
        new.setParmTemplates(inside)
        result.append((new, folder is not None))
    return result


def copy_controls(node):
    """Copies the control parameters `node` lacks from the nearest layer below
    that has any, all at zero. Returns a message; raises hou.OperationFailed
    when there is no such layer."""
    source = next((layer for layer in layers_below(node) if control_parm_tuples(layer)), None)
    if source is None:
        raise hou.OperationFailed(f"No layer below {node.name()} has control parameters.")
    names = set()
    skipped = []
    for pt in control_parm_tuples(source):
        own = node.parmTuple(pt.name())
        if own is None:
            names.add(pt.name())
        elif not is_control(own):
            skipped.append(pt.name())
    if names:
        ptg = node.parmTemplateGroup()
        for tmpl, replaces in _with_controls(
                ptg, ptg.entries(), source.parmTemplateGroup().entries(), names):
            if replaces:
                ptg.replace(tmpl.name(), tmpl)
            else:
                _insert_before_state(ptg, tmpl)
        node.setParmTemplateGroup(ptg)
        message = f"Copied the controls of {source.name()}: {len(names)} added."
    else:
        message = f"{source.name()} has no controls to add."
    if skipped:
        message += f" Skipped, not a control here: {', '.join(skipped)}."
    return message


def _move_cache(node, layer):
    if not node.evalParm(CACHE_PARM):
        return
    layer.parm(CACHE_MAX_PARM).setFromParm(node.parm(CACHE_MAX_PARM))
    layer.parm(CACHE_PARM).set(True)
    on_cache_toggled(layer)
    # Stays watched, so that an undo resumes filling.
    node.parm(CACHE_PARM).set(False)
    node.node(CACHE_SOP).parm("clear").pressButton()


def insert_layer(node):
    """A new layer between `node` and everything wired to its outputs."""
    layer = node.parent().createNode(node.type().name(), exact_type_name=True)
    for name in ("bind_geo", "controls_geo"):
        layer.parm(name).setFromParm(node.parm(name))
    for c in node.outputConnections():
        c.outputItem().setInput(c.inputIndex(), layer, c.outputIndex())
    for i in range(len(node.outputLabels())):
        layer.setInput(i, node, i)
    layer.moveToGoodPosition(move_inputs=False, move_unconnected=False)
    if node.isDisplayFlagSet():
        _move_cache(node, layer)
        layer.setDisplayFlag(True)
    if node.isRenderFlagSet():
        layer.setRenderFlag(True)
    layer.setCurrent(True, clear_all_selected=True)
    return layer


def _run(label, tool):
    """Runs a button's tool in one undo step and reports its message or error."""
    try:
        with hou.undos.group(label):
            message = tool()
    except hou.Error as e:
        _report(e.instanceMessage(), hou.severityType.Warning)
        return
    _report(message)


def new_layer(node):
    """New Layer button."""
    _run("New Layer", lambda: f"Added {insert_layer(node).name()} above {node.name()}.")


def new_layer_with_controls(node):
    """New Layer with Controls button."""
    _run("New Layer with Controls", lambda: copy_controls(insert_layer(node)))


def copy_controls_from_below(node):
    """Copy Controls From Below button."""
    _run("Copy Controls From Below", lambda: copy_controls(node))


# Zero Controls

def is_expression(parm):
    """Whether an expression drives `parm`: a key whose value isn't used."""
    return any(not k.isValueUsed() for k in parm.keyframes())


def set_value(parm, value):
    """Sets `parm`, keyed at the current frame when animated. False, leaving
    it as it was, when it's locked or driven by an expression."""
    # Parm.set on an expression adds a key or overrides its value for a while.
    if parm.isLocked() or is_expression(parm):
        return False
    try:
        parm.set(value)
    except (PermissionError, hou.Error):
        return False
    return True


def set_step(parm, value, frame):
    """Keys `parm` with its own value at `frame` - 1 and with `value` at
    `frame`, so it changes there. False, leaving it as it was, when it's
    locked or driven by an expression."""
    if parm.isLocked() or is_expression(parm):
        return False
    before = parm.evalAtFrame(frame - 1)
    try:
        parm.setKeyframe(hou.Keyframe(before, hou.frameToTime(frame - 1)))
        parm.setKeyframe(hou.Keyframe(value, hou.frameToTime(frame)))
    except (PermissionError, hou.Error):
        return False
    return True


# Control actions

# Property of the node named <key>: {"function": "module.function", "settings": {...}}, run on a
# click on the control. The function gets the state's ActionContext and the settings, and may
# return a message.
ACTION_PROP = "bructrl_action"


def control_action(graph, key):
    """(function path, settings) of the click action of control `key`, or None."""
    nodes = graph.matchNodes(f"/{key}")
    if len(nodes) != 1:
        return None
    props = graph.getNodeProperties(nodes[0])
    if not props.contains(ACTION_PROP):
        return None
    action = _as_dict(props.get(ACTION_PROP))
    path = action.get("function")
    if not isinstance(path, str) or not path.strip():
        return None
    return path.strip(), _as_dict(action.get("settings"))


def action_function(path):
    """The function named `path` (module.function), imported."""
    module, _, name = path.rpartition(".")
    if not module:
        raise hou.OperationFailed(f"Action '{path}': give it as module.function")
    function = getattr(importlib.import_module(module), name, None)
    if not callable(function):
        raise hou.OperationFailed(f"Action '{path}': no function {name} in {module}")
    return function


def snap_switch(ctx, settings):
    """Action of bructrl.create_switch_control: the input `parm` goes to 1
    (from 0) or 0, and the controls of mapping_a ({control: snap target}) at
    0, else those of mapping_b, go where their targets' __xform outputs were
    before the switch, solved with `parm` at its new value. With ctx.setkeys
    all of them are keyed on this frame and the one before."""
    parm = str(settings.get("parm") or ctx.key)
    at_zero = ctx.value(parm)[0] == 0.0
    new = 1.0 if at_zero else 0.0
    mapping = _as_dict(settings.get("mapping_a" if at_zero else "mapping_b"))
    places = {}
    for control, target in mapping.items():
        xform = ctx.xform(f"{target}__xform")
        if xform is None:
            ctx.notes.append(f"{control} not moved: no output {target}__xform")
        else:
            places[str(control)] = xform
    values = ctx.snap(places, inputs={parm: new})
    values[parm] = new
    ctx.commit(values)
    moved = len(values) - 1
    return f"{parm} to {new:g}, {moved} control parameter{'s' * (moved != 1)} snapped" + (", keyed" if ctx.setkeys else "")


def zero_controls(node):
    """Sets the control parameters to 0. Returns a message."""
    zeroed, kept = set(), []
    for pt in control_parm_tuples(node):
        for parm in pt:
            if parm.eval() == 0:
                continue
            if set_value(parm, 0.0):
                zeroed.add(pt.name())
            else:
                kept.append(f"{parm.name()} ({'locked' if parm.isLocked() else 'driven by an expression'})")
    count = len(zeroed)
    message = f"Zeroed {count} control parameter{'s' * (count != 1)}." if zeroed else "Nothing to zero."
    if kept:
        message += f" Kept: {_listed_text(kept)}."
    return message


def zero_controls_button(node):
    """Zero Controls button."""
    _run("Zero Controls", lambda: zero_controls(node))


# Menus and events

def add_name_menu(node):
    """The folders of the inputs' settings, with how many inputs each holds,
    then the inputs that aren't controls yet."""
    try:
        graph = load_graph(node)
    except hou.Error:
        return []
    inputs = control_inputs(graph)
    counts = {}
    for i in inputs:
        for depth in range(1, len(i.folder or ()) + 1):
            path = "/" + "/".join(i.folder[:depth])
            counts[path] = counts.get(path, 0) + 1
    items = []
    for path in sorted(counts, key=str.lower):
        # A space would split the pattern; ? matches it.
        items += [path.replace(" ", "?"), f"{path}  ({counts[path]})"]
    taken = {pt.name() for pt in control_parm_tuples(node)}
    for i in inputs:
        if i.name not in taken:
            items += [i.name, f"{i.name}  ({i.type_name})"]
    return items


def geometry_output_menu(node):
    try:
        graph = load_graph(node)
    except hou.Error:
        return []
    return [item for name in geometry_outputs(graph) for item in (name, name)]


def edit_layer_menu(node):
    items = ["", "This layer"]
    for layer in layers_below(node):
        path = node.relativePathTo(layer)
        label = layer.name() if layer.parent() == node.parent() else path
        if layer.isBypassed():
            label += "  (bypassed)"
        items += [path, label]
    return items


def _on_spare_parms_changed(node, **kwargs):
    sync_control_names(node)
    # Attribute from Parameters doesn't recook when the interface changes
    # (a control's size, for example).
    offsets = node.node("offsets")
    if offsets is None:
        return
    try:
        offsets.cook(force=True)
    except hou.OperationFailed:
        pass


def on_loaded(node):
    node.addEventCallback((hou.nodeEventType.SpareParmTemplatesChanged,), _on_spare_parms_changed)
    sync_control_names(node)
    _watch_cache(node)


def on_created(node):
    ptg = node.parmTemplateGroup()
    if _find_folder(ptg.entries(), CONTROLS_LABEL) is None:
        _insert_before_state(ptg, _new_controls_folder(ptg))
        node.setParmTemplateGroup(ptg)
    node.setOutputForViewFlag(EVALUATED_OUTPUT)
    on_loaded(node)
