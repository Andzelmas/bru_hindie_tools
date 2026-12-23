# Helpers are undecorated: only these are visible to the other functions in this
# section (they are inlined as subnets). @subgraph functions register only after saving.
# Helpers that edit the graph return it, so the caller's later edits run after theirs.
# Log() runs only when its pass-through output is used, so results are threaded through it.
# In an else branch, statements after a nested if are dropped; use elif or a separate if.

def find_one(graph: ApexGraphHandle, pattern: String) -> tuple[ApexNodeID[node], Bool[found]]:
    # node is valid only when exactly one top-level node matches
    nodes = graph.FindNodes(f'({pattern}) & /*')
    count = len(nodes)
    found: Bool = count == 1
    node = ApexNodeID()
    if found:
        node = nodes[0]
    found = Log(found, severity=1 if count > 1 else -1, formatstring=f'find_one: {count} nodes match "{pattern}"')
    return node, found


def mark_role(graph: ApexGraphHandle, node: ApexNodeID, role: String) -> ApexGraphHandle[graph]:
    # adds the role tag (bructrl_internal, bructrl_conn) and its color
    graph.UpdateNodeTags(node, [role], True)
    color = Vector3(0.5, 0.55, 0.65)
    if role == 'bructrl_conn':
        color = Vector3(0.3, 0.6, 0.45)
    graph.SetNodeColor(node, color)
    return graph


def node_exists(graph: ApexGraphHandle, name: String) -> Bool[found]:
    # a top-level node by exact name
    found = graph.IsValidID(graph.FindNode(name))
    return found


def has_output(graph: ApexGraphHandle, name: String) -> Bool[found]:
    found = graph.IsValidID(graph.FindNodeInput(graph.FindNode('output'), name))
    return found


def output_feed(graph: ApexGraphHandle, name: String) -> ApexPortID[port]:
    # the one port feeding the graph output name, else invalid
    port = ApexPortID()
    srcs = graph.GetConnectedPorts(graph.FindNodeInput(graph.FindNode('output'), name))
    if len(srcs) == 1:
        port = srcs[0]
    return port


# Clamp<Vector2> and Clamp<Vector3> don't exist; ports match Clamp<Float> so all read the same way
def clamp_vec2(val: Vector2, min: Vector2, max: Vector2) -> Vector2[result]:
    vx, vy = Vector2ToFloat(val)
    lx, ly = Vector2ToFloat(min)
    hx, hy = Vector2ToFloat(max)
    result = FloatToVector2(Clamp(vx, lx, hx), Clamp(vy, ly, hy))
    return result


def clamp_vec3(val: Vector3, min: Vector3, max: Vector3) -> Vector3[result]:
    vx, vy, vz = Vector3ToFloat(val)
    lx, ly, lz = Vector3ToFloat(min)
    hx, hy, hz = Vector3ToFloat(max)
    result = FloatToVector3(Clamp(vx, lx, hx), Clamp(vy, ly, hy), Clamp(vz, lz, hz))
    return result


def driver_port(graph: ApexGraphHandle, name: String, axis: String) -> tuple[ApexPortID[port], Bool[ok]]:
    # whatever feeds the output <name>__eff, else the input <name>
    port = output_feed(graph, f'{name}__eff')
    if not graph.IsValidID(port):
        port = graph.FindNodeOutput(graph.FindNode('parms'), name)
    found = name != '' and graph.IsValidID(port)
    _, _, datatype, _, _, _, _ = graph.PortData(port)
    is_float = datatype == 'Float'
    is_vec2 = datatype == 'Vector2'
    is_vec3 = datatype == 'Vector3'
    type_ok = is_float or is_vec2 or is_vec3
    axis_ok = (is_float and (axis == '' or axis == 'x')) or (is_vec2 and (axis == 'x' or axis == 'y')) or (is_vec3 and (axis == 'x' or axis == 'y' or axis == 'z'))
    ok = Log(found, severity=-1 if found else 2, formatstring=f'driver_port: no graph input "{name}"')
    ok = Log(ok and type_ok, severity=2 if found and not type_ok else -1, formatstring=f'driver_port: "{name}" is {datatype}, not Float, Vector2 or Vector3')
    ok = Log(ok and axis_ok, severity=2 if is_float and not axis_ok else -1, formatstring=f'driver_port: axis must be empty or "x" for Float "{name}", got "{axis}"')
    ok = Log(ok, severity=2 if is_vec2 and not axis_ok else -1, formatstring=f'driver_port: axis must be "x" or "y" for Vector2 "{name}", got "{axis}"')
    ok = Log(ok, severity=2 if is_vec3 and not axis_ok else -1, formatstring=f'driver_port: axis must be "x", "y" or "z" for Vector3 "{name}", got "{axis}"')
    return port, ok


def classify_port(graph: ApexGraphHandle, node: ApexNodeID, port: String) -> String[kind]:
    portid = graph.FindNodeInput(node, port)
    _, _, datatype, _, _, _, _ = graph.PortData(portid)
    _, callback, _, _, _, _, _, _ = graph.NodeData(node)
    is_xform = callback == 'TransformObject' and (port == 't' or port == 'r' or port == 's')
    kind = 'unsupported'
    if datatype == 'Float':
        kind = 'float'
    elif datatype == 'Vector2':
        kind = 'vec2'
    elif datatype == 'Vector3' and is_xform:
        kind = f'xform_{port}'
    elif datatype == 'Vector3':
        kind = 'vec3'
    return kind


def conn_name(ctrl: String, axis: String, target: String, port: String, comp: String) -> String[name]:
    name = f'{ctrl}__{axis}__{target}__{port}{comp}'
    return name


def set_bructrl_props(graph: ApexGraphHandle, node: ApexNodeID, props: Dict) -> ApexGraphHandle[graph]:
    # replaces the bructrl key only; other properties stay
    graph.UpdateNodeProperties(node, {'bructrl': props}, False)
    return graph


# settings of the controls of key <node>, read by rig_animate's Add Parameter
def set_settings(graph: ApexGraphHandle, node: ApexNodeID, settings: Dict) -> ApexGraphHandle[graph]:
    if len(settings) > 0:
        graph.UpdateNodeProperties(node, {'bructrl_settings': settings}, False)
    return graph


def axis_port(graph: ApexGraphHandle, src: ApexPortID, name: String, axis: String) -> tuple[ApexGraphHandle[graph], ApexPortID[port]]:
    # a Vector2 or Vector3 driver is read through <name>__split
    port = src
    _, _, datatype, _, _, _, _ = graph.PortData(src)
    if datatype == 'Vector2' or datatype == 'Vector3':
        split = graph.AddOrUpdateNode(f'{name}__split', f'{datatype}ToFloat')
        graph = mark_role(graph, split, 'bructrl_internal')
        src.connect(split.vector_in)
        port = graph.FindNodeOutput(split, axis)
    return graph, port


def stack_onto(graph: ApexGraphHandle, drive: ApexPortID, target: ApexPortID, name: String) -> tuple[ApexGraphHandle[graph], ApexNodeID[add]]:
    # <name>__add = drive + whatever fed target before, else target's own value
    pname, _, datatype, _, _, _, _ = graph.PortData(target)
    add = graph.AddNode(f'{name}__add', f'Add<{datatype}>')
    graph = mark_role(graph, add, 'bructrl_conn')
    srcs = graph.GetConnectedPorts(target)
    _, _, _, _, parms, _, _, _ = graph.NodeData(graph.PortNode(target))
    keymap: Dict = {}
    keymap[pname] = 'a'
    graph.UpdateNodeParms(add, apex.dict.Transfer(Dict(), parms, keymap))
    if len(srcs) > 0:
        srcs[0].connect(add.a_in)
    add.result_out.connect(target)
    # GetSubPort inlined into connect() is dropped
    drive_in = graph.GetSubPort(add.b_in, 'driver')
    drive.connect(drive_in)
    return graph, add


# Lookups by exact name (FindNode, FindNodeOutput) are fast; FindNodes and FindPorts patterns
# scan the whole graph, too slow per node in large rigs.
def has_tag(graph: ApexGraphHandle, node: ApexNodeID, tag: String) -> Bool[found]:
    found: Bool = False
    if graph.IsValidID(node):
        _, _, _, _, _, tags, _, _ = graph.NodeData(node)
        for t in tags:
            found = found or t == tag
    return found


def sync_layer(graph: ApexGraphHandle, joint: ApexNodeID, drv: ApexNodeID) -> ApexGraphHandle[graph]:
    # Shared with the joint (its wire, else its value): pivot, orders, scale inheritance. The
    # layer's own local and xform stay identity (an identity xform overrides nothing). The rest
    # pose belongs to the layer, wire included.
    _, _, _, _, jparms, _, _, _ = graph.NodeData(joint)
    p, _ = apex.dict.Get(jparms, 'p', Vector3(0, 0, 0))
    pr, _ = apex.dict.Get(jparms, 'pr', Vector3(0, 0, 0))
    xord, _ = apex.dict.Get(jparms, 'xord', 0)
    rord, _ = apex.dict.Get(jparms, 'rord', 0)
    inherit, _ = apex.dict.Get(jparms, 'scaleinheritance', 0)
    ident = apex.transform.Build()
    graph.UpdateNodeParms(drv, {'p': p, 'pr': pr, 'xord': xord, 'rord': rord, 'scaleinheritance': inherit, 'local': ident, 'xform': ident, 'xformmask': 7}, False)
    shared: StringArray = ['p', 'pr', 'xord', 'rord', 'scaleinheritance']
    for name in shared:
        layer_in = graph.FindNodeInput(drv, name)
        graph.DisconnectPort(layer_in, False)
        srcs = graph.GetConnectedPorts(graph.FindNodeInput(joint, name))
        if len(srcs) > 0:
            srcs[0].connect(layer_in)
    own: StringArray = ['local', 'xform', 'xformmask']
    for name in own:
        graph.DisconnectPort(graph.FindNodeInput(drv, name), False)
    rest_srcs = graph.GetConnectedPorts(joint.restlocal_in)
    if len(rest_srcs) > 0:
        rest_srcs[0].connect(drv.restlocal_in)
        graph.DisconnectPort(joint.restlocal_in, False)
        graph.UpdateNodeParms(joint, {'restlocal': ident}, False)
    return graph


def ensure_drv_layer(graph: ApexGraphHandle, joint: ApexNodeID) -> tuple[ApexGraphHandle[graph], ApexNodeID[drv], Bool[ok]]:
    # <joint>_drv takes over the joint's restlocal and parent; the joint's restlocal becomes identity
    jname, callback, _, _, _, _, _, _ = graph.NodeData(joint)
    is_xform = callback == 'TransformObject'
    drv_name = f'{jname}_drv'
    drv = graph.FindNode(drv_name)
    exists = graph.IsValidID(drv)
    parent_srcs = graph.GetConnectedPorts(joint.parent_in)
    local_srcs = graph.GetConnectedPorts(joint.parentlocal_in)
    feeds = False
    if exists and len(parent_srcs) == 1:
        src_port, _, _, _, _, _, _ = graph.PortData(parent_srcs[0])
        src_node, src_cb, _, _, _, _, _, _ = graph.NodeData(graph.PortNode(parent_srcs[0]))
        feeds = src_node == drv_name and src_cb == 'TransformObject' and src_port == 'xform'
    ok = is_xform and (feeds or not exists)
    graph = Log(graph, severity=-1 if is_xform else 2, formatstring=f'ensure_drv_layer: "{jname}" is not a TransformObject')
    graph = Log(graph, severity=2 if is_xform and exists and not feeds else -1, formatstring=f'ensure_drv_layer: "{drv_name}" exists but is not a TransformObject feeding {jname}.parent')

    if is_xform and not exists:
        graph, drv = apex.component.InsertTransformParent(graph, joint, 'drv')
        # the joint's own t/r/s stay on the joint
        graph.UpdateNodeParms(drv, {'t': Vector3(0, 0, 0), 'r': Vector3(0, 0, 0), 's': Vector3(1, 1, 1)}, False)
        graph.UpdateNodeTags(drv, ['bructrl_drv'], True)
        graph.SetNodeColor(drv, Vector3(0.55, 0.45, 0.75))
        graph.UpdateNodeProperties(drv, {'bructrl': {'kind': 'drv', 'of': jname}}, True)
        # InsertTransformParent finds the parent through parentlocal only
        if len(parent_srcs) > 0:
            parent_srcs[0].connect(drv.parent_in)
        if len(local_srcs) > 0:
            local_srcs[0].connect(drv.parentlocal_in)
    # on every call, so the layer follows later changes on the joint
    if ok:
        graph = sync_layer(graph, joint, drv)
    return graph, drv, ok


def check_channel(graph: ApexGraphHandle, joint: ApexNodeID, ch: String, want: Bool) -> tuple[ApexGraphHandle[graph], Bool[ok]]:
    # a wanted channel must be unwired and zero, give or take float noise
    jname, _, _, _, parms, _, _, _ = graph.NodeData(joint)
    busy = want and len(graph.GetConnectedPorts(graph.FindNodeInput(joint, ch))) > 0
    value, _ = apex.dict.Get(parms, ch, Vector3(0, 0, 0))
    x, y, z = Vector3ToFloat(value)
    posed = want and x * x + y * y + z * z > 1e-12
    ok = not busy and not posed
    graph = Log(graph, severity=2 if busy else -1, formatstring=f'create_transform_control: {jname}.{ch} is already wired; {jname} skipped')
    graph = Log(graph, severity=2 if posed else -1, formatstring=f'create_transform_control: {jname}.{ch} is {value}, not 0 (rest poses belong in restlocal); {jname} skipped')
    return graph, ok


def check_scale(graph: ApexGraphHandle, joint: ApexNodeID, want: Bool) -> tuple[ApexGraphHandle[graph], Bool[ok]]:
    jname, _, _, _, _, _, _, _ = graph.NodeData(joint)
    scale_name = f'{jname}__scale'
    busy = want and len(graph.GetConnectedPorts(joint.s_in)) > 0
    taken = want and node_exists(graph, scale_name)
    ok = not busy and not taken
    graph = Log(graph, severity=2 if busy else -1, formatstring=f'create_transform_control: {jname}.s is already wired; {jname} skipped')
    graph = Log(graph, severity=2 if taken else -1, formatstring=f'create_transform_control: "{scale_name}" exists; {jname} skipped')
    return graph, ok


def add_scale(graph: ApexGraphHandle, joint: ApexNodeID) -> ApexGraphHandle[graph]:
    # <joint>.s = the joint's own s + the delta input <joint>_s
    jname, _, _, _, parms, _, _, _ = graph.NodeData(joint)
    base, _ = apex.dict.Get(parms, 's', Vector3(1, 1, 1))
    scale = graph.AddNode(f'{jname}__scale', 'Add<Vector3>')
    graph = mark_role(graph, scale, 'bructrl_internal')
    graph.UpdateNodeParms(scale, {'a': base})
    scale.result_out.connect(joint.s_in)
    delta = graph.GetSubPort(scale.b_in, 'delta')
    delta.promote(f'{jname}_s')
    return graph


# prims named marker or *__marker become <key>__marker, all others <key>
def name_shape(shape: Geometry, key: String) -> Geometry[named]:
    named = shape
    named.SetPrimAttribValues(group='@name=marker @name=*__marker', attribname='name', value=f'{key}__marker')
    named.SetPrimAttribValues(group=f'* ^@name={key}__marker', attribname='name', value=key)
    return named


def marker_drive(graph: ApexGraphHandle, drive: ApexPortID, key: String, name: String, axis: String) -> tuple[ApexGraphHandle[graph], ApexPortID[port]]:
    # <name> (FloatToVector3): a Vector2 or Vector3 drive per component, a Float on axis
    vec = graph.AddNode(name, 'FloatToVector3')
    graph = mark_role(graph, vec, 'bructrl_internal')
    _, _, datatype, _, _, _, _ = graph.PortData(drive)
    if datatype == 'Vector2' or datatype == 'Vector3':
        graph, x = axis_port(graph, drive, key, 'x')
        graph, y = axis_port(graph, drive, key, 'y')
        x.connect(vec.x_in)
        y.connect(vec.y_in)
        if datatype == 'Vector3':
            graph, z = axis_port(graph, drive, key, 'z')
            z.connect(vec.z_in)
    elif axis == 'y':
        drive.connect(vec.y_in)
    else:
        drive.connect(vec.x_in)
    return graph, vec.vector_out


# axes x, xy or xyz makes a Float, Vector2 or Vector3. min and max are Vector3: an x control
# uses .x, an xy control .x and .y.
@subgraph
@namespace('bructrl')
def create_abstract_control(
        graph: ApexGraphHandle,
        ctrl_name: String,
        axes: String = 'x',
        parent: String = '',
        min: Vector3 = Vector3(0, 0, 0),
        max: Vector3 = Vector3(1, 1, 1),
        lock_range: Bool = False,
        add_tags: StringArray = [],
        settings: Dict = {}) -> ApexGraphHandle:
    is_xy = axes == 'xy'
    is_xyz = axes == 'xyz'
    axes_ok = axes == 'x' or is_xy or is_xyz
    name_ok = ctrl_name != ''
    # every name it would make
    taken = name_ok and (node_exists(graph, ctrl_name) or node_exists(graph, f'{ctrl_name}__place') or (lock_range and node_exists(graph, f'{ctrl_name}__clamp')) or graph.IsValidID(graph.FindNodeOutput(graph.FindNode('parms'), ctrl_name)) or has_output(graph, f'{ctrl_name}__eff') or has_output(graph, f'{ctrl_name}__xform'))
    has_parent = parent != ''
    parent_ok: Bool = True
    parent_xform = ApexPortID()
    if has_parent:
        parent_node, found = find_one(graph, parent)
        if found:
            parent_xform = graph.FindNodeOutput(parent_node, 'xform')
        parent_ok = found and graph.IsValidID(parent_xform)
    graph = Log(graph, severity=-1 if axes_ok else 2, formatstring=f'create_abstract_control: axes must be "x", "xy" or "xyz", got "{axes}"')
    graph = Log(graph, severity=-1 if name_ok else 2, formatstring='create_abstract_control: empty ctrl_name')
    graph = Log(graph, severity=-1 if parent_ok else 2, formatstring=f'create_abstract_control: parent "{parent}" must match one node with an xform output')
    graph = Log(graph, severity=2 if taken else -1, formatstring=f'create_abstract_control: "{ctrl_name}" is taken (a node {ctrl_name}, {ctrl_name}__place or __clamp, a graph input {ctrl_name} or an output {ctrl_name}__eff or __xform exists); nothing done')

    if axes_ok and name_ok and parent_ok and not taken:
        value_type = 'Float'
        if is_xy:
            value_type = 'Vector2'
        if is_xyz:
            value_type = 'Vector3'
        value = graph.AddNode(ctrl_name, f'Value<{value_type}>')
        tags: StringArray = ['bructrl', 'bructrl_abstract']
        tags.extend(add_tags)
        graph.UpdateNodeTags(value, tags, True)
        graph.SetNodeColor(value, Vector3(0.85, 0.55, 0.25))
        graph = set_settings(graph, value, settings)

        # drivers hang off the __eff source
        eff_port = value.value_out
        if lock_range:
            clamp_name = f'{ctrl_name}__clamp'
            clamp = ApexNodeID()
            if is_xyz:
                clamp = graph.addSubnet(clamp_vec3, clamp_name)
            elif is_xy:
                clamp = graph.addSubnet(clamp_vec2, clamp_name)
            else:
                clamp = graph.AddNode(clamp_name, 'Clamp<Float>')
            graph = mark_role(graph, clamp, 'bructrl_internal')
            limits: Dict = {'min': min.x(), 'max': max.x()}
            if is_xy:
                lo2 = FloatToVector2(min.x(), min.y())
                hi2 = FloatToVector2(max.x(), max.y())
                limits = {'min': lo2, 'max': hi2}
            if is_xyz:
                limits = {'min': min, 'max': max}
            graph.UpdateNodeParms(clamp, limits)
            value.value_out.connect(clamp.val_in)
            eff_port = clamp.result_out
        eff_port.promote(f'{ctrl_name}__eff')
        value.parm_in.promote(ctrl_name)

        # identity without a parent
        place = graph.AddNode(f'{ctrl_name}__place', 'Value<Matrix4>')
        graph = mark_role(graph, place, 'bructrl_internal')
        graph.UpdateNodeParms(place, {'parm': apex.transform.Build()})
        if has_parent:
            parent_xform.connect(place.parm_in)
        place.value_out.promote(f'{ctrl_name}__xform')
    return graph


# Each matched joint gets a _drv layer, an input per channel and the outputs <joint>__xform
# (its xform) and <joint>__frame (the layer's xform). <joint>_t/<joint>_r are the joint's own
# t/r promoted; <joint>_s is a delta that <joint>__scale adds to the joint's own s.
@subgraph
@namespace('bructrl')
def create_transform_control(
        graph: ApexGraphHandle,
        target: String = '',
        channels: String = 'tr',
        add_tags: StringArray = [],
        settings: Dict = {}) -> ApexGraphHandle:
    channels_ok = apex.string.RegexMatch('[trs]+', channels)
    want_t = apex.string.Find(channels, 't') >= 0
    want_r = apex.string.Find(channels, 'r') >= 0
    want_s = apex.string.Find(channels, 's') >= 0
    graph = Log(graph, severity=-1 if channels_ok else 2, formatstring=f'create_transform_control: channels must combine "t", "r" and "s", got "{channels}"')
    nodes = graph.FindNodes(f'(({target}) ^%tag(bructrl_drv)) & /*')
    graph = Log(graph, severity=-1 if len(nodes) > 0 else 2, formatstring=f'create_transform_control: no node matches "{target}" (_drv layers and nodes inside subnets are skipped)')
    tags: StringArray = ['bructrl', 'bructrl_transform']
    parms = graph.FindNode('parms')
    tags.extend(add_tags)
    for joint in nodes:
        jname, callback, _, _, _, _, _, _ = graph.NodeData(joint)
        is_xform = callback == 'TransformObject'
        inputs = graph.IsValidID(graph.FindNodeOutput(parms, f'{jname}_t')) or graph.IsValidID(graph.FindNodeOutput(parms, f'{jname}_r')) or graph.IsValidID(graph.FindNodeOutput(parms, f'{jname}_s'))
        outputs = has_output(graph, f'{jname}__xform') or has_output(graph, f'{jname}__frame')
        taken = has_tag(graph, joint, 'bructrl_transform') or inputs or outputs
        graph = Log(graph, severity=-1 if is_xform else 2, formatstring=f'create_transform_control: "{jname}" is not a TransformObject')
        graph = Log(graph, severity=2 if is_xform and taken else -1, formatstring=f'create_transform_control: "{jname}" already has a transform control, an input {jname}_t/_r/_s or an output {jname}__xform/__frame; skipped')
        if channels_ok and is_xform and not taken:
            # all checks pass before anything is edited
            graph, t_ok = check_channel(graph, joint, 't', want_t)
            graph, r_ok = check_channel(graph, joint, 'r', want_r)
            graph, s_ok = check_scale(graph, joint, want_s)
            layer = ApexNodeID()
            layer_ok: Bool = False
            if t_ok and r_ok and s_ok:
                graph, layer, layer_ok = ensure_drv_layer(graph, joint)
            if layer_ok:
                if want_t:
                    t_in = graph.FindNodeInput(joint, 't')
                    t_in.promote(f'{jname}_t')
                if want_r:
                    r_in = graph.FindNodeInput(joint, 'r')
                    r_in.promote(f'{jname}_r')
                if want_s:
                    graph = add_scale(graph, joint)
                # the joint's own tags stay
                graph.UpdateNodeTags(joint, tags, False)
                graph.SetNodeColor(joint, Vector3(0.8, 0.3, 0.3))
                graph = set_settings(graph, joint, settings)
                joint.xform_out.promote(f'{jname}__xform')
                layer.xform_out.promote(f'{jname}__frame')
    return graph


# base with extra's entries over it
def merge_mapping(base: Dict, extra: Dict) -> Dict[merged]:
    merged = base
    for key in apex.dict.Keys(extra):
        value, _ = apex.dict.Get(extra, key, '')
        merged = apex.dict.Set(merged, key, value)
    return merged


# an input is free to promote as name: unwired, or already that graph input
def input_free(graph: ApexGraphHandle, node: ApexNodeID, port: String, name: String) -> Bool[free]:
    srcs = graph.GetConnectedPorts(graph.FindNodeInput(node, port))
    free: Bool = len(srcs) == 0
    if len(srcs) == 1:
        src = srcs[0]
        pname, _, _, _, _, _, _ = graph.PortData(src)
        nname, _, _, _, _, _, _, _ = graph.NodeData(graph.PortNode(src))
        free = nname == 'parms' and pname == name
    return free


# The mapped controls that are no top-level node, and the snap targets not in seen yet: good
# ones are top-level TransformObjects with t, r and s free.
def check_mapping(graph: ApexGraphHandle, mapping: Dict, seen: Dict) -> tuple[StringArray[missing], StringArray[bad], StringArray[targets], Dict[seen_out]]:
    missing: StringArray = []
    bad: StringArray = []
    targets: StringArray = []
    seen_out = seen
    for key in apex.dict.Keys(mapping):
        value, _ = apex.dict.Get(mapping, key, '')
        if not node_exists(graph, key):
            missing.append(key)
        if not apex.dict.Contains(seen_out, value):
            seen_out = apex.dict.Set(seen_out, value, True)
            tnode = graph.FindNode(value)
            _, callback, _, _, _, _, _, _ = graph.NodeData(tnode)
            good = graph.IsValidID(tnode) and callback == 'TransformObject'
            if good:
                good = input_free(graph, tnode, 't', f'{value}_t') and input_free(graph, tnode, 'r', f'{value}_r') and input_free(graph, tnode, 's', f'{value}_s')
            if good:
                targets.append(value)
            if not good:
                bad.append(value)
    return missing, bad, targets, seen_out


# Shows control key only while flag is True: an And node <key>__visible (one input per switch) feeds
# the output <key>__visible (rig_animate) and <key>_controlshape (rig::ControlShape, Scene Animate).
# shown is False when either name is taken by something else.
def show_with(graph: ApexGraphHandle, key: String, switch: String, flag: ApexPortID) -> tuple[ApexGraphHandle[graph], Bool[shown]]:
    vis_name = f'{key}__visible'
    shape_name = f'{key}_controlshape'
    vis = graph.FindNode(vis_name)
    vis_found = graph.IsValidID(vis)
    _, callback, _, _, _, _, _, _ = graph.NodeData(vis)
    ours = vis_found and callback == 'And'
    shown = ours or not (vis_found or has_output(graph, vis_name) or node_exists(graph, shape_name))
    if shown and not ours:
        vis = graph.AddNode(vis_name, 'And')
        graph = mark_role(graph, vis, 'bructrl_internal')
        result = graph.FindNodeOutput(vis, 'result')
        result.promote(vis_name)
        key_xform = graph.FindNodeOutput(graph.FindNode(key), 'xform')
        if graph.IsValidID(key_xform):
            shape = graph.AddNode(shape_name, 'rig::ControlShape')
            graph = mark_role(graph, shape, 'bructrl_internal')
            shape_control = graph.FindNodeInput(shape, 'control')
            key_xform.connect(shape_control)
            shape_vis = graph.FindNodeInput(shape, 'visibility')
            result.connect(shape_vis)
    if shown:
        vis_inputs = graph.FindNodeInput(vis, 'inputs')
        sub = graph.GetSubPort(vis_inputs, switch)
        flag.connect(sub)
    return graph, shown


# A Float switch for target's input port: the control <ctrl_name> (rig::AbstractControl), its x
# clamped to 0..1 driving the port. A drag blends; a click switches with snapping: the controls
# of mapping_a (value 0) or mapping_b (otherwise), {control: snap target}, go onto their targets,
# then the value goes to 1 or 0. Shift+click also keys them and the value, this frame and the one
# before. target's property snap_mapping (bruhelper.create_ik makes one) gives mappings too; the
# arguments add to them. The click runs bru_rig_animate.snap_switch in rig_animate (property
# bructrl_action) and apex.stateutils_2.spaceSwitchControlAction in Scene Animate (written by
# component::AddControlAction). Snap targets must be top-level TransformObjects; they get t/r/s
# promoted (Scene Animate reads only controls), an output <target>__xform, no shape, the setting
# hidden (Add Parameter skips them) and the tag bructrl_snap_target.
# With hide_unused, mapping_a's controls show while the value is above 0 and mapping_b's while it
# is below 1 (see show_with); a control in both mappings always shows.
@subgraph
@namespace('bructrl')
def create_switch_control(
        graph: ApexGraphHandle,
        ctrl_name: String,
        target: String = '',
        port: String = 'parm',
        mapping_a: Dict = {},
        mapping_b: Dict = {},
        parent: String = '',
        add_tags: StringArray = [],
        settings: Dict = {},
        hide_unused: Bool = True) -> ApexGraphHandle:
    name_ok = ctrl_name != ''
    taken = name_ok and (node_exists(graph, ctrl_name) or node_exists(graph, f'{ctrl_name}__place') or node_exists(graph, f'{ctrl_name}__clamp') or node_exists(graph, f'{ctrl_name}__show_a') or node_exists(graph, f'{ctrl_name}__show_b') or graph.IsValidID(graph.FindNodeOutput(graph.FindNode('parms'), ctrl_name)) or has_output(graph, f'{ctrl_name}__eff') or has_output(graph, f'{ctrl_name}__xform'))

    target_node, target_found = find_one(graph, target)
    target_port = graph.FindNodeInput(target_node, port)
    _, _, datatype, _, _, _, _ = graph.PortData(target_port)
    port_ok = target_found and graph.IsValidID(target_port) and datatype == 'Float'
    port_free = port_ok and len(graph.GetConnectedPorts(target_port)) == 0

    has_parent = parent != ''
    parent_ok: Bool = True
    parent_xform = ApexPortID()
    if has_parent:
        parent_node, found = find_one(graph, parent)
        if found:
            parent_xform = graph.FindNodeOutput(parent_node, 'xform')
        parent_ok = found and graph.IsValidID(parent_xform)

    # target's snap_mapping, then the arguments
    empty: Dict = {}
    map_a = empty
    map_b = empty
    if target_found:
        _, _, _, _, _, _, tprops, _ = graph.NodeData(target_node)
        stored, _ = apex.dict.Get(tprops, 'snap_mapping', empty)
        map_a, _ = apex.dict.Get(stored, 'mapping_a', empty)
        map_b, _ = apex.dict.Get(stored, 'mapping_b', empty)
    map_a = merge_mapping(map_a, mapping_a)
    map_b = merge_mapping(map_b, mapping_b)
    seen: Dict = {}
    missing, bad, targets, seen = check_mapping(graph, map_a, seen)
    missing_b, bad_b, targets_b, seen = check_mapping(graph, map_b, seen)
    missing.extend(missing_b)
    bad.extend(bad_b)
    targets.extend(targets_b)

    graph = Log(graph, severity=-1 if name_ok else 2, formatstring='create_switch_control: empty ctrl_name')
    graph = Log(graph, severity=2 if taken else -1, formatstring=f'create_switch_control: "{ctrl_name}" is taken (a node {ctrl_name}, {ctrl_name}__place, __clamp, __show_a or __show_b, a graph input {ctrl_name} or an output {ctrl_name}__eff or __xform exists); nothing done')
    graph = Log(graph, severity=-1 if port_ok else 2, formatstring=f'create_switch_control: target "{target}" must match one top-level node with a Float input "{port}"')
    graph = Log(graph, severity=2 if port_ok and not port_free else -1, formatstring=f'create_switch_control: {target} input {port} is already wired')
    graph = Log(graph, severity=-1 if parent_ok else 2, formatstring=f'create_switch_control: parent "{parent}" must match one node with an xform output')
    graph = Log(graph, severity=2 if len(missing) > 0 else -1, formatstring=f'create_switch_control: no top-level nodes {missing} for the mapped controls')
    graph = Log(graph, severity=2 if len(bad) > 0 else -1, formatstring=f'create_switch_control: snap targets {bad} must be top-level TransformObjects with t, r and s unwired')
    ok = name_ok and not taken and port_ok and port_free and parent_ok and len(missing) == 0 and len(bad) == 0

    if ok:
        place = graph.AddNode(f'{ctrl_name}__place', 'Value<Matrix4>')
        graph = mark_role(graph, place, 'bructrl_internal')
        graph.UpdateNodeParms(place, {'parm': apex.transform.Build()})
        if has_parent:
            parent_xform.connect(place.parm_in)

        ctrl = graph.AddNode(ctrl_name, 'rig::AbstractControl')
        tags: StringArray = ['bructrl', 'bructrl_switch']
        tags.extend(add_tags)
        graph.UpdateNodeTags(ctrl, tags, True)
        graph.SetNodeColor(ctrl, Vector3(0.85, 0.55, 0.25))
        graph = set_settings(graph, ctrl, settings)
        place.value_out.connect(ctrl.xform_in)
        ctrl.x_in.promote(ctrl_name)
        ctrl.xform_out.promote(f'{ctrl_name}__xform')

        clamp = graph.AddNode(f'{ctrl_name}__clamp', 'Clamp<Float>')
        graph = mark_role(graph, clamp, 'bructrl_internal')
        graph.UpdateNodeParms(clamp, {'min': 0.0, 'max': 1.0})
        ctrl.x_out.connect(clamp.val_in)
        clamp.result_out.connect(target_port)
        clamp.result_out.promote(f'{ctrl_name}__eff')

        # Scene Animate: x locked to 0..1, the snap on a click
        lock: Dict = {'use_x_min_lock': True, 'use_x_max_lock': True}
        control: Dict = {'parms': lock, 'animatable': True}
        graph.UpdateNodeProperties(ctrl, {'control': control, 'min_lock:x': 0.0, 'max_lock:x': 1.0}, False)
        resets: StringArray = []
        graph, _ = apex.component.AddControlAction(graph=graph, control=ctrl, trigger='selection', action='snap', pattern='', mapping_a=map_a, mapping_b=map_b, parm=f'{ctrl_name}:x', enableparm='', pythonsnippet='', reset_a=resets, reset_b=resets, setparmvalue=True)
        # rig_animate
        action_settings: Dict = {'parm': ctrl_name, 'mapping_a': map_a, 'mapping_b': map_b}
        action: Dict = {'function': 'bru_rig_animate.snap_switch', 'settings': action_settings}
        graph.UpdateNodeProperties(ctrl, {'bructrl_action': action}, False)

        channels: StringArray = ['t', 'r', 's']
        hidden_control: Dict = {'shapeoverride': '__invalid__'}
        for tname in targets:
            tnode = graph.FindNode(tname)
            for ch in channels:
                ch_in = graph.FindNodeInput(tnode, ch)
                if len(graph.GetConnectedPorts(ch_in)) == 0:
                    ch_in.promote(f'{tname}_{ch}')
            if not has_output(graph, f'{tname}__xform'):
                tx_out = graph.FindNodeOutput(tnode, 'xform')
                tx_out.promote(f'{tname}__xform')
            _, _, _, _, _, _, tp, _ = graph.NodeData(tnode)
            tsettings, _ = apex.dict.Get(tp, 'bructrl_settings', empty)
            tsettings = apex.dict.Set(tsettings, 'hidden', True)
            graph.UpdateNodeProperties(tnode, {'control': hidden_control, 'shape': '__invalid__', 'bructrl_settings': tsettings}, False)
            graph.UpdateNodeTags(tnode, ['bructrl_snap_target'], False)

    skipped: StringArray = []
    if ok and hide_unused:
        eff = graph.FindNodeOutput(graph.FindNode(f'{ctrl_name}__clamp'), 'result')
        show_a = graph.AddNode(f'{ctrl_name}__show_a', 'GreaterThan<Float>')
        graph = mark_role(graph, show_a, 'bructrl_internal')
        graph.UpdateNodeParms(show_a, {'b': 0.0})
        show_a_in = graph.FindNodeInput(show_a, 'a')
        eff.connect(show_a_in)
        show_b = graph.AddNode(f'{ctrl_name}__show_b', 'LessThan<Float>')
        graph = mark_role(graph, show_b, 'bructrl_internal')
        graph.UpdateNodeParms(show_b, {'b': 1.0})
        show_b_in = graph.FindNodeInput(show_b, 'a')
        eff.connect(show_b_in)
        flag_a = graph.FindNodeOutput(show_a, 'result')
        flag_b = graph.FindNodeOutput(show_b, 'result')
        for key in apex.dict.Keys(map_a):
            if not apex.dict.Contains(map_b, key):
                graph, shown = show_with(graph, key, ctrl_name, flag_a)
                if not shown:
                    skipped.append(key)
        for key in apex.dict.Keys(map_b):
            if not apex.dict.Contains(map_a, key):
                graph, shown = show_with(graph, key, ctrl_name, flag_b)
                if not shown:
                    skipped.append(key)
    graph = Log(graph, severity=1 if len(skipped) > 0 else -1, formatstring=f'create_switch_control: {skipped} always show: a node or output <key>__visible or a node <key>_controlshape exists that no switch made')
    return graph


# fit_src and fit_dst are (min, max) ranges; mode 'linear' extrapolates, 'clamp' stops at fit_dst.
# A TransformObject s target takes a delta: fit_dst (0, 0.5) scales the layer up to 1.5.
@subgraph
@namespace('bructrl')
def connect_driver(
        graph: ApexGraphHandle,
        driver: String,
        axis: String = '',
        target: String = '',
        port: String = '',
        comp: String = '',
        mode: String = 'linear',
        fit_src: Vector2 = Vector2(0, 1),
        fit_dst: Vector2 = Vector2(0, 1)) -> ApexGraphHandle:
    drv, drv_ok = driver_port(graph, driver, axis)
    mode_ok = mode == 'linear' or mode == 'clamp'
    graph = Log(graph, severity=-1 if mode_ok else 2, formatstring=f'connect_driver: mode must be "linear" or "clamp", got "{mode}"')
    # a layer is reached through its joint
    nodes = graph.FindNodes(f'(({target}) ^%tag(bructrl_drv)) & /*')
    graph = Log(graph, severity=-1 if len(nodes) > 0 else 2, formatstring=f'connect_driver: no node matches "{target}" (_drv layers and nodes inside subnets are skipped)')

    # '' and 'x' name the same Float connection
    axis_name = 'x' if axis == '' else axis
    fit_cb = 'Efit' if mode == 'linear' else 'Fit'
    fit_parms: Dict = {'srcmin': fit_src.x(), 'srcmax': fit_src.y(), 'destmin': fit_dst.x(), 'destmax': fit_dst.y()}
    xy = comp == 'x' or comp == 'y'
    for node in nodes:
        nname, ncallback, _, _, _, _, _, _ = graph.NodeData(node)
        portid = graph.FindNodeInput(node, port)
        has_port = graph.IsValidID(portid)
        _, _, datatype, _, _, _, _ = graph.PortData(portid)
        kind = classify_port(graph, node, port)
        is_float = kind == 'float'
        is_vec = kind == 'vec2' or kind == 'vec3'
        # a joint's own t/r/s stay free for its transform control; drivers go into <joint>_drv
        layered = kind == 'xform_t' or kind == 'xform_r' or kind == 'xform_s'
        comp_ok = (is_float and (comp == '' or comp == 'x')) or (kind == 'vec2' and xy) or ((kind == 'vec3' or layered) and (xy or comp == 'z'))
        comp_name = '' if is_float else comp
        name = conn_name(driver, axis_name, nname, port, comp_name)
        taken = node_exists(graph, f'{name}__fit') or node_exists(graph, f'{name}__vec') or node_exists(graph, f'{name}__add')
        graph = Log(graph, severity=-1 if has_port else 2, formatstring=f'connect_driver: "{nname}" has no input "{port}"')
        graph = Log(graph, severity=2 if has_port and kind == 'unsupported' else -1, formatstring=f'connect_driver: {nname}.{port} is {datatype}, not Float, Vector2 or Vector3')
        graph = Log(graph, severity=2 if kind != 'unsupported' and not comp_ok else -1, formatstring=f'connect_driver: comp "{comp}" does not fit {nname}.{port} ({kind})')
        graph = Log(graph, severity=2 if taken else -1, formatstring=f'connect_driver: connection {name} exists; skipped')
        if drv_ok and mode_ok and comp_ok and (is_float or is_vec or layered) and not taken:
            layer_ok: Bool = True
            if layered:
                graph, layer, layer_ok = ensure_drv_layer(graph, node)
                portid = graph.FindNodeInput(layer, port)
            if layer_ok:
                graph, src = axis_port(graph, drv, driver, axis_name)
                fit = graph.AddNode(f'{name}__fit', fit_cb)
                graph = mark_role(graph, fit, 'bructrl_conn')
                graph.UpdateNodeParms(fit, fit_parms)
                src.connect(fit.val_in)
                drive = fit.result_out
                if not is_float:
                    # only comp is wired; the other components stay 0
                    vec = graph.AddNode(f'{name}__vec', 'FloatToVector2' if kind == 'vec2' else 'FloatToVector3')
                    graph = mark_role(graph, vec, 'bructrl_conn')
                    comp_in = graph.FindNodeInput(vec, comp)
                    fit.result_out.connect(comp_in)
                    drive = vec.vector_out
                graph, add = stack_onto(graph, drive, portid, name)
                props: Dict = {
                    'kind': 'conn', 'driver': driver, 'axis': axis_name, 'target': nname, 'port': port, 'comp': comp_name,
                    'mode': mode, 'fit_src': [fit_src.x(), fit_src.y()], 'fit_dst': [fit_dst.x(), fit_dst.y()]}
                graph = set_bructrl_props(graph, add, props)
                # a joint's existing layer follows a newly driven shared port (its pivot)
                if not layered and ncallback == 'TransformObject':
                    joint_layer = graph.FindNode(f'{nname}_drv')
                    if has_tag(graph, joint_layer, 'bructrl_drv'):
                        graph = sync_layer(graph, node, joint_layer)
    return graph


# <key>__offset places the shape: whatever fed the output <key>__xform, moved by offset_t/r/s
# (srt, xyz). Without a <key>__frame output (not a handle), <key>__xform then comes from
# <key>__offset. The shape's prims are renamed to the key (see name_shape), so one shape serves
# many controls. Marker prims move by the value of <key> (its __eff) in the shape's own space,
# one unit per unit, so offset_s scales their travel with the shape; marker_axis is the axis a
# Float moves them on. <key>__shape moves the whole shape by <key>__offset into shapes_output.
@subgraph
@namespace('bructrl')
def create_control_shape(
        graph: ApexGraphHandle,
        key: String,
        shape: Geometry,
        marker_axis: String = 'x',
        offset_t: Vector3 = Vector3(0, 0, 0),
        offset_r: Vector3 = Vector3(0, 0, 0),
        offset_s: Vector3 = Vector3(1, 1, 1),
        shapes_output: String = 'Control.shp') -> ApexGraphHandle:
    shape_name = f'{key}__shape'
    offset_name = f'{key}__offset'
    is_handle = has_output(graph, f'{key}__frame')
    place = output_feed(graph, f'{key}__xform')
    place_ok = key != '' and graph.IsValidID(place)
    named = name_shape(shape, key)
    has_marker = len(apex.geo.GlobPrims(named, f'@name={key}__marker')) > 0
    marker_taken = has_marker and (node_exists(graph, f'{key}__marker_t') or node_exists(graph, f'{key}__marker_xform') or node_exists(graph, f'{key}__marker'))
    taken = key != '' and (node_exists(graph, shape_name) or node_exists(graph, offset_name) or node_exists(graph, f'{key}__geo') or marker_taken)
    drive = ApexPortID()
    drive_ok: Bool = True
    is_float: Bool = False
    if has_marker:
        drive, drive_ok = driver_port(graph, key, 'x')
        _, _, datatype, _, _, _, _ = graph.PortData(drive)
        is_float = datatype == 'Float'
    axis_ok = not is_float or marker_axis == 'x' or marker_axis == 'y'
    total = apex.geo.NumPrims(shape)
    output_ok = shapes_output != ''
    ok = place_ok and total > 0 and drive_ok and axis_ok and output_ok and not taken
    graph = Log(graph, severity=2 if taken else -1, formatstring=f'create_control_shape: "{key}" already has a shape (a node {shape_name}, {offset_name}, {key}__geo or a marker node exists); nothing done')
    graph = Log(graph, severity=-1 if key != '' else 2, formatstring='create_control_shape: empty key')
    graph = Log(graph, severity=2 if key != '' and not place_ok else -1, formatstring=f'create_control_shape: no output "{key}__xform" with one source')
    graph = Log(graph, severity=-1 if total > 0 else 2, formatstring='create_control_shape: shape has no primitives')
    graph = Log(graph, severity=-1 if drive_ok else 2, formatstring=f'create_control_shape: the shape has marker prims, but "{key}" is not a graph input to move them')
    graph = Log(graph, severity=-1 if axis_ok else 2, formatstring=f'create_control_shape: marker_axis must be "x" or "y", got "{marker_axis}"')
    graph = Log(graph, severity=-1 if output_ok else 2, formatstring='create_control_shape: empty shapes_output')

    if ok:
        offset = graph.AddNode(offset_name, 'TransformObject')
        graph = mark_role(graph, offset, 'bructrl_internal')
        graph.UpdateNodeParms(offset, {'t': offset_t, 'r': offset_r, 's': offset_s})
        place.connect(offset.parent_in)
        # a handle's __xform stays its joint
        if not is_handle:
            offset.xform_out.promote(f'{key}__xform')

        geo = graph.AddNode(f'{key}__geo', 'Value<Geometry>')
        graph = mark_role(graph, geo, 'bructrl_internal')
        graph.UpdateNodeParms(geo, {'parm': named})
        geo_port = geo.value_out
        if has_marker:
            graph, vec_out = marker_drive(graph, drive, key, f'{key}__marker_t', marker_axis)
            marker_m = graph.AddNode(f'{key}__marker_xform', 'transform::Build')
            graph = mark_role(graph, marker_m, 'bructrl_internal')
            vec_out.connect(marker_m.t_in)
            marker = graph.AddNode(f'{key}__marker', 'geo::Transform')
            graph = mark_role(graph, marker, 'bructrl_internal')
            # grouptype 4: primitives
            graph.UpdateNodeParms(marker, {'group': f'@name={key}__marker', 'grouptype': 4})
            geo_port.connect(marker.geo_in)
            marker_m.m_out.connect(marker.xform_in)
            geo_port = marker.geo_out
        moved = graph.AddNode(shape_name, 'geo::Transform')
        graph = mark_role(graph, moved, 'bructrl_internal')
        geo_port.connect(moved.geo_in)
        offset.xform_out.connect(moved.xform_in)

        merge = graph.AddOrUpdateNode(f'{shapes_output}__merge', 'geo::Merge')
        graph = mark_role(graph, merge, 'bructrl_internal')
        merge_in = graph.GetSubPort(merge.src_in, key)
        moved.geo_out.connect(merge_in)
        merge.geo_out.promote(shapes_output)
    return graph
