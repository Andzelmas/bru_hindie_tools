# KineFX world transform: 3x3 transform plus P
def point_world(skel: Geometry, pt: Int) -> Matrix4[world]:
    rot: Matrix3 = skel.PointAttribValue(pt, 'transform')
    pos: Vector3 = skel.PointAttribValue(pt, 'P')
    world = apex.transform.Translate(Convert_Matrix3_Matrix4(rot), pos)
    return world

# points carrying tag, ordered by their index attribute; ok is False on missing or duplicate indices
def collect_tagged(skel: Geometry, tag: String, index_attrib: String, label: String) -> tuple[IntArray[pts], Bool[ok]]:
    tags_type, _, _ = skel.PointAttribData('tags')
    index_type, _, _ = skel.PointAttribData(index_attrib)
    keys = IntArray()
    found = IntArray()
    missing = 0
    if tags_type == 'StringArray':
        for pt in skel.points():
            tags: StringArray = skel.PointAttribValue(pt, 'tags')
            if apex.array.Find(tags, tag) >= 0:
                key = -1
                if index_type == 'Int':
                    key: Int = skel.PointAttribValue(pt, index_attrib)
                if key < 0:
                    missing = missing + 1
                keys.append(key)
                found.append(pt)
    sorted_keys = keys
    sorted_keys.sort()
    pts = IntArray()
    duplicates = 0
    prev = -1
    for k in sorted_keys:
        pts.append(found[apex.array.Find(keys, k)])
        if k == prev and k >= 0:
            duplicates = duplicates + 1
        prev = k
    has_tags = tags_type == 'StringArray'
    ok = Log(has_tags, severity=-1 if has_tags else 2, formatstring=f'{label}: no string array attribute "tags"')
    has_points = len(found) > 0
    ok = Log(ok and has_points, severity=2 if has_tags and not has_points else -1, formatstring=f'{label}: no points tagged "{tag}"')
    ok = Log(ok and missing == 0, severity=2 if missing > 0 else -1, formatstring=f'{label}: {missing} points tagged "{tag}" have no Int "{index_attrib}"')
    ok = Log(ok and duplicates == 0, severity=2 if duplicates > 0 else -1, formatstring=f'{label}: duplicate "{index_attrib}" values among points tagged "{tag}"')
    return pts, ok


# APEX Script has no while or break: walks are range loops over a growing queue.
# In nested loops d[key] = value is lost; d = apex.dict.Set(d, key, value) keeps it.

# The region around the seeds, cut out of the graph: the seeds' upstream cone, plus what they
# feed when downstream is on. TransformObjects not matching seeds or allow stop the walk, as do
# nodes matching stop. An outside node fed only by graph inputs (or by nothing) that isn't a wall
# comes along, so those inputs stay live. Every other wire from outside now comes from a Value
# node <node>__<port> holding the value from one cook of the whole graph with parms (include any
# geometry inputs it needs), its parm promoted as <node>.<port>. So the region cooks like the full
# graph with nothing bound. The cut values and the parms the region still reads also become the
# region's default parms and come out as frozen. Patterns match top-level nodes; a subnet counts
# as one node.
@subgraph
@namespace('bruhelper')
def extract_region(
        graph: ApexGraphHandle,
        seeds: String,
        allow: String = '',
        stop: String = '',
        parms: Dict = Dict(),
        downstream: Bool = False) -> tuple[ApexGraphHandle[region], Dict[frozen]]:
    all_nodes = graph.FindNodes('/*')
    count = len(all_nodes)
    output_node = graph.FindNode('output')

    allowed: Dict = {}
    if allow != '':
        for n in graph.FindNodes(f'({allow}) & /*'):
            name, _, _, _, _, _, _, _ = graph.NodeData(n)
            allowed = apex.dict.Set(allowed, name, True)
    inside: Dict = {}
    members: ApexNodeIDArray = []
    for n in graph.FindNodes(f'({seeds}) & /*'):
        name, _, _, _, _, _, _, _ = graph.NodeData(n)
        if name != 'parms' and name != 'output':
            inside = apex.dict.Set(inside, name, True)
            members.append(n)
    seed_nodes = members
    reached = inside

    walls: Dict = {'parms': True, 'output': True}
    for n in graph.FindNodes('%callback(TransformObject) & /*'):
        name, _, _, _, _, _, _, _ = graph.NodeData(n)
        if not apex.dict.Contains(allowed, name):
            walls = apex.dict.Set(walls, name, True)
    if stop != '':
        for n in graph.FindNodes(f'({stop}) & /*'):
            name, _, _, _, _, _, _, _ = graph.NodeData(n)
            walls = apex.dict.Set(walls, name, True)

    for k in range(count):
        if k < len(members):
            node = members[k]
            for p in graph.NodeInputs(node):
                _, _, datatype, _, _, _, _ = graph.PortData(p)
                # a variadic port lists its subports' wires too
                if apex.string.Find(datatype, 'VariadicArg') != 0:
                    for src in graph.GetConnectedPorts(p):
                        src_node = graph.PortNode(src)
                        src_name, _, _, _, _, _, _, _ = graph.NodeData(src_node)
                        if not apex.dict.Contains(inside, src_name) and not apex.dict.Contains(walls, src_name):
                            inside = apex.dict.Set(inside, src_name, True)
                            members.append(src_node)

    if downstream:
        down = seed_nodes
        for k in range(count):
            if k < len(down):
                node = down[k]
                for p in graph.NodeOutputs(node):
                    _, _, datatype, _, _, _, _ = graph.PortData(p)
                    if apex.string.Find(datatype, 'VariadicArg') != 0:
                        for dst in graph.GetConnectedPorts(p):
                            dst_node = graph.PortNode(dst)
                            dst_name, _, _, _, _, _, _, _ = graph.NodeData(dst_node)
                            # also through nodes the upstream walk already took
                            if not apex.dict.Contains(reached, dst_name) and not apex.dict.Contains(walls, dst_name):
                                reached = apex.dict.Set(reached, dst_name, True)
                                down.append(dst_node)
                                if not apex.dict.Contains(inside, dst_name):
                                    inside = apex.dict.Set(inside, dst_name, True)
                                    members.append(dst_node)

    cut_src: ApexPortIDArray = []
    cut_dst: ApexPortIDArray = []
    cut_names: StringArray = []
    cut_holders: StringArray = []
    fed_by_inputs: ApexNodeIDArray = []
    for node in members:
        for p in graph.NodeInputs(node):
            _, _, datatype, _, _, _, _ = graph.PortData(p)
            if apex.string.Find(datatype, 'VariadicArg') != 0:
                for src in graph.GetConnectedPorts(p):
                    src_node = graph.PortNode(src)
                    src_name, _, _, _, _, _, _, _ = graph.NodeData(src_node)
                    if src_name != 'parms' and not apex.dict.Contains(inside, src_name):
                        live: Bool = not apex.dict.Contains(walls, src_name)
                        for q in graph.NodeInputs(src_node):
                            _, _, q_type, _, _, _, _ = graph.PortData(q)
                            if apex.string.Find(q_type, 'VariadicArg') != 0:
                                for q_src in graph.GetConnectedPorts(q):
                                    q_name, _, _, _, _, _, _, _ = graph.NodeData(graph.PortNode(q_src))
                                    if q_name != 'parms':
                                        live = False
                        if live:
                            inside = apex.dict.Set(inside, src_name, True)
                            fed_by_inputs.append(src_node)
                        else:
                            port_name, _, _, _, _, _, _ = graph.PortData(src)
                            cut_src.append(src)
                            cut_dst.append(p)
                            cut_names.append(f'{src_name}.{port_name}')
                            cut_holders.append(f'{src_name}__{port_name}')
    members.extend(fed_by_inputs)

    # cook the full graph once for the values crossing the cut
    probed: Dict = {}
    probe_names: StringArray = []
    probe_srcs: ApexPortIDArray = []
    probe_holders: StringArray = []
    probe_outputs: ApexPortIDArray = []
    for i in range(len(cut_src)):
        name = cut_names[i]
        if not apex.dict.Contains(probed, name):
            probed = apex.dict.Set(probed, name, True)
            probe_names.append(name)
            probe_srcs.append(cut_src[i])
            probe_holders.append(cut_holders[i])
            probe_outputs.append(graph.PromoteOutput(cut_src[i], name, output_node))
    measured = graph.Invoke(probe_names, '', parms)
    for out in probe_outputs:
        graph.DisconnectPort(out, True)

    # an unbound graph input reads its node's parm (invokegraph ignores the graph's default
    # parms), so each cut value sits in a Value node behind its input
    holder_names: StringArray = []
    for j in range(len(probe_names)):
        name = probe_names[j]
        _, _, datatype, _, _, _, _ = graph.PortData(probe_srcs[j])
        new_name = graph.FindUniqueNodeName(probe_holders[j])
        holder = graph.AddNode(new_name, f'Value<{datatype}>')
        keymap: Dict = {}
        keymap = apex.dict.Set(keymap, name, 'parm')
        graph.UpdateNodeParms(holder, apex.dict.Transfer(Dict(), measured, keymap))
        holder_in = graph.FindNodeInput(holder, 'parm')
        holder_in.promote(name)
        holder_names.append(new_name)
    for i in range(len(cut_src)):
        graph.FindAndRemoveWire(cut_src[i], cut_dst[i], False)
        for j in range(len(probe_names)):
            if probe_names[j] == cut_names[i]:
                holder_out = graph.FindNodeOutput(graph.FindNode(holder_names[j]), 'value')
                dst = cut_dst[i]
                holder_out.connect(dst)

    outside: ApexNodeIDArray = []
    for n in all_nodes:
        name, _, _, _, _, _, _, _ = graph.NodeData(n)
        if not apex.dict.Contains(inside, name) and name != 'parms' and name != 'output':
            outside.append(n)
    # last node first: in graph order DeleteNodes is about 20x slower
    outside.reverse()
    graph.DeleteNodes(outside)

    for p in graph.GraphOutputs():
        name, _, _, _, connected, _, _ = graph.PortData(p)
        if not connected and name != 'next':
            graph.DisconnectPort(p, True)
    frozen: Dict = {}
    missing: StringArray = []
    for p in graph.GraphInputs():
        name, _, _, _, connected, _, _ = graph.PortData(p)
        if name != 'next':
            if not connected:
                graph.DisconnectPort(p, True)
            else:
                keymap: Dict = {}
                keymap = apex.dict.Set(keymap, name, name)
                if apex.dict.Contains(measured, name):
                    frozen = apex.dict.Transfer(frozen, measured, keymap)
                elif apex.dict.Contains(probed, name):
                    missing.append(name)
                elif apex.dict.Contains(parms, name):
                    frozen = apex.dict.Transfer(frozen, parms, keymap)
    graph.SetDefaultParms(frozen, False, True)

    found = len(seed_nodes) > 0
    graph = Log(graph, severity=-1 if found else 2, formatstring=f'extract_region: no top-level node matches seeds "{seeds}"')
    graph = Log(graph, severity=1 if len(missing) > 0 else -1, formatstring=f'extract_region: no value cooked for {missing}')
    graph = Log(graph, severity=0 if found else -1, formatstring=f'extract_region: {len(members)} nodes, {len(probe_names)} cut inputs')
    return graph, frozen

# SplineInterpolateTransforms created from cvs found in the guides_geo
# If the cvs have parents in sops, the guides_geo should have those parents (connected to cvs too)
# cvs parents in guides_geo are used only for the name, the parents points are found in skel_geo
# SplineInterpolateTransforms xforms out port connects to the joint deformers, found with joints_tag
# This function expects that the joint deformers TransformObjects are already created and 
# that the points in skel_geo with the same names as the joint deformer TransformObjects exist.
# index_attrib is used to sort the cvs and the joint deformers, so the connections align
# on cvs an attribute named cv_frame can be used to modify the cvs matrices before going into the SplineInterpolateTransforms
# This way the cv_frame can be the correct curve transform, and the cvs point transform can be what the user sees
# This is especially useful when mirroring joints: moving a joint in x+ will correctly move a joint on the opposite side with the same value
@subgraph
@namespace('bruhelper')
def create_control_curve(
            graph: ApexGraphHandle,
            guides_geo: Geometry,
            skel_geo: Geometry,
            cvs_tag: String = '',
            joints_tag: String = '',
            spline_name: String = '',
            index_attrib: String = 'cv_index',
            splinetype: Int = 1,
            order: Int = 4,
            lookattype: Int = 1,
            lookataxis: Vector3 = Vector3(0,0,1),
            stretchtype: Int = 0,
            startoffset: Float = 0.0,
            endoffset: Float = 1.0,
            user_tag: String = '',
            disconnect_joints: Bool = False) -> ApexGraphHandle:
    prefix = spline_name
    if prefix == '':
        prefix = cvs_tag
    spline_node_name = f'{prefix}_spline'

    cv_pts, cvs_ok = collect_tagged(guides_geo, cvs_tag, index_attrib, 'cvs')
    joint_pts, joints_ok = collect_tagged(skel_geo, joints_tag, index_attrib, 'joints')
    num_cvs = len(cv_pts)
    num_joints = len(joint_pts)

    # NURBS needs at least order CVs; Bezier also needs num_cvs % (order - 1) == 1
    count_ok = order >= 2 and num_cvs >= order
    if splinetype == 0 and order >= 2:
        count_ok = count_ok and num_cvs % (order - 1) == 1
    count_ok = Log(count_ok, severity=-1 if count_ok or not cvs_ok else 2, formatstring=f'{num_cvs} cvs is not a valid count for order {order} (splinetype {splinetype})')

    if cvs_ok and joints_ok and count_ok:
        spline_parms = {
            'splinetype': splinetype,
            'order': order,
            'lookattype': lookattype,
            'lookataxis': lookataxis,
            'startoffset': startoffset,
            'endoffset': endoffset,
            'stretchtype': stretchtype
        }
        # AddOrUpdateNode and named subports: running again (or a second curve sharing cvs) updates instead of duplicating
        spline, _ = graph.AddOrUpdateNode(spline_node_name, 'rig::SplineInterpolateTransforms::3.0', parms=spline_parms)
        graph.UpdateNodeTags(spline, [user_tag], False)
        spline_cvs = graph.FindNodeInput(spline, 'cvs')
        spline_xforms = graph.FindNodeOutput(spline, 'xforms')

        frame_type, _, _ = guides_geo.PointAttribData('cv_frame')
        has_frame = frame_type == 'Matrix4'
        has_frame = Log(has_frame, severity=-1 if has_frame else 1, formatstring='guides geometry has no Matrix4 "cv_frame"; cvs use their control frames (no cv offset)')
        scale_type, _, _ = guides_geo.PointAttribData('scaleinheritance')
        tags_type, _, _ = guides_geo.PointAttribData('tags')

        rest_cvs = Matrix4Array()
        for pt in cv_pts:
            name: String = guides_geo.PointAttribValue(pt, 'name')
            world = point_world(guides_geo, pt)
            frame = world
            if has_frame:
                frame: Matrix4 = guides_geo.PointAttribValue(pt, 'cv_frame')
            rest_cvs.append(frame)

            # parent by the guide parent's name, rest taken from Base.skel so guide copies can't drift
            restlocal = world
            parent = ApexNodeID()
            parent_pt = guides_geo.GetParent(pt)
            if parent_pt >= 0:
                parent_name: String = guides_geo.PointAttribValue(parent_pt, 'name')
                base_pts, base_count = skel_geo.FindPointAttribValue('name', parent_name)
                parent = graph.FindNode(parent_name)
                parent_ok = base_count == 1 and graph.IsValidID(parent)
                parent_ok = Log(parent_ok, severity=-1 if parent_ok else 1, formatstring=f'cv "{name}": parent "{parent_name}" is not in skel_geo and the graph; left unparented')
                if parent_ok:
                    base_pt = base_pts[0]
                    guide_p: Vector3 = guides_geo.PointAttribValue(parent_pt, 'P')
                    base_p: Vector3 = skel_geo.PointAttribValue(base_pt, 'P')
                    drift = Length(guide_p - base_p)
                    matches = drift < 0.0001
                    matches = Log(matches, severity=-1 if matches else 1, formatstring=f'cv "{name}": guide parent "{parent_name}" is {drift} away from Base.skel; Base.skel is used')
                    restlocal = world * Invert(point_world(skel_geo, base_pt))
                if not parent_ok:
                    parent = ApexNodeID()

            scale_inherit = 0
            if scale_type == 'Int':
                scale_inherit: Int = guides_geo.PointAttribValue(pt, 'scaleinheritance')

            ctrl, _ = graph.AddOrUpdateNode(f'{name}_cv', 'TransformObject', parms={'restlocal': restlocal, 'scaleinheritance': scale_inherit})
            graph.UpdateNodeTags(ctrl, [user_tag], False)
            if tags_type == 'StringArray':
                tags: StringArray = guides_geo.PointAttribValue(pt, 'tags')
                graph.UpdateNodeTags(ctrl, tags, False)
            if graph.IsValidID(parent):
                parent.xform_out.connect(ctrl.parent_in)
                parent.localxform_out.connect(ctrl.parentlocal_in)

            # cv = cv_offset * control world, so the spline always gets cv_frame-oriented cvs
            cv_sub = graph.GetSubPort(spline_cvs, name)
            if has_frame:
                cv_offset, _ = graph.AddOrUpdateNode(f'{name}_cvoffset', 'Multiply<Matrix4>', parms={'a': frame * Invert(world)})
                graph.UpdateNodeTags(cv_offset, [user_tag], False)
                ctrl_sub = graph.GetSubPort(graph.FindNodeInput(cv_offset, 'b'), 'ctrl')
                ctrl.xform_out.connect(ctrl_sub)
                cv_offset.result_out.connect(cv_sub)
            if not has_frame:
                ctrl.xform_out.connect(cv_sub)

        # rest samples with the same settings as the rig's spline node
        _, _, rest_samples = apex.rig.SplineInterpolateTransformsToArray(
            cvs=rest_cvs, splinetype=splinetype, order=order, numsamples=num_joints,
            lookataxis=lookataxis, lookattype=lookattype, stretchtype=stretchtype,
            startoffset=startoffset, endoffset=endoffset)

        # joint world = joint_offset * sample, fed to the joint's xform input
        for k, pt in enumerate(joint_pts):
            joint_name: String = skel_geo.PointAttribValue(pt, 'name')
            joint = graph.FindNode(joint_name)
            graph.UpdateNodeTags(joint, [user_tag], False)
            offset = point_world(skel_geo, pt) * Invert(rest_samples[k])
            joint_offset, _ = graph.AddOrUpdateNode(f'{joint_name}_{prefix}_splineoffset', 'Multiply<Matrix4>', parms={'a': offset})
            graph.UpdateNodeTags(joint_offset, [user_tag], False)
            sample_sub = graph.GetSubPort(spline_xforms, joint_name)
            offset_sub = graph.GetSubPort(graph.FindNodeInput(joint_offset, 'b'), 'sample')
            sample_sub.connect(offset_sub)
            joint_offset.result_out.connect(joint.xform_in)
            # xform sets the world transform; without a parent, localxform equals world
            if disconnect_joints:
                for port_name in ('parent', 'parentlocal', 't', 'r', 's'):
                    graph.DisconnectPort(graph.FindNodeInput(joint, port_name))
                local_readers = len(graph.GetConnectedPorts(joint.localxform_out))
                unread = local_readers == 0
                unread = Log(unread, severity=-1 if unread else 1, formatstring=f'joint "{joint_name}": parent disconnected but {local_readers} ports read its localxform, which is now its world transform')
    return graph

# Curve samples that take their rotation from the cvs instead of the curve's direction.
# Each output sits on the curve and is turned by the cvs' rotation since rest, blended with the
# curve's own weights at that sample: the rotations ride on the curve as a point attribute that
# PrimUV reads, so the weights follow the samples live. At rest every output is a pure translation.
# stretchtype 0 spaces the samples evenly by arc length, 1 by parameter; startoffset and endoffset
# are unit parametric, as on SplineInterpolateTransforms.
def curve_cv_frames(
            cvs: Matrix4Array,
            rest_cvs: Matrix4Array,
            numsamples: Int,
            splinetype: Int,
            order: Int,
            stretchtype: Int,
            startoffset: Float,
            endoffset: Float) -> Matrix4Array[xforms]:
    geo = apex.rig.ControlSplineFromArray.v3_0(cvs=cvs, splinetype=splinetype, order=order)

    rots = Vector4Array()
    first = Vector4(0.0, 0.0, 0.0, 1.0)
    for i, cv in enumerate(cvs):
        q = apex.quaternion.FromMatrix(Invert(rest_cvs[i]) * cv)
        if i == 0:
            first = q
        # q and -q are the same rotation; the blend needs them on one side
        if DotProduct(q, first) < 0.0:
            q = Negate(q)
        rots.append(q)
    # SetPointAttribValues creates the attribute, FromArray only fills an existing one
    geo.SetPointAttribValues(attribname='cv_rot', value=first)
    geo.SetPointAttribValuesFromArray(values=rots, attribname='cv_rot')

    ends = FloatArray()
    ends.append(startoffset)
    ends.append(endoffset)
    unit_parm = IntArray()
    unit_parm.append(0)
    _, arc_ends, _, _ = apex.rig.SplineOffsetsToArray(geo=geo, primnum=0, offset=ends, interp=unit_parm)
    a = startoffset
    b = endoffset
    interp = 0
    if stretchtype == 0:
        a = arc_ends[0]
        b = arc_ends[1]
        interp = 1
    last = 1
    if numsamples > 1:
        last = numsamples - 1
    offsets = FloatArray()
    for k in range(numsamples):
        offsets.append(a + (b - a) * Convert_Int_Float(k) / Convert_Int_Float(last))
    interps = IntArray()
    interps.append(interp)
    params, _, _, _ = apex.rig.SplineOffsetsToArray(geo=geo, primnum=0, offset=offsets, interp=interps)

    xforms = Matrix4Array()
    for u in params:
        uvw = Vector3(u, 0.0, 0.0)
        pos = Vector3(0.0, 0.0, 0.0)
        pos, _ = geo.PrimUV(primnum=0, uvw=uvw, attribname='P')
        rot = Vector4(0.0, 0.0, 0.0, 1.0)
        rot, _ = geo.PrimUV(primnum=0, uvw=uvw, attribname='cv_rot')
        rot, _ = Normalize(rot)
        rot_m: Matrix4 = apex.quaternion.ToMatrix(rot)
        xforms.append(apex.transform.Translate(rot_m, pos))
    return xforms

# create_control_curve with the curve's rotation replaced: the joints get their positions from the
# curve and their rotations from the cvs (see curve_cv_frames), so a bent curve doesn't twist them.
# The spline node is a subnet holding curve_cv_frames, fed by an array of the cvs, so the rig doesn't
# need this library. Each joint reads its sample with array::Get into the same offset as before.
@subgraph
@namespace('bruhelper')
def create_control_curve_cvrot(
            graph: ApexGraphHandle,
            guides_geo: Geometry,
            skel_geo: Geometry,
            cvs_tag: String = '',
            joints_tag: String = '',
            spline_name: String = '',
            index_attrib: String = 'cv_index',
            splinetype: Int = 1,
            order: Int = 4,
            stretchtype: Int = 0,
            startoffset: Float = 0.0,
            endoffset: Float = 1.0,
            user_tag: String = '',
            cvs_user_tag: String = '',
            disconnect_joints: Bool = False) -> ApexGraphHandle:
    prefix = spline_name
    if prefix == '':
        prefix = cvs_tag
    spline_node_name = f'{prefix}_spline'

    cv_pts, cvs_ok = collect_tagged(guides_geo, cvs_tag, index_attrib, 'cvs')
    joint_pts, joints_ok = collect_tagged(skel_geo, joints_tag, index_attrib, 'joints')
    num_cvs = len(cv_pts)
    num_joints = len(joint_pts)

    # NURBS needs at least order CVs; Bezier also needs num_cvs % (order - 1) == 1
    count_ok = order >= 2 and num_cvs >= order
    if splinetype == 0 and order >= 2:
        count_ok = count_ok and num_cvs % (order - 1) == 1
    count_ok = Log(count_ok, severity=-1 if count_ok or not cvs_ok else 2, formatstring=f'{num_cvs} cvs is not a valid count for order {order} (splinetype {splinetype})')

    if cvs_ok and joints_ok and count_ok:
        # the cvs in index order, gathered into one array for the subnet
        cv_array, _ = graph.AddOrUpdateNode(f'{prefix}_cvs', 'array::Build<Matrix4>')
        graph.UpdateNodeTags(cv_array, [user_tag], False)
        cv_values = graph.FindNodeInput(cv_array, 'values')

        frame_type, _, _ = guides_geo.PointAttribData('cv_frame')
        has_frame = frame_type == 'Matrix4'
        has_frame = Log(has_frame, severity=-1 if has_frame else 1, formatstring='guides geometry has no Matrix4 "cv_frame"; cvs use their control frames (no cv offset)')
        scale_type, _, _ = guides_geo.PointAttribData('scaleinheritance')
        tags_type, _, _ = guides_geo.PointAttribData('tags')

        rest_cvs = Matrix4Array()
        for pt in cv_pts:
            name: String = guides_geo.PointAttribValue(pt, 'name')
            world = point_world(guides_geo, pt)
            frame = world
            if has_frame:
                frame: Matrix4 = guides_geo.PointAttribValue(pt, 'cv_frame')
            rest_cvs.append(frame)

            # parent by the guide parent's name, rest taken from Base.skel so guide copies can't drift
            restlocal = world
            parent = ApexNodeID()
            parent_pt = guides_geo.GetParent(pt)
            if parent_pt >= 0:
                parent_name: String = guides_geo.PointAttribValue(parent_pt, 'name')
                base_pts, base_count = skel_geo.FindPointAttribValue('name', parent_name)
                parent = graph.FindNode(parent_name)
                parent_ok = base_count == 1 and graph.IsValidID(parent)
                parent_ok = Log(parent_ok, severity=-1 if parent_ok else 1, formatstring=f'cv "{name}": parent "{parent_name}" is not in skel_geo and the graph; left unparented')
                if parent_ok:
                    base_pt = base_pts[0]
                    guide_p: Vector3 = guides_geo.PointAttribValue(parent_pt, 'P')
                    base_p: Vector3 = skel_geo.PointAttribValue(base_pt, 'P')
                    drift = Length(guide_p - base_p)
                    matches = drift < 0.0001
                    matches = Log(matches, severity=-1 if matches else 1, formatstring=f'cv "{name}": guide parent "{parent_name}" is {drift} away from Base.skel; Base.skel is used')
                    restlocal = world * Invert(point_world(skel_geo, base_pt))
                if not parent_ok:
                    parent = ApexNodeID()

            scale_inherit = 0
            if scale_type == 'Int':
                scale_inherit: Int = guides_geo.PointAttribValue(pt, 'scaleinheritance')

            ctrl, _ = graph.AddOrUpdateNode(f'{name}_cv', 'TransformObject', parms={'restlocal': restlocal, 'scaleinheritance': scale_inherit})
            graph.UpdateNodeTags(ctrl, [user_tag, cvs_user_tag], False)
            if tags_type == 'StringArray':
                tags: StringArray = guides_geo.PointAttribValue(pt, 'tags')
                graph.UpdateNodeTags(ctrl, tags, False)
            if graph.IsValidID(parent):
                parent.xform_out.connect(ctrl.parent_in)
                parent.localxform_out.connect(ctrl.parentlocal_in)

            # cv = cv_offset * control world, so the curve always gets cv_frame-oriented cvs
            cv_sub = graph.GetSubPort(cv_values, name)
            if has_frame:
                cv_offset, _ = graph.AddOrUpdateNode(f'{name}_cvoffset', 'Multiply<Matrix4>', parms={'a': frame * Invert(world)})
                graph.UpdateNodeTags(cv_offset, [user_tag], False)
                ctrl_sub = graph.GetSubPort(graph.FindNodeInput(cv_offset, 'b'), 'ctrl')
                ctrl.xform_out.connect(ctrl_sub)
                cv_offset.result_out.connect(cv_sub)
            if not has_frame:
                ctrl.xform_out.connect(cv_sub)

        # a subnet has no update in place: running again replaces it
        old_spline = graph.FindNode(spline_node_name)
        if graph.IsValidID(old_spline):
            graph.DeleteNodes([old_spline])
        spline = graph.AddSubnet(curve_cv_frames, spline_node_name)
        graph.UpdateNodeTags(spline, [user_tag], False)
        spline_parms = {
            'rest_cvs': rest_cvs,
            'numsamples': num_joints,
            'splinetype': splinetype,
            'order': order,
            'stretchtype': stretchtype,
            'startoffset': startoffset,
            'endoffset': endoffset,
        }
        graph.UpdateNodeParms(spline, spline_parms, False)
        cv_array.result_out.connect(graph.FindNodeInput(spline, 'cvs'))
        spline_xforms = graph.FindNodeOutput(spline, 'xforms')

        # the same code as the subnet, so the offsets match it exactly at rest
        rest_samples = curve_cv_frames(rest_cvs, rest_cvs, num_joints, splinetype, order, stretchtype, startoffset, endoffset)

        # joint world = joint_offset * sample, fed to the joint's xform input
        for k, pt in enumerate(joint_pts):
            joint_name: String = skel_geo.PointAttribValue(pt, 'name')
            joint = graph.FindNode(joint_name)
            graph.UpdateNodeTags(joint, [user_tag], False)
            sample, _ = graph.AddOrUpdateNode(f'{joint_name}_{prefix}_sample', 'array::Get<Matrix4>', parms={'index': k})
            graph.UpdateNodeTags(sample, [user_tag], False)
            spline_xforms.connect(graph.FindNodeInput(sample, 'array'))
            offset = point_world(skel_geo, pt) * Invert(rest_samples[k])
            joint_offset, _ = graph.AddOrUpdateNode(f'{joint_name}_{prefix}_splineoffset', 'Multiply<Matrix4>', parms={'a': offset})
            graph.UpdateNodeTags(joint_offset, [user_tag], False)
            offset_sub = graph.GetSubPort(graph.FindNodeInput(joint_offset, 'b'), 'sample')
            sample.value_out.connect(offset_sub)
            joint_offset.result_out.connect(joint.xform_in)
            # xform sets the world transform; without a parent, localxform equals world
            if disconnect_joints:
                for port_name in ('parent', 'parentlocal', 't', 'r', 's'):
                    graph.DisconnectPort(graph.FindNodeInput(joint, port_name))
                local_readers = len(graph.GetConnectedPorts(joint.localxform_out))
                unread = local_readers == 0
                unread = Log(unread, severity=-1 if unread else 1, formatstring=f'joint "{joint_name}": parent disconnected but {local_readers} ports read its localxform, which is now its world transform')
    return graph

# node is valid only when exactly one top-level node matches
def find_one(graph: ApexGraphHandle, pattern: String) -> tuple[ApexNodeID[node], Bool[found]]:
    nodes = graph.FindNodes(f'({pattern}) & /*')
    found: Bool = len(nodes) == 1
    node = ApexNodeID()
    if found:
        node = nodes[0]
    return node, found

# The points of skel carrying tag, root first. They must form one unbranched chain in the
# hierarchy, which gives the order.
def tagged_chain(skel: Geometry, tag: String) -> tuple[IntArray[chain], Bool[ok]]:
    tags_type, _, _ = skel.PointAttribData('tags')
    tagged: Dict = {}
    pts = IntArray()
    if tags_type == 'StringArray':
        for pt in skel.points():
            tags: StringArray = skel.PointAttribValue(pt, 'tags')
            if apex.array.Find(tags, tag) >= 0:
                tagged = apex.dict.Set(tagged, f'{pt}', True)
                pts.append(pt)
    roots = 0
    root = -1
    branches = 0
    child_of: Dict = {}
    for pt in pts:
        parent = skel.GetParent(pt)
        parent_key = f'{parent}'
        if apex.dict.Contains(tagged, parent_key):
            if apex.dict.Contains(child_of, parent_key):
                branches = branches + 1
            child_of = apex.dict.Set(child_of, parent_key, pt)
        if not apex.dict.Contains(tagged, parent_key):
            roots = roots + 1
            root = pt
    chain = IntArray()
    cur = root
    for k in range(len(pts)):
        if cur >= 0:
            chain.append(cur)
            nxt, _ = apex.dict.Get(child_of, f'{cur}', -1)
            cur = nxt
    has_tags = tags_type == 'StringArray'
    ok = Log(has_tags, severity=-1 if has_tags else 2, formatstring='create_ik: no string array attribute "tags" on the skeleton')
    has_points = len(pts) > 0
    ok = Log(ok and has_points, severity=2 if has_tags and not has_points else -1, formatstring=f'create_ik: no joints tagged "{tag}"')
    one_chain = roots == 1 and branches == 0 and len(chain) == len(pts)
    ok = Log(ok and one_chain, severity=2 if has_points and not one_chain else -1, formatstring=f'create_ik: the joints tagged "{tag}" are not one unbranched chain ({roots} roots, {branches} branches)')
    return chain, ok

# world transform of the guide named name, else fallback
def guide_world(guides: Geometry, name: String, fallback: Matrix4) -> tuple[Matrix4[world], Bool[ok]]:
    world = fallback
    ok: Bool = True
    if name != '':
        pts, count = guides.FindPointAttribValue('name', name)
        ok = count == 1
        if ok:
            world = point_world(guides, pts[0])
    return world, ok

# The joint farthest from the root-tip line, its offset from the line and the chain length.
# ok is False for a straight chain; index is then the middle joint (the root for two joints).
def bend_joint(positions: Vector3Array) -> tuple[Int[index], Vector3[side], Float[length], Bool[ok]]:
    n = len(positions)
    root_p = positions[0]
    axis = positions[n - 1] - root_p
    axis_len = Length(axis)
    length = 0.0
    best_d = 0.0
    side = Vector3(0.0, 0.0, 0.0)
    index = 0
    middle = 0
    for k in range(n):
        p = positions[k]
        if k > 0:
            length = length + Length(p - positions[k - 1])
        if 2 * k <= n - 1:
            middle = k
        off = p - root_p
        along = 0.0
        if axis_len > 0.0:
            along = DotProduct(off, axis) / (axis_len * axis_len)
        k_side = off - axis * along
        d = Length(k_side)
        if d > best_d:
            best_d = d
            side = k_side
            index = k
    ok: Bool = best_d > 0.0001 * length
    if not ok:
        index = middle
    return index, side, length, ok

# A pole on the side the chain bends to, half the chain length out from the joint farthest from
# the root-tip line, with world axes. ok is False for a straight chain.
def default_pole(positions: Vector3Array) -> tuple[Matrix4[pole], Bool[ok]]:
    index, side, length, ok = bend_joint(positions)
    pole = apex.transform.Build()
    if ok:
        dirn, _ = Normalize(side)
        pole = apex.transform.Translate(pole, positions[index] + dirn * (0.5 * length))
    return pole, ok

# Matrices at ports from one cook of the graph with its default parms
def measure(graph: ApexGraphHandle, ports: ApexPortIDArray) -> tuple[ApexGraphHandle[graph], Matrix4Array[values], Bool[ok]]:
    values = Matrix4Array()
    ok: Bool = True
    if len(ports) > 0:
        output_node = graph.FindNode('output')
        names: StringArray = []
        outs: ApexPortIDArray = []
        for k, port in enumerate(ports):
            name = f'__bruhelper_measure_{k}'
            names.append(name)
            outs.append(graph.PromoteOutput(port, name, output_node))
        parms: Dict = {}
        measured = graph.Invoke(names, '', parms)
        for out in outs:
            graph.DisconnectPort(out, True)
        ident = apex.transform.Build()
        for name in names:
            value, found = apex.dict.Get(measured, name, ident)
            ok = ok and found
            values.append(value)
    return graph, values, ok

def set_parent(graph: ApexGraphHandle, child: ApexNodeID, parent: ApexNodeID) -> ApexGraphHandle[graph]:
    if graph.IsValidID(parent):
        xform_out = graph.FindNodeOutput(parent, 'xform')
        child_parent = graph.FindNodeInput(child, 'parent')
        xform_out.connect(child_parent)
        local_out = graph.FindNodeOutput(parent, 'localxform')
        if graph.IsValidID(local_out):
            child_local = graph.FindNodeInput(child, 'parentlocal')
            local_out.connect(child_local)
    return graph

# A joint's local input that makes its localxform the IK's transform relative to ik_parent.
# The joint's own t/r/s stay free and add on top.
def ik_local(ik: Matrix4, ik_parent: Matrix4, restlocal: Matrix4) -> Matrix4[local]:
    local = ik * Invert(ik_parent) * Invert(restlocal)
    return local

# As ik_local, blended in local space toward the FK copy's transform relative to its FK parent:
# 0 IK, 1 FK. Worlds, not localxform: a layer above the copy (a control's _drv) holds its rest.
def ikfk_local(ik: Matrix4, ik_parent: Matrix4, fk: Matrix4, fk_parent: Matrix4, blend: Float, restlocal: Matrix4) -> Matrix4[local]:
    ik_rel = ik * Invert(ik_parent)
    fk_rel = fk * Invert(fk_parent)
    mixed = apex.transform.Blend(a=ik_rel, b=fk_rel, blend=blend, accurate=True)
    local = mixed * Invert(restlocal)
    return local

# A joint of the solver's start chain: the FK pose carried by the IK root
def fk_start(fk: Matrix4, fk_root: Matrix4, root: Matrix4) -> Matrix4[chain]:
    chain = fk * Invert(fk_root) * root
    return chain

def position(m: Matrix4) -> Vector3[p]:
    p, _, _, _ = apex.transform.Explode(m)
    return p

# Unit axes around the line from root_p to goal_p: x along it, y toward ref_p. ok is False when
# ref_p lies on the line.
def twist_axes(root_p: Vector3, goal_p: Vector3, ref_p: Vector3) -> tuple[Vector3[x], Vector3[y], Vector3[z], Bool[ok]]:
    x, _ = Normalize(goal_p - root_p)
    off = ref_p - root_p
    side = off - x * DotProduct(off, x)
    ok: Bool = Length(side) > 0.0001 * Length(off)
    y, _ = Normalize(side)
    z = CrossProduct(x, y)
    return x, y, z, ok

# The pole snap target. MultiBoneIK twists the chain so that joint 1 (the root's child) faces
# the pole, so the pole keeps its rest place in the twist axes of root, goal and joint 1, in
# units of the first bone. Carried by bend when joint 1 lies on the root-goal line.
def pole_snap_xform(root: Matrix4, goal: Matrix4, joint1: Matrix4, bend: Matrix4, pole_in_bend: Matrix4, use_axes: Bool, pole_x: Float, pole_y: Float, pole_z: Float) -> Matrix4[pole]:
    pole = pole_in_bend * bend
    root_p = position(root)
    joint1_p = position(joint1)
    x, y, z, ok = twist_axes(root_p, position(goal), joint1_p)
    if use_axes and ok:
        p = root_p + (x * pole_x + y * pole_y + z * pole_z) * Length(joint1_p - root_p)
        pole = apex.transform.Translate(Convert_Matrix3_Matrix4(Convert_Matrix4_Matrix3(pole)), p)
    return pole

# IK on one chain: the joints of skel_geo tagged joints_tag, ordered by the hierarchy (root to
# tip). The joints must already be TransformObjects named as in skel_geo, with free local and
# xform inputs. Nodes made (prefix is ik_name, else joints_tag):
#   <prefix>_ik_root, _ik_goal, _ik_pole: TransformObjects driving the solver (root driver, goal,
#       twist). The root has the root joint's parent and rest; the goal rests at goal_guide (a point
#       of guides_geo), else at the tip joint; the pole at pole_guide, else on the side the chain
#       bends to. goal_parent and pole_parent name nodes to parent them to (the pole may name the
#       goal); the rest offset to the parent is kept. They must not follow the chain.
#   <prefix>_ik: rig::MultiBoneIK, subports named after the joints. Its start chain is carried by
#       the root, so a scaled parent scales the chain. ik_parms sets its inputs
#       (usegoalrot and usetwist are on by default).
#   <joint>_ik_in, <joint>_ik_offset: the chain the solver starts from, carried by the root (the
#       rest chain, or with ikfk_switch the FK pose); the solver's output times the offset that
#       makes it the joint's rest world at rest.
#   <joint>_ik_local (or _ikfk_local): subnet feeding the joint's local input, so its own
#       t/r/s still add on top.
# With ikfk_switch also <joint>_fk (FK TransformObjects with the joints' rests) and
# <prefix>_ikfk (Value<Float>, 0 IK, 1 FK), blended per joint in local space, and snap targets:
# where each control goes so a switch doesn't move the chain.
#   <joint>_fk_snap: the IK pose, for <joint>_fk.
#   <prefix>_ik_root_snap, _ik_goal_snap: the FK root, and the goal rest carried by the FK tip.
#   <prefix>_ik_pole_snap: the pole placed by <prefix>_ik_pole_snap_in (see pole_snap_xform).
#   The solver's twistoffset cancels the pole's rest twist, so the offsets hold no twist.
# <prefix>_ikfk's property snap_mapping holds {control: target} as mapping_a (IK to FK) and
# mapping_b (FK to IK), for bructrl.create_switch_control. FK to IK keeps the FK pose unless
# ik_parms sets twistoffset.
# With goal_space_switch (needs goal_parent) the goal's parent is <prefix>_ik_goal_space
# (rig::ParentBlend), blended by <prefix>_ik_goal_lock (Value<Float>): 0 follows goal_parent,
# 1 goal_lock_parent (world if empty). The lock's snap_mapping maps the goal to
# <prefix>_ik_goal_space_snap (the goal's world) both ways, so a click keeps the goal in place.
# Every node made gets user_tag; the nodes controls plug into (root, goal, pole, fk copies,
# switches, snap targets) and the goal's space also get controls_user_tag, so
# '%tag(user) ^%tag(controls)' can be packed into a subnet. No controls are added.
@subgraph
@namespace('bruhelper')
def create_ik(
        graph: ApexGraphHandle,
        guides_geo: Geometry,
        skel_geo: Geometry,
        joints_tag: String = '',
        ik_name: String = '',
        goal_guide: String = '',
        pole_guide: String = '',
        goal_parent: String = '',
        pole_parent: String = '',
        goal_space_switch: Bool = False,
        goal_lock_parent: String = '',
        ikfk_switch: Bool = False,
        ik_parms: Dict = {},
        user_tag: String = '',
        controls_user_tag: String = '') -> ApexGraphHandle:
    prefix = ik_name
    if prefix == '':
        prefix = joints_tag
    ik_node_name = f'{prefix}_ik'
    root_name = f'{prefix}_ik_root'
    goal_name = f'{prefix}_ik_goal'
    pole_name = f'{prefix}_ik_pole'
    switch_name = f'{prefix}_ikfk'
    root_snap_name = f'{root_name}_snap'
    goal_snap_name = f'{goal_name}_snap'
    pole_snap_name = f'{pole_name}_snap'
    pole_snap_in_name = f'{pole_snap_name}_in'
    space_name = f'{goal_name}_space'
    lock_name = f'{goal_name}_lock'
    space_snap_name = f'{space_name}_snap'
    ident = apex.transform.Build()

    chain, chain_ok = tagged_chain(skel_geo, joints_tag)
    n = len(chain)
    count_ok = n >= 2
    graph = Log(graph, severity=2 if chain_ok and not count_ok else -1, formatstring=f'create_ik: "{joints_tag}" tags {n} joint; a chain needs at least 2')
    ok = chain_ok and count_ok

    names: StringArray = []
    rests = Matrix4Array()
    positions = Vector3Array()
    joints: ApexNodeIDArray = []
    taken: StringArray = []
    missing: StringArray = []
    wired: StringArray = []
    local_suffix = '_ikfk_local' if ikfk_switch else '_ik_local'
    suffixes: StringArray = ['_ik_in', '_ik_offset']
    suffixes.append(local_suffix)
    if ok:
        for pt in chain:
            name: String = skel_geo.PointAttribValue(pt, 'name')
            pos: Vector3 = skel_geo.PointAttribValue(pt, 'P')
            names.append(name)
            rests.append(point_world(skel_geo, pt))
            positions.append(pos)
            joint = graph.FindNode(name)
            _, callback, _, _, _, _, _, _ = graph.NodeData(joint)
            is_xform = graph.IsValidID(joint) and callback == 'TransformObject'
            local_busy = len(graph.GetConnectedPorts(graph.FindNodeInput(joint, 'local'))) > 0
            xform_busy = len(graph.GetConnectedPorts(graph.FindNodeInput(joint, 'xform'))) > 0
            busy = is_xform and (local_busy or xform_busy)
            if not is_xform:
                missing.append(name)
            if busy:
                wired.append(name)
            joints.append(joint)
            for suffix in suffixes:
                if graph.IsValidID(graph.FindNode(f'{name}{suffix}')):
                    taken.append(f'{name}{suffix}')
            if ikfk_switch and graph.IsValidID(graph.FindNode(f'{name}_fk')):
                taken.append(f'{name}_fk')
            if ikfk_switch and graph.IsValidID(graph.FindNode(f'{name}_fk_snap')):
                taken.append(f'{name}_fk_snap')

    graph = Log(graph, severity=2 if len(missing) > 0 else -1, formatstring=f'create_ik: no TransformObjects {missing} in the graph')
    graph = Log(graph, severity=2 if len(wired) > 0 else -1, formatstring=f'create_ik: joints {wired} already have their local or xform input wired')
    ok = ok and len(missing) == 0 and len(wired) == 0

    own_names: StringArray = [ik_node_name, root_name, goal_name, pole_name]
    for own in own_names:
        if graph.IsValidID(graph.FindNode(own)):
            taken.append(own)
    switch_names: StringArray = [switch_name, root_snap_name, goal_snap_name, pole_snap_name, pole_snap_in_name]
    for own in switch_names:
        if ikfk_switch and graph.IsValidID(graph.FindNode(own)):
            taken.append(own)
    space_names: StringArray = [space_name, lock_name, space_snap_name]
    for own in space_names:
        if goal_space_switch and graph.IsValidID(graph.FindNode(own)):
            taken.append(own)
    graph = Log(graph, severity=2 if len(taken) > 0 else -1, formatstring=f'create_ik: nodes {taken} exist; nothing done')
    ok = ok and len(taken) == 0

    # the root joint's parent in the skeleton is the root's and the fk copies' parent
    root_parent = ApexNodeID()
    parent_rest = ident
    has_root_parent: Bool = False
    parent_name = ''
    parent_ok: Bool = True
    if ok:
        parent_pt = skel_geo.GetParent(chain[0])
        has_root_parent = parent_pt >= 0
        if has_root_parent:
            parent_name = skel_geo.PointAttribValue(parent_pt, 'name')
            parent_rest = point_world(skel_geo, parent_pt)
            root_parent = graph.FindNode(parent_name)
            parent_ok = graph.IsValidID(graph.FindNodeOutput(root_parent, 'xform'))
    graph = Log(graph, severity=-1 if parent_ok else 2, formatstring=f'create_ik: "{parent_name}", the parent of the root joint, has no node with an xform output in the graph')
    ok = ok and parent_ok

    goal_rest = ident
    pole_rest = ident
    goal_ok: Bool = True
    pole_ok: Bool = True
    if ok:
        goal_rest, goal_ok = guide_world(guides_geo, goal_guide, rests[n - 1])
        if pole_guide == '':
            pole_rest, pole_ok = default_pole(positions)
        if pole_guide != '':
            pole_rest, pole_ok = guide_world(guides_geo, pole_guide, ident)
    graph = Log(graph, severity=-1 if goal_ok else 2, formatstring=f'create_ik: guides_geo has no single point named "{goal_guide}"')
    graph = Log(graph, severity=2 if not pole_ok and pole_guide == '' else -1, formatstring=f'create_ik: the chain "{joints_tag}" is straight at rest; give a pole_guide')
    graph = Log(graph, severity=2 if not pole_ok and pole_guide != '' else -1, formatstring=f'create_ik: guides_geo has no single point named "{pole_guide}"')
    ok = ok and goal_ok and pole_ok

    # a parent the chain moves would make a cycle
    goal_parent_node = ApexNodeID()
    pole_parent_node = ApexNodeID()
    pole_to_goal = pole_parent != '' and pole_parent == goal_name
    goal_parent_ok: Bool = True
    pole_parent_ok: Bool = True
    if ok and goal_parent != '':
        goal_parent_node, goal_found = find_one(graph, goal_parent)
        goal_parent_name, _, _, _, _, _, _, _ = graph.NodeData(goal_parent_node)
        goal_parent_ok = goal_found and graph.IsValidID(graph.FindNodeOutput(goal_parent_node, 'xform')) and apex.array.Find(names, goal_parent_name) < 0
    if ok and pole_parent != '' and not pole_to_goal:
        pole_parent_node, pole_found = find_one(graph, pole_parent)
        pole_parent_name, _, _, _, _, _, _, _ = graph.NodeData(pole_parent_node)
        pole_parent_ok = pole_found and graph.IsValidID(graph.FindNodeOutput(pole_parent_node, 'xform')) and apex.array.Find(names, pole_parent_name) < 0
    graph = Log(graph, severity=-1 if goal_parent_ok else 2, formatstring=f'create_ik: goal_parent "{goal_parent}" must match one top-level node with an xform output, not a joint of the chain')
    graph = Log(graph, severity=-1 if pole_parent_ok else 2, formatstring=f'create_ik: pole_parent "{pole_parent}" must match one top-level node with an xform output (or be "{goal_name}"), not a joint of the chain')
    ok = ok and goal_parent_ok and pole_parent_ok

    lock_parent_node = ApexNodeID()
    lock_parent_ok: Bool = True
    if ok and goal_space_switch and goal_lock_parent != '':
        lock_parent_node, lock_found = find_one(graph, goal_lock_parent)
        lock_parent_name, _, _, _, _, _, _, _ = graph.NodeData(lock_parent_node)
        lock_parent_ok = lock_found and graph.IsValidID(graph.FindNodeOutput(lock_parent_node, 'xform')) and apex.array.Find(names, lock_parent_name) < 0
    space_ok = not goal_space_switch or goal_parent != ''
    lock_used = goal_space_switch or goal_lock_parent == ''
    graph = Log(graph, severity=-1 if space_ok else 2, formatstring='create_ik: goal_space_switch needs a goal_parent')
    graph = Log(graph, severity=-1 if lock_used else 2, formatstring='create_ik: goal_lock_parent needs goal_space_switch')
    graph = Log(graph, severity=-1 if lock_parent_ok else 2, formatstring=f'create_ik: goal_lock_parent "{goal_lock_parent}" must match one top-level node with an xform output, not a joint of the chain')
    ok = ok and space_ok and lock_used and lock_parent_ok

    ik_ports: StringArray = ['stretch', 'squash', 'blend', 'dampen', 'trackingthreshold', 'twistoffset', 'usetwist', 'resiststraight', 'keeproot', 'keepscales', 'usegoalrot', 'solver', 'properties', 'usetwistrest', 'twistrest', 'twistmax']
    unknown: StringArray = []
    for key in apex.dict.Keys(ik_parms):
        if apex.array.Find(ik_ports, key) < 0:
            unknown.append(key)
    graph = Log(graph, severity=2 if len(unknown) > 0 else -1, formatstring=f'create_ik: ik_parms {unknown} are not rig::MultiBoneIK inputs')
    ok = ok and len(unknown) == 0

    # parents' rest worlds, measured before anything is added
    parent_ports: ApexPortIDArray = []
    if ok and graph.IsValidID(goal_parent_node):
        parent_ports.append(graph.FindNodeOutput(goal_parent_node, 'xform'))
    if ok and graph.IsValidID(pole_parent_node):
        parent_ports.append(graph.FindNodeOutput(pole_parent_node, 'xform'))
    if ok and graph.IsValidID(lock_parent_node):
        parent_ports.append(graph.FindNodeOutput(lock_parent_node, 'xform'))
    probe_ok: Bool = True
    probed = Matrix4Array()
    if ok:
        graph, probed, probe_ok = measure(graph, parent_ports)
    graph = Log(graph, severity=-1 if probe_ok else 2, formatstring='create_ik: could not cook the goal, pole or lock parent at rest')
    ok = ok and probe_ok

    if ok:
        tags: StringArray = []
        if user_tag != '':
            tags.append(user_tag)
        ctrl_tags = tags
        if controls_user_tag != '':
            ctrl_tags.append(controls_user_tag)

        root = graph.AddNode(root_name, 'TransformObject')
        root_rest = rests[0]
        if has_root_parent:
            root_rest = rests[0] * Invert(parent_rest)
        graph.UpdateNodeParms(root, {'restlocal': root_rest}, False)
        graph = set_parent(graph, root, root_parent)
        graph.UpdateNodeTags(root, ctrl_tags, False)

        probe_index = 0
        goal_parent_rest = ident
        if graph.IsValidID(goal_parent_node):
            goal_parent_rest = probed[probe_index]
            probe_index = probe_index + 1
        pole_parent_rest = ident
        if graph.IsValidID(pole_parent_node):
            pole_parent_rest = probed[probe_index]
            probe_index = probe_index + 1
        lock_parent_rest = ident
        if graph.IsValidID(lock_parent_node):
            lock_parent_rest = probed[probe_index]

        goal = graph.AddNode(goal_name, 'TransformObject')
        graph.UpdateNodeParms(goal, {'restlocal': goal_rest * Invert(goal_parent_rest)}, False)
        if not goal_space_switch:
            graph = set_parent(graph, goal, goal_parent_node)
        graph.UpdateNodeTags(goal, ctrl_tags, False)

        if goal_space_switch:
            space = graph.AddNode(space_name, 'rig::ParentBlend')
            graph.UpdateNodeParms(space, {'components': 7, 'parent_bind': goal_parent_rest, 'newparent_bind': lock_parent_rest}, False)
            graph.UpdateNodeTags(space, ctrl_tags, False)
            follow_xform = graph.FindNodeOutput(goal_parent_node, 'xform')
            follow_xform.connect(space.parent_in)
            if graph.IsValidID(lock_parent_node):
                lock_xform = graph.FindNodeOutput(lock_parent_node, 'xform')
                lock_xform.connect(space.newparent_in)
            space.parent_out.connect(goal.parent_in)

            lock = graph.AddNode(lock_name, 'Value<Float>')
            graph.UpdateNodeParms(lock, {'parm': 0.0}, False)
            graph.UpdateNodeTags(lock, ctrl_tags, False)
            lock.value_out.connect(space.blend_in)

            space_snap = graph.AddNode(space_snap_name, 'TransformObject')
            graph.UpdateNodeTags(space_snap, ctrl_tags, False)
            goal.xform_out.connect(space_snap.xform_in)
            goal_mapping: Dict = {}
            goal_mapping = apex.dict.Set(goal_mapping, goal_name, space_snap_name)
            space_mapping: Dict = {'mapping_a': goal_mapping, 'mapping_b': goal_mapping}
            graph.UpdateNodeProperties(lock, {'snap_mapping': space_mapping}, False)

        pole = graph.AddNode(pole_name, 'TransformObject')
        pole_local = pole_rest
        if pole_to_goal:
            pole_local = pole_rest * Invert(goal_rest)
            graph = set_parent(graph, pole, goal)
        if graph.IsValidID(pole_parent_node):
            pole_local = pole_rest * Invert(pole_parent_rest)
            graph = set_parent(graph, pole, pole_parent_node)
        graph.UpdateNodeParms(pole, {'restlocal': pole_local}, False)
        graph.UpdateNodeTags(pole, ctrl_tags, False)

        ik = graph.AddNode(ik_node_name, 'rig::MultiBoneIK')
        graph.UpdateNodeParms(ik, {'usetwist': True, 'usegoalrot': True}, False)
        graph.UpdateNodeParms(ik, ik_parms, False)
        graph.UpdateNodeTags(ik, tags, False)
        root.xform_out.connect(ik.rootdriver_in)
        goal.xform_out.connect(ik.goal_in)
        pole.xform_out.connect(ik.twist_in)
        ik_in = graph.FindNodeInput(ik, 'in')
        ik_out = graph.FindNodeOutput(ik, 'out')

        # the rest pole in the twist axes, in units of the first bone
        root_p = positions[0]
        tx, ty, tz, axes_ok = twist_axes(root_p, position(goal_rest), positions[1])
        pole_off = position(pole_rest) - root_p
        first = Length(positions[1] - root_p)
        pole_x = 0.0
        pole_y = 0.0
        pole_z = 0.0
        if axes_ok:
            pole_x = DotProduct(pole_off, tx) / first
            pole_y = DotProduct(pole_off, ty) / first
            pole_z = DotProduct(pole_off, tz) / first
        use_twist, _ = apex.dict.Get(ik_parms, 'usetwist', True)
        user_twist, _ = apex.dict.Get(ik_parms, 'twistoffset', 0.0)
        if ikfk_switch and axes_ok and use_twist:
            rest_twist = Atan2(pole_z, pole_y) * 57.29577951308232
            graph.UpdateNodeParms(ik, {'twistoffset': user_twist - rest_twist}, False)

        rest_locals = Matrix4Array()
        for k in range(n):
            rest_local = rests[k]
            if k == 0 and has_root_parent:
                rest_local = rests[0] * Invert(parent_rest)
            if k > 0:
                rest_local = rests[k] * Invert(rests[k - 1])
            rest_locals.append(rest_local)

        fks: ApexNodeIDArray = []
        if ikfk_switch:
            fk_prev = root_parent
            for k in range(n):
                _, _, _, _, jparms, _, _, _ = graph.NodeData(joints[k])
                rord, _ = apex.dict.Get(jparms, 'rord', 0)
                xord, _ = apex.dict.Get(jparms, 'xord', 0)
                inherit, _ = apex.dict.Get(jparms, 'scaleinheritance', 0)
                fk = graph.AddNode(f'{names[k]}_fk', 'TransformObject')
                graph.UpdateNodeParms(fk, {'restlocal': rest_locals[k], 'rord': rord, 'xord': xord, 'scaleinheritance': inherit}, False)
                graph.UpdateNodeTags(fk, ctrl_tags, False)
                graph = set_parent(graph, fk, fk_prev)
                fk_prev = fk
                fks.append(fk)

        # the start chain carried by the root; the solver's output, offset to the joints' rests
        offsets: ApexNodeIDArray = []
        out_ports: ApexPortIDArray = []
        for k in range(n):
            name = names[k]
            in_sub = graph.GetSubPort(ik_in, name)
            if k == 0:
                root.xform_out.connect(in_sub)
            if k > 0 and ikfk_switch:
                start = graph.AddSubnet(fk_start, f'{name}_ik_in')
                graph.UpdateNodeTags(start, tags, False)
                fk_xform = graph.FindNodeOutput(fks[k], 'xform')
                start_fk = graph.FindNodeInput(start, 'fk')
                fk_xform.connect(start_fk)
                fk_root_xform = graph.FindNodeOutput(fks[0], 'xform')
                start_fk_root = graph.FindNodeInput(start, 'fk_root')
                fk_root_xform.connect(start_fk_root)
                start_root = graph.FindNodeInput(start, 'root')
                root.xform_out.connect(start_root)
                start_chain = graph.FindNodeOutput(start, 'chain')
                start_chain.connect(in_sub)
            if k > 0 and not ikfk_switch:
                carry = graph.AddNode(f'{name}_ik_in', 'Multiply<Matrix4>')
                graph.UpdateNodeParms(carry, {'a': rests[k] * Invert(rests[0])}, False)
                graph.UpdateNodeTags(carry, tags, False)
                root_sub = graph.GetSubPort(graph.FindNodeInput(carry, 'b'), 'root')
                root.xform_out.connect(root_sub)
                carry.result_out.connect(in_sub)
            out_sub = graph.GetSubPort(ik_out, name)
            offset = graph.AddNode(f'{name}_ik_offset', 'Multiply<Matrix4>')
            graph.UpdateNodeTags(offset, tags, False)
            ik_sub = graph.GetSubPort(graph.FindNodeInput(offset, 'b'), 'ik')
            out_sub.connect(ik_sub)
            offsets.append(offset)
            out_ports.append(out_sub)

        graph, ik_rest, ik_ok = measure(graph, out_ports)
        graph = Log(graph, severity=-1 if ik_ok else 1, formatstring=f'create_ik: could not cook {ik_node_name} at rest; its offsets are identity')
        for k in range(n):
            offset_m = ident
            if ik_ok:
                offset_m = rests[k] * Invert(ik_rest[k])
            graph.UpdateNodeParms(offsets[k], {'a': offset_m}, False)

        switch = ApexNodeID()
        if ikfk_switch:
            switch = graph.AddNode(switch_name, 'Value<Float>')
            graph.UpdateNodeParms(switch, {'parm': 0.0}, False)
            graph.UpdateNodeTags(switch, ctrl_tags, False)

        for k in range(n):
            name = names[k]
            sub = ApexNodeID()
            if ikfk_switch:
                sub = graph.AddSubnet(ikfk_local, f'{name}{local_suffix}')
                graph.UpdateNodeParms(sub, {'restlocal': rest_locals[k], 'ik_parent': ident, 'fk': ident, 'fk_parent': ident, 'blend': 0.0}, False)
            if not ikfk_switch:
                sub = graph.AddSubnet(ik_local, f'{name}{local_suffix}')
                graph.UpdateNodeParms(sub, {'restlocal': rest_locals[k], 'ik_parent': ident}, False)
            graph.UpdateNodeTags(sub, tags, False)
            offset = offsets[k]
            sub_ik = graph.FindNodeInput(sub, 'ik')
            offset.result_out.connect(sub_ik)
            sub_parent = graph.FindNodeInput(sub, 'ik_parent')
            if k == 0 and has_root_parent:
                parent_xform = graph.FindNodeOutput(root_parent, 'xform')
                parent_xform.connect(sub_parent)
            if k > 0:
                prev_offset = offsets[k - 1]
                prev_offset.result_out.connect(sub_parent)
            joint = joints[k]
            joint_local = graph.FindNodeInput(joint, 'local')
            sub_local = graph.FindNodeOutput(sub, 'local')
            sub_local.connect(joint_local)

            if ikfk_switch:
                fk_parent = root_parent
                if k > 0:
                    fk_parent = fks[k - 1]
                if graph.IsValidID(fk_parent):
                    fk_parent_world = graph.FindNodeOutput(fk_parent, 'xform')
                    sub_fk_parent = graph.FindNodeInput(sub, 'fk_parent')
                    fk_parent_world.connect(sub_fk_parent)
                fk_world = graph.FindNodeOutput(fks[k], 'xform')
                sub_fk = graph.FindNodeInput(sub, 'fk')
                fk_world.connect(sub_fk)
                switch_value = graph.FindNodeOutput(switch, 'value')
                sub_blend = graph.FindNodeInput(sub, 'blend')
                switch_value.connect(sub_blend)

        # snap targets: held by the IK pose for the fk copies, carried by the fk copies for the
        # root, goal and pole
        if ikfk_switch:
            bend, _, _, _ = bend_joint(positions)
            mapping_a: Dict = {}
            for k in range(n):
                name = names[k]
                fk_snap = graph.AddNode(f'{name}_fk_snap', 'TransformObject')
                graph.UpdateNodeTags(fk_snap, ctrl_tags, False)
                ik_world = graph.FindNodeOutput(offsets[k], 'result')
                fk_snap_xform = graph.FindNodeInput(fk_snap, 'xform')
                ik_world.connect(fk_snap_xform)
                mapping_a = apex.dict.Set(mapping_a, f'{name}_fk', f'{name}_fk_snap')

            root_snap = graph.AddNode(root_snap_name, 'TransformObject')
            graph.UpdateNodeTags(root_snap, ctrl_tags, False)
            fk_root_world = graph.FindNodeOutput(fks[0], 'xform')
            root_snap_xform = graph.FindNodeInput(root_snap, 'xform')
            fk_root_world.connect(root_snap_xform)

            goal_snap = graph.AddNode(goal_snap_name, 'TransformObject')
            graph.UpdateNodeParms(goal_snap, {'restlocal': goal_rest * Invert(rests[n - 1])}, False)
            graph.UpdateNodeTags(goal_snap, ctrl_tags, False)
            graph = set_parent(graph, goal_snap, fks[n - 1])

            pole_in = graph.AddSubnet(pole_snap_xform, pole_snap_in_name)
            graph.UpdateNodeParms(pole_in, {'pole_in_bend': pole_rest * Invert(rests[bend]), 'use_axes': axes_ok, 'pole_x': pole_x, 'pole_y': pole_y, 'pole_z': pole_z}, False)
            graph.UpdateNodeTags(pole_in, tags, False)
            pole_in_root = graph.FindNodeInput(pole_in, 'root')
            fk_root_world.connect(pole_in_root)
            goal_snap_world = graph.FindNodeOutput(goal_snap, 'xform')
            pole_in_goal = graph.FindNodeInput(pole_in, 'goal')
            goal_snap_world.connect(pole_in_goal)
            joint1_world = graph.FindNodeOutput(fks[1], 'xform')
            pole_in_joint1 = graph.FindNodeInput(pole_in, 'joint1')
            joint1_world.connect(pole_in_joint1)
            bend_world = graph.FindNodeOutput(fks[bend], 'xform')
            bend_in = graph.FindNodeInput(pole_in, 'bend')
            bend_world.connect(bend_in)

            pole_snap = graph.AddNode(pole_snap_name, 'TransformObject')
            graph.UpdateNodeTags(pole_snap, ctrl_tags, False)
            pole_in_out = graph.FindNodeOutput(pole_in, 'pole')
            pole_snap_xform_in = graph.FindNodeInput(pole_snap, 'xform')
            pole_in_out.connect(pole_snap_xform_in)

            mapping_b: Dict = {}
            mapping_b = apex.dict.Set(mapping_b, root_name, root_snap_name)
            mapping_b = apex.dict.Set(mapping_b, goal_name, goal_snap_name)
            mapping_b = apex.dict.Set(mapping_b, pole_name, pole_snap_name)
            snap_mapping: Dict = {'mapping_a': mapping_a, 'mapping_b': mapping_b}
            graph.UpdateNodeProperties(switch, {'snap_mapping': snap_mapping}, False)
    return graph
