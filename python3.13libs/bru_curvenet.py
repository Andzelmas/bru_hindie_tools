"""Curvenet face weights: helpers for Python SOPs."""

import hou
import numpy as np


def _curve_edges(geo):
    """Unique point pairs joined by a curve segment, as two int arrays."""
    edges = set()
    for prim in geo.prims():
        ids = [v.point().number() for v in prim.vertices()]
        pairs = list(zip(ids[:-1], ids[1:]))
        if isinstance(prim, hou.Face) and prim.isClosed() and len(ids) > 2:
            pairs.append((ids[-1], ids[0]))
        for a, b in pairs:
            if a != b:
                edges.add((min(a, b), max(a, b)))
    if not edges:
        return np.zeros(0, int), np.zeros(0, int)
    e = np.array(sorted(edges))
    return e[:, 0], e[:, 1]


def _components(n, a, b):
    """Connected component label per point (smallest point number in it)."""
    lab = np.arange(n)
    while True:
        m = np.minimum(lab[a], lab[b])
        new = lab.copy()
        np.minimum.at(new, a, m)
        np.minimum.at(new, b, m)
        new = new[new]
        if np.array_equal(new, lab):
            return lab
        lab = new


def _cg(amul, rhs, minv, iters, tol):
    """Preconditioned conjugate gradient. Returns the solution and whether it converged."""
    x = np.zeros_like(rhs)
    bn = np.linalg.norm(rhs)
    if bn == 0.0:
        return x, True
    r = rhs.copy()
    z = minv * r
    p = z.copy()
    rz = r @ z
    for _ in range(iters):
        ap = amul(p)
        pap = p @ ap
        if pap <= 0.0:
            break
        alpha = rz / pap
        x += alpha * p
        r -= alpha * ap
        if np.linalg.norm(r) < tol * bn:
            return x, True
        z = minv * r
        rz_new = r @ z
        p = z + (rz_new / rz) * p
        rz = rz_new
    return x, np.linalg.norm(r) < tol * bn


def fill_curve_maps(node, maps=("u", "v", "radial"), tol=1e-10):
    """Fill unset curvenet points of each map smoothly along the curves.

    `maps`: map names, as a sequence or one string separated by spaces or commas.
    Points with `<map>_set` 1 keep their value. The others get a Laplacian
    interpolation along the curve segments (edge weight 1/length).
    """
    if isinstance(maps, str):
        maps = tuple(maps.replace(",", " ").split())
    geo = node.geometry()
    n = len(geo.iterPoints())
    if n == 0:
        return
    pos = np.array(geo.pointFloatAttribValues("P")).reshape(-1, 3)
    a, b = _curve_edges(geo)
    w = 1.0 / np.maximum(np.linalg.norm(pos[a] - pos[b], axis=1), 1e-9)
    deg = np.bincount(a, w, n) + np.bincount(b, w, n)
    labels = _components(n, a, b) if len(a) else np.arange(n)

    def lmul(x):
        y = deg * x
        y -= np.bincount(a, w * x[b], n)
        y -= np.bincount(b, w * x[a], n)
        return y

    warnings = []
    for m in maps:
        if geo.findPointAttrib(m) is None:
            warnings.append(f"no point attribute '{m}'")
            continue
        vals = np.array(geo.pointFloatAttribValues(m))
        if geo.findPointAttrib(m + "_set") is not None:
            known = np.array(geo.pointIntAttribValues(m + "_set")) != 0
        else:
            known = np.zeros(n, bool)
        unknown = ~known
        if not unknown.any():
            continue

        # Unset points in curve pieces with no set point can't be filled.
        has_known = np.zeros(n, bool)
        has_known[labels[known]] = True
        stranded = unknown & ~has_known[labels]
        if stranded.any():
            pts = np.nonzero(stranded)[0]
            warnings.append(f"'{m}': {len(pts)} points in curves with no set value "
                            f"(e.g. point {pts[0]}), left as they were")

        xk = np.where(known, vals, 0.0)
        mask = unknown.astype(float)
        rhs = -mask * lmul(xk)
        minv = np.where(unknown & (deg > 0), 1.0 / np.where(deg > 0, deg, 1.0), 0.0)
        xu, converged = _cg(lambda z: mask * lmul(mask * z), rhs, minv, iters=10 * n, tol=tol)
        if not converged:
            warnings.append(f"'{m}': the fill did not converge")

        fill = unknown & ~stranded
        vals[fill] = xu[fill]
        geo.setPointFloatAttribValues(m, vals.tolist())

    for msg in warnings:
        node.addWarning(msg)


def _prim_points(geo):
    """Point numbers of each primitive, in vertex order."""
    return [[v.point().number() for v in prim.vertices()] for prim in geo.prims()]


def _mesh_edges(prim_pts):
    """Unique point pairs of all polygon edges, as two int arrays."""
    edges = set()
    for ids in prim_pts:
        k = len(ids)
        for i in range(k):
            p, q = ids[i], ids[(i + 1) % k]
            if p != q:
                edges.add((min(p, q), max(p, q)))
    e = np.array(sorted(edges))
    return e[:, 0], e[:, 1]


def _set_point_group(geo, name, mask):
    group = geo.findPointGroup(name) or geo.createPointGroup(name)
    pts = geo.points()
    group.add([pts[i] for i in np.nonzero(mask)[0]])


def _face_and_samples(node, sample_attribs):
    """Writable face geometry (input 0) and the projected samples (input 1)."""
    face = node.geometry()
    if face is None:
        raise hou.NodeError(f"{node.path()} has no writable geometry: "
                            "call this from a Python SOP's code with hou.pwd()")
    inputs = node.inputs()
    if len(inputs) < 2 or inputs[1] is None:
        raise hou.NodeError("connect the projected samples to input 1")
    samples = inputs[1].geometry()
    for name in sample_attribs:
        if samples.findPointAttrib(name) is None:
            raise hou.NodeError(f"samples (input 1) have no point attribute '{name}'")
    return face, samples


def _region_samples(samples, region):
    """Mask of the sample points on prims whose `cn_region` is `region` (all if no attribute)."""
    use = np.ones(len(samples.iterPoints()), bool)
    attrib = samples.findPrimAttrib("cn_region")
    if attrib is None or attrib.dataType() != hou.attribData.String:
        return use
    use[:] = False
    for prim, name in zip(samples.prims(), samples.primStringAttribValues("cn_region")):
        if name == region:
            use[[v.point().number() for v in prim.vertices()]] = True
    if not use.any():
        raise hou.NodeError(f"no sample prims with cn_region '{region}'")
    return use


def region_domain(node, region, map_name="radial", seed_value=0.0, wall_value=1.0,
                  tol=0.001, stop_group=""):
    """Point group `<region>_domain`: the face points inside the region's boundary.

    Input 0: the triangulated face (the same mesh the samples were projected on).
    Input 1: projected samples with `map_name` and `hitprim`. If their prims have a
    string attribute `cn_region`, only the prims of `region` are used.
    Walls are the points of the triangles hit by samples whose map value is
    `wall_value` (the region's boundary). The fill starts from the triangles hit by
    samples at `seed_value` (the region's core curves) and never enters wall points
    or points of `stop_group`.
    """
    face, samples = _face_and_samples(node, (map_name, "hitprim"))
    n = len(face.iterPoints())
    prim_pts = _prim_points(face)
    a, b = _mesh_edges(prim_pts)
    values = np.array(samples.pointFloatAttribValues(map_name))
    hitprim = np.array(samples.pointIntAttribValues("hitprim"))
    use = _region_samples(samples, region)

    def hit_points(sel):
        mask = np.zeros(n, bool)
        for pr in set(hitprim[sel].tolist()):
            if 0 <= pr < len(prim_pts):
                mask[prim_pts[pr]] = True
        return mask

    wall = hit_points(use & (np.abs(values - wall_value) <= tol))
    blocked = wall.copy()
    if stop_group:
        group = face.findPointGroup(stop_group)
        if group is None:
            raise hou.NodeError(f"no point group '{stop_group}' on the geometry")
        for p in group.points():
            blocked[p.number()] = True

    seeds = hit_points(use & (np.abs(values - seed_value) <= tol)) & ~blocked
    if not seeds.any():
        raise hou.NodeError(f"no seed points: no samples with {map_name} = {seed_value} "
                            "outside the walls")
    if not wall.any():
        node.addWarning(f"no boundary samples ({map_name} = {wall_value}): "
                        "the fill has no walls")

    inside = seeds.copy()
    frontier = seeds.copy()
    while frontier.any():
        reach = np.zeros(n, bool)
        reach[b[frontier[a]]] = True
        reach[a[frontier[b]]] = True
        frontier = reach & ~inside & ~blocked
        inside |= frontier

    # The whole wall band is in the domain, so every triangle a boundary sample
    # sits on is fully inside it.
    domain = inside | wall

    _set_point_group(face, f"{region}_domain", domain)
    _set_point_group(face, f"{region}_wall", wall)
    if domain.sum() > 0.5 * n:
        node.addWarning(f"{region}_domain has {domain.sum()} of {n} points: "
                        "the fill may have leaked through a gap in the boundary")


def _cotan_weights(pos, tris):
    """Edge pairs and cotan weights of a triangle mesh (one entry per triangle edge)."""
    rows, cols, vals = [], [], []
    for i, j, k in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
        pi, pj, pk = pos[tris[:, i]], pos[tris[:, j]], pos[tris[:, k]]
        e1, e2 = pj - pi, pk - pi
        area2 = np.linalg.norm(np.cross(e1, e2), axis=1)
        cot = np.einsum("ij,ij->i", e1, e2) / np.maximum(area2, 1e-12)
        rows.append(tris[:, j])
        cols.append(tris[:, k])
        vals.append(0.5 * cot)
    return np.concatenate(rows), np.concatenate(cols), np.concatenate(vals)


def _barycentric(pos, tris, hit, points):
    """Barycentric weights of `points` in triangles `tris[hit]`, shape (n, 3)."""
    a, b, c = pos[tris[hit, 0]], pos[tris[hit, 1]], pos[tris[hit, 2]]
    v0, v1, v2 = b - a, c - a, points - a
    d00 = np.einsum("ij,ij->i", v0, v0)
    d01 = np.einsum("ij,ij->i", v0, v1)
    d11 = np.einsum("ij,ij->i", v1, v1)
    d20 = np.einsum("ij,ij->i", v2, v0)
    d21 = np.einsum("ij,ij->i", v2, v1)
    den = np.where(np.abs(d00 * d11 - d01 * d01) > 1e-20, d00 * d11 - d01 * d01, 1.0)
    wb = (d11 * d20 - d01 * d21) / den
    wc = (d00 * d21 - d01 * d20) / den
    w = np.stack([1.0 - wb - wc, wb, wc], axis=1)
    w = np.clip(w, 0.0, None)
    return w / np.maximum(w.sum(axis=1, keepdims=True), 1e-12)


def solve_region_maps(node, region, maps=("u", "v", "radial"), domain_group=None,
                      outside=None, kappa=100.0, laplacian="cotan", clamp=True, tol=1e-8):
    """Spread the samples' map values over the region's domain on the face.

    `maps`: map names, as a sequence or one string separated by spaces or commas.
    Input 0: the triangulated face with the point group `domain_group`
    (default `<region>_domain`). Input 1: the projected samples (`hitprim`, the maps),
    filtered by `cn_region` when the attribute exists.
    Each map x minimises x'Lx + kappa * |Bx - w|^2: L is the Laplacian of the domain
    triangles, B holds each sample's barycentric weights, w the sample values.
    Writes point attributes `<region>_<map>`. Points outside the domain get
    `outside[map]` (default 1 for `radial`, 0 for the others).
    kappa weighs the samples against smoothness: higher follows the curve values more
    closely. It has no units, so the result doesn't depend on the scene scale as long
    as the samples are spaced relative to the mesh (e.g. mean edge length / 5); denser
    samples pull harder.
    """
    if isinstance(maps, str):
        maps = tuple(maps.replace(",", " ").split())
    face, samples = _face_and_samples(node, ("hitprim",) + tuple(maps))
    n = len(face.iterPoints())
    group_name = domain_group or f"{region}_domain"
    group = face.findPointGroup(group_name)
    if group is None:
        raise hou.NodeError(f"no point group '{group_name}' on the geometry")
    if laplacian not in ("cotan", "uniform"):
        raise hou.NodeError(f"laplacian must be 'cotan' or 'uniform', not '{laplacian}'")
    if not kappa > 0:
        raise hou.NodeError(f"kappa must be above 0, not {kappa}")
    outside_values = {"radial": 1.0}
    outside_values.update(outside or {})

    prim_pts = _prim_points(face)
    if any(len(ids) != 3 for ids in prim_pts):
        raise hou.NodeError("the geometry (input 0) must be triangles only")
    tris_all = np.array(prim_pts, dtype=int).reshape(-1, 3)
    pos_all = np.array(face.pointFloatAttribValues("P")).reshape(-1, 3)

    in_domain = np.zeros(n, bool)
    in_domain[[p.number() for p in group.points()]] = True
    tri_in = in_domain[tris_all].all(axis=1)
    index = np.full(n, -1)
    dom_pts = np.nonzero(in_domain)[0]
    index[dom_pts] = np.arange(len(dom_pts))
    m = len(dom_pts)
    tris = index[tris_all[tri_in]]
    pos = pos_all[dom_pts]
    if len(tris) == 0:
        raise hou.NodeError(f"'{group_name}' contains no whole triangle")

    use = _region_samples(samples, region)
    hitprim = np.array(samples.pointIntAttribValues("hitprim"))
    valid = use & (hitprim >= 0) & (hitprim < len(tris_all))
    valid[valid] &= tri_in[hitprim[valid]]
    if not valid.any():
        raise hou.NodeError(f"no samples of region '{region}' land inside '{group_name}'")
    skipped = int((use & ~valid).sum())
    spos = np.array(samples.pointFloatAttribValues("P")).reshape(-1, 3)[valid]
    shit = hitprim[valid]
    bw = _barycentric(pos_all, tris_all, shit, spos)
    s_idx = np.repeat(np.arange(len(shit)), 3)
    p_idx = index[tris_all[shit]].ravel()
    b_val = bw.ravel()
    ns = len(shit)

    if laplacian == "cotan":
        r, c, w = _cotan_weights(pos, tris)
    else:
        e = np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]])
        e = np.unique(np.sort(e, axis=1), axis=0)
        r, c, w = e[:, 0], e[:, 1], np.ones(len(e))
    k = float(kappa)
    deg = np.bincount(r, w, m) + np.bincount(c, w, m)
    bdiag = np.bincount(p_idx, b_val * b_val, m)

    def amul(x):
        y = deg * x
        y -= np.bincount(r, w * x[c], m)
        y -= np.bincount(c, w * x[r], m)
        bx = np.bincount(s_idx, b_val * x[p_idx], ns)
        y += k * np.bincount(p_idx, b_val * bx[s_idx], m)
        return y

    diag = deg + k * bdiag
    minv = np.where(diag > 0, 1.0 / np.where(diag > 0, diag, 1.0), 0.0)

    # Domain pieces that no sample reaches have no solution.
    tri_edges = np.concatenate([tris[:, [0, 1]], tris[:, [1, 2]]])
    labels = _components(m, tri_edges[:, 0], tri_edges[:, 1])
    reached = np.zeros(m, bool)
    reached[labels[p_idx]] = True
    free = ~reached[labels]

    warnings = []
    if skipped:
        warnings.append(f"{skipped} samples of '{region}' land outside '{group_name}' "
                        "and were skipped")
    if free.any():
        warnings.append(f"{int(free.sum())} domain points are in pieces with no samples: "
                        "they get the outside values")

    for name in maps:
        svals = np.array(samples.pointFloatAttribValues(name))[valid]
        rhs = k * np.bincount(p_idx, b_val * svals[s_idx], m)
        x, converged = _cg(amul, rhs, minv, iters=20 * m, tol=tol)
        if not converged:
            warnings.append(f"'{name}': the solve did not converge")
        if clamp:
            x = np.clip(x, svals.min(), svals.max())
        out_value = float(outside_values.get(name, 0.0))
        x[free] = out_value
        vals = np.full(n, out_value)
        vals[dom_pts] = x
        attrib = f"{region}_{name}"
        if face.findPointAttrib(attrib) is None:
            face.addAttrib(hou.attribType.Point, attrib, 0.0)
        face.setPointFloatAttribValues(attrib, vals.tolist())

    for msg in warnings:
        node.addWarning(msg)


def smooth_region_weights(node, region, iterations=2, strength=0.5, group=None, prune=1e-4):
    """Smooth how the region's weight is split between its joints.

    Works on the node's geometry: `<region>_jnames` / `<region>_jweights`, smoothed
    over the polygon edges. Each iteration moves a point's joint weights `strength`
    of the way to the mean of its neighbours, then scales them back to the point's
    total, so the region's mask and falloff are kept.
    `group`: point group name or pattern of the points to change (default: all);
    the others keep their weights but still count as neighbours.
    Weights under `prune` are dropped.
    """
    geo = node.geometry()
    if geo is None:
        raise hou.NodeError(f"{node.path()} has no writable geometry: "
                            "call this from a Python SOP's code with hou.pwd()")
    names_attr, weights_attr = region + "_jnames", region + "_jweights"
    for name in (names_attr, weights_attr):
        if geo.findPointAttrib(name) is None:
            raise hou.NodeError(f"no point attribute '{name}'")
    if not 0.0 < strength <= 1.0:
        raise hou.NodeError(f"strength must be above 0 and at most 1, not {strength}")
    if int(iterations) <= 0:
        return

    pts = geo.points()
    n = len(pts)
    row_names = [p.attribValue(names_attr) for p in pts]
    row_weights = [p.attribValue(weights_attr) for p in pts]
    joints = sorted({name for row in row_names for name in row})
    if not joints:
        return
    col = {name: j for j, name in enumerate(joints)}
    w = np.zeros((n, len(joints)))
    for i, (names, weights) in enumerate(zip(row_names, row_weights)):
        for name, value in zip(names, weights):
            w[i, col[name]] += value
    total = w.sum(axis=1)

    a, b = _mesh_edges(_prim_points(geo))
    deg = np.bincount(a, minlength=n) + np.bincount(b, minlength=n)
    change = (total > 0) & (deg > 0)
    if group:
        try:
            chosen = geo.globPoints(group)
        except hou.OperationFailed as e:
            raise hou.NodeError(f"bad group '{group}': {e.instanceMessage()}")
        sel = np.zeros(n, bool)
        sel[[p.number() for p in chosen]] = True
        change &= sel
    idx = np.nonzero(change)[0]
    if len(idx) == 0:
        node.addWarning(f"no points with '{region}' weights to smooth")
        return

    for _ in range(int(iterations)):
        nb = np.zeros_like(w)
        np.add.at(nb, a, w[b])
        np.add.at(nb, b, w[a])
        new = (1.0 - strength) * w[idx] + strength * nb[idx] / deg[idx, None]
        s = new.sum(axis=1)
        ok = s > 0
        w[idx[ok]] = new[ok] * (total[idx[ok]] / s[ok])[:, None]

    for i in idx:
        row = w[i]
        keep = np.nonzero(row >= prune)[0]
        if len(keep) == 0:
            keep = np.array([row.argmax()])
        keep = keep[np.argsort(-row[keep])]
        scale = total[i] / row[keep].sum()
        pts[i].setAttribValue(names_attr, tuple(joints[j] for j in keep))
        pts[i].setAttribValue(weights_attr, tuple(float(row[j] * scale) for j in keep))


def _names_list(value):
    if isinstance(value, str):
        return value.replace(",", " ").split()
    return list(value)


def combine_regions(node, regions, fallback, prune=1e-4, max_influences=0):
    """Layer the regions' joint weights and write the unpacked bone capture.

    Input 0: the mesh after Capture Attribute Unpack (`boneCapture_index`,
    `boneCapture_data`, detail `boneCapture_pCaptPath`). Pack it again downstream.
    Input 1 (optional): the mesh carrying the region attributes, matched by point
    number. Without it they are read from input 0.
    `regions`: region names in layer order, as a sequence or one string separated by
    spaces or commas. Each point starts fully on `fallback`; every region then gives
    `<region>_jweights` and keeps (1 - `<region>_mask`) of the weights below it.
    Weights under `prune` are dropped, at most `max_influences` kept (0: all),
    and the rest normalised.
    """
    geo = node.geometry()
    if geo is None:
        raise hou.NodeError(f"{node.path()} has no writable geometry: "
                            "call this from a Python SOP's code with hou.pwd()")
    inputs = node.inputs()
    src = inputs[1].geometry() if len(inputs) > 1 and inputs[1] is not None else geo
    n = len(geo.iterPoints())
    if len(src.iterPoints()) != n:
        raise hou.NodeError(f"input 1 has {len(src.iterPoints())} points, input 0 has {n}")

    for name in ("boneCapture_index", "boneCapture_data"):
        if geo.findPointAttrib(name) is None:
            raise hou.NodeError(f"no point attribute '{name}': unpack the capture first")
    if geo.findGlobalAttrib("boneCapture_pCaptPath") is None:
        raise hou.NodeError("no detail attribute 'boneCapture_pCaptPath'")
    capt = list(geo.attribValue("boneCapture_pCaptPath"))
    index = {name: i for i, name in enumerate(capt)}

    regions = _names_list(regions)
    for region in regions:
        for suffix in ("_mask", "_jnames", "_jweights"):
            if src.findPointAttrib(region + suffix) is None:
                raise hou.NodeError(f"no point attribute '{region}{suffix}'")

    used = {fallback}
    masks, jnames, jweights = [], [], []
    for region in regions:
        masks.append(src.pointFloatAttribValues(region + "_mask"))
        names = [p.attribValue(region + "_jnames") for p in src.points()]
        jnames.append(names)
        jweights.append([p.attribValue(region + "_jweights") for p in src.points()])
        for row in names:
            used.update(row)
    missing = sorted(name for name in used if name not in index)
    if missing:
        raise hou.NodeError("joints missing from boneCapture_pCaptPath: " + ", ".join(missing))

    for pt in geo.points():
        i = pt.number()
        weights = {fallback: 1.0}
        for r in range(len(regions)):
            keep = 1.0 - masks[r][i]
            weights = {name: w * keep for name, w in weights.items()}
            for name, w in zip(jnames[r][i], jweights[r][i]):
                weights[name] = weights.get(name, 0.0) + w
        items = sorted(((w, name) for name, w in weights.items() if w >= prune), reverse=True)
        if max_influences > 0:
            items = items[:max_influences]
        total = sum(w for w, _ in items)
        if total <= 0.0:
            items, total = [(1.0, fallback)], 1.0
        pt.setAttribValue("boneCapture_index", tuple(index[name] for _, name in items))
        pt.setAttribValue("boneCapture_data", tuple(w / total for w, _ in items))
