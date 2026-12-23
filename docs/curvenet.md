# Curvenet tools
[![curvenet overview](https://img.youtube.com/vi/QF-otAUnPIY/hqdefault.jpg)](https://www.youtube.com/watch?v=QF-otAUnPIY)

This is based on the pixar paper: https://research.pixar.com/docs/2026.SiggraphTalks.TSG.pdf

Capture weights for a mesh (a face, say) from a network of curves drawn on it. Two SOPs, in the Tab menu under Bru Tools:

- **Curvenet Region** (`bru::curvenet_region`): the weights of one region (lips, cheek, eyelid…).
- **Curvenet Capture** (`bru::curvenet_capture`): combines the regions into a bone capture, ready for Joint Deform.

The curves carry coordinates (by default `u`, `v` and `radial`). Each region node spreads them smoothly over the mesh inside the region, then splits the weight between the region's joints by those coordinates.

## Setup

1. Draw the curves and set their attributes (see [Curvenet Region inputs](#inputs)). Make the skeleton with `cn_region` and `cn_rows` on the joints.
2. One Curvenet Region per region. Wire the mesh into the first one's Geo input, and each region's output into the next one's Geo input. All regions can share one curve network and one skeleton, told apart by `cn_region`.
3. Wire the last region into Curvenet Capture's Regions input, the mesh into Mesh, the skeleton into Skeleton. List the regions and set a Fallback Joint.

## Curvenet Region

### Inputs

**0 Curvenet**: polylines on or near the mesh.
- A float point attribute per map (`u`, `v`, `radial`), and an Int `<map>_set` = 1 on the points whose value you typed. The other points get filled smoothly along the curves, so you only need to type values at key points (ends, junctions).
- `radial` is required: 0 on the region's core curves, 1 on its boundary. The boundary has to close around the core, or the region leaks over the mesh (the node warns when it covers more than half of it).
- A string prim attribute `cn_region` picks the curves of this region. Without it all curves are used.

**1 Geo**: the mesh to weight, in rest pose. It is triangulated inside; the point numbers stay.

**2 Skeleton**: the joints, in rest pose, on or near the mesh surface.
- `name`, and a string point attribute `cn_region` with the region the joint belongs to.
- `cn_rows`: the rows the joint is in, separated by spaces (`upper lower`). A joint where rows meet (a lip corner) can be in several.
- Each joint is looked up on the mesh at its closest point (Joint Search Group limits where), which gives its position on the maps.

### Output

The mesh with point attributes:
- `<region>_<map>`: the solved maps (outside the region `radial` is 1, the others 0).
- `<region>_mask`: the region's weight, from the Mask ramp.
- `<region>_jnames`, `<region>_jweights`: the joints and their weights, already times the mask.
- Point groups `<region>_domain` (inside the region) and `<region>_wall` (the boundary).

### How the weights are made

1. The maps are filled along the curves, the curves resampled and snapped onto the mesh.
2. The region is flood-filled on the mesh from the core curves (`radial` 0) up to the boundary (`radial` 1).
3. Each map is solved over the region: as smooth as possible while following the curve values (Kappa).
4. Rows split on the Across map, halfway between the rows' centres (Row Soft blends them). In a row, each point is shared by the two joints around it on the Along map.
5. Everything is scaled by the Mask ramp over `radial`.

### Parameters

| Parameter | |
|---|---|
| Region | Name of the region: matches `cn_region` on curves and joints, and prefixes the output attributes |
| Maps | Maps to fill and solve. `radial` is required |
| Along, Across | Map the joints of a row are ordered along; map the rows are split on |
| Kappa | How closely the solve follows the curve values, against smoothness. No units; 40–100 works well |
| Samples per Edge | Curve samples per mean mesh edge length |
| Row Soft | Width of the blend between neighbouring rows, on the Across map |
| Smooth Along | Smoothstep instead of linear between neighbouring joints |
| Mask | Region weight by `radial` (0 core, 1 boundary) |
| Joint Search Group | Primitives the joints are looked up on (empty: all) |
| Weight Smooth: Iterations, Strength, Group | Smooths how the weight is split between joints; each point keeps its total. Best for local fixes with Group |
| Visualize, Show Sum, Joint | Colour the output by one joint's weight, or by the region's total |

## Curvenet Capture

### Inputs

**0 Mesh**: the mesh to capture, in rest pose.

**1 Skeleton**: the capture pose skeleton. It must hold every joint the regions use, and the fallback joint.

**2 Regions** (optional): the output of the last Curvenet Region. Matched to the Mesh by point number, so it must have the same points. This lets you capture the original mesh while the regions worked on their triangulated copy. Without it the region attributes are read from the Mesh input.

### Output

The mesh with `boneCapture`, on the joints of the Skeleton.

### How it combines

Each point starts fully on the Fallback Joint. Then each region, in the order of Regions, keeps (1 − its mask) of the weights so far and adds its own joint weights. So a later region takes its share from the ones before it: list the broad regions first and the detailed ones last (`jaw lips`).

### Parameters

| Parameter | |
|---|---|
| Regions | Region names in layer order, separated by spaces |
| Fallback Joint | Joint holding the weight no region covers (e.g. the head) |
| Prune | Weights under this are dropped |
| Max Influences | Joints kept per point, strongest first (0: all). The rest are normalised |

## Tips

- Make the curve values agree where curves meet. A curve that fans out from a row junction should carry each row's own Across value (e.g. 0.4 / 0.6 rather than 0.5), or one row leaks into the other.
- Creases in the weights usually come from kinks in the typed values or a Mask ramp with hard corners. Use a smooth ramp.
- Smooth Along can make stepping worse on coarse meshes; try Weight Smooth with a small group instead.
- The Geo and Skeleton inputs must be in rest pose: joints are looked up on the geometry as it comes in.
