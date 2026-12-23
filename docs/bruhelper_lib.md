# bruhelper library

APEX Script functions (namespace `bruhelper`) for working with rigs. Library: `apexgraph/bruhelper_lib.bgeo`

Source text in `apexscript/bruhelper_lib.apex` is not used - it is there for git versioning.

You can copy the `.bgeo` alone into the `apexgraph` folder of any Houdini path (e.g. `~/houdini22.0/apexgraph/`) if you don't want anything else from this package. The rigs it makes contain only stock nodes.

Call the functions in an APEX Script SOP, e.g. `graph = bruhelper.create_ik(graph, ...)`. 

If functions need to match names or tags, they match top-level nodes; a subnet counts as one node.

## extract_region
[![extract_region overview](https://img.youtube.com/vi/GPu_r68buQQ/hqdefault.jpg)](https://www.youtube.com/watch?v=GPu_r68buQQ)

Cuts a part out of a rig, so you can cook and debug it alone.

It works best when the nodes you want to keep share a tag, so seeds can be %tag(name).

Best practice is to enter the seeds pattern, see what is left and if something is missing, tweak the pattern.

This is not "exact science" - travelling all connected nodes would cut nothing out, so you have to play around with the node patterns.

```
geo = BindInput(Base__dot__rig = Geometry())
graph = geo.graph.LoadFromGeometry()
parms: Dict = {'hand_r': Vector3(0, 0, 30)}
region, frozen = bruhelper.extract_region(graph, seeds='f1_* f2_* f3_*', allow='f1_* f2_* f3_*', parms=parms)
BindOutput(region)
```

It keeps the seeds and everything upstream of them. The walk stops at every TransformObject that doesn't match `seeds` or `allow`. 

Each wire cut this way now comes from a `Value` node `<node>__<port>` holding what the wire carried when the full rig was cooked once with `parms`, promoted as input `<node>.<port>`. So the region cooks as it does inside the full rig at that pose; bind those inputs to try other values. Nodes fed only by graph inputs (e.g. a `Value<Geometry>` passing `Base.skel`) come along, so geometry inputs stay live.

| Argument | |
|---|---|
| `seeds` | nodes to extract (name or pattern) |
| `allow` | TransformObjects the walk may cross, e.g. the joint copies an IK uses |
| `stop` | other nodes that should stop the walk |
| `parms` | the rig's input values to freeze (geometry inputs too, if the rig reads them) |
| `downstream` | also take what the seeds plug into |

Returns the region graph and `frozen`, the values it was frozen with (also the region's default parms). Unused inputs and outputs are removed.

## create_ik
[![create_ik overview](https://img.youtube.com/vi/VbqlkHZpg2E/hqdefault.jpg)](https://www.youtube.com/watch?v=VbqlkHZpg2E)

IK (`rig::MultiBoneIK`) on one chain of existing joints, optionally with an IK/FK switch and a goal space switch. Adds no controls: add them afterwards ([Rig Animate builders](rig_animate.md#builders) or Scene Animate).

```
rig = BindInput(Base__dot__rig = Geometry())
skel = BindInput(Base__dot__skel = Geometry())
guides = BindInput(Guides__dot__skel = Geometry())
graph = rig.graph.LoadFromGeometry()
graph = bruhelper.create_ik(graph, guides, skel, joints_tag='l_leg_0', ikfk_switch=True, user_tag='l_leg_0_ik', controls_user_tag='l_leg_0_ctrl')
BindOutput(graph)
```

The chain is the joints of `skel_geo` whose `tags` contain `joints_tag`: one unbranched chain, ordered by the hierarchy. Each must be a TransformObject of the same name with free `local` and `xform` inputs.

Run this function per ik chain you want to create.

Nodes made (`<name>` is `ik_name`, else `joints_tag`):
- `<name>_ik_root`, `<name>_ik_goal`, `<name>_ik_pole`: the solver's root, goal and twist. The goal rests at `goal_guide` (else the tip), the pole at `pole_guide` (else on the side the chain bends to).
- `<name>_ik`: the solver. The joints' own t/r/s still add on top.
- With `ikfk_switch`: FK copies `<joint>_fk`, the switch `<name>_ikfk` (`Value<Float>`, 0 IK, 1 FK) and snap targets, so [`bructrl.create_switch_control`](rig_animate.md#create_switch_control) can switch without a jump, both ways, for any number of bones. In IK the solver starts from the FK copies' pose, so its bends spread from the pose the FK controls hold. With `usegoalrot` (on by default) the goal needs a rotate control for the tip to match. A `twistoffset` in `ik_parms` makes FK → IK miss by that twist.
- <**This is Still Work In Progress**> With `goal_space_switch`: `<name>_ik_goal_space` (`rig::ParentBlend`) and `<name>_ik_goal_lock` (`Value<Float>`): 0 follows `goal_parent`, 1 `goal_lock_parent` (or the world).

| Argument | |
|---|---|
| `guides_geo`, `skel_geo` | guide points; the skeleton with the chain |
| `joints_tag` | tag on the chain's joints |
| `ik_name` | prefix of the nodes, default `joints_tag` |
| `goal_guide`, `pole_guide` | names of points in `guides_geo` for the goal's and pole's rest |
| `goal_parent`, `pole_parent` | nodes to parent them to, keeping the rest offset (not a node the chain moves) |
| `goal_space_switch`, `goal_lock_parent` | the goal space switch, see above. Needs `goal_parent` |
| `ikfk_switch` | build FK copies, the switch and snap targets |
| `ik_parms` | solver input values, e.g. `{'stretch': 1.0}` |
| `user_tag` | tag on every node made |
| `controls_user_tag` | tag on the nodes controls plug into (root, goal, pole, FK copies, switches, snap targets) |

Pack the rest away with `graph.PackSubnet(name, graph.FindNodes('%tag(l_leg_0_ik) ^%tag(l_leg_0_ctrl)'))`. A taken name, a wired joint or a straight chain without `pole_guide` leaves the graph untouched, with an error.

## create_control_curve_cvrot

Drives a row of joints with a curve through new control cvs. The joints take their positions from the curve and their rotations from the cvs (blended with the curve's weights), so bending the curve doesn't pinch or twist them, e.g. at mouth corners.

```
graph = bruhelper.create_control_curve_cvrot(graph, guides, skel, cvs_tag='lip_up_cvs', joints_tag='lip_up', user_tag='mouth', cvs_user_tag='mouth_cvs')
```

- The cvs are the points of `guides_geo` tagged `cvs_tag`; the joints are the points of `skel_geo` tagged `joints_tag`. Both are ordered by the Int point attribute `index_attrib` (default `cv_index`).
- Each cv becomes a TransformObject `<cv>_cv` at its guide, parented to the guide's parent if a joint of that name is in `skel_geo` and the graph. The guide's `tags` are copied onto it, so you can target the cvs by tag later.
- A Matrix4 point attribute `cv_frame` on the guides sets the frame the curve gets from each cv (through `<cv>_cvoffset`); without it the cv's own transform is used.
- The curve is a subnet `<prefix>_spline` fed by an array `<prefix>_cvs`. Each joint reads its sample through `<joint>_<prefix>_sample` and `<joint>_<prefix>_splineoffset` into its `xform` input, so it sits exactly at its rest pose at rest. The rig doesn't need this library.
- Running it again updates the nodes and replaces the subnet. Two curves can share cvs; a joint on both curves (a corner) follows the later call.

| Argument | |
|---|---|
| `cvs_tag`, `joints_tag`, `index_attrib` | which points, in which order |
| `spline_name` | prefix of the curve nodes, default `cvs_tag` |
| `splinetype`, `order` | 0 Bezier, 1 NURBS (default); order 4. At least `order` cvs; Bezier needs k × (order − 1) + 1 |
| `stretchtype` | 0 spaces joints evenly by arc length, 1 by parameter |
| `startoffset`, `endoffset` | the part of the curve used, 0..1 |
| `user_tag` | tag on every node made |
| `cvs_user_tag` | extra tag on the cv nodes only |
| `disconnect_joints` | also disconnect the joints' `parent`, `parentlocal`, `t`, `r`, `s` |

Then add controls to the cvs, e.g. `bructrl.create_transform_control(graph, target='%tag(mouth_cvs)', channels='tr')`.
