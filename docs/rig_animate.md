# Rig Animate
[![rig_animate overview](https://img.youtube.com/vi/EM2xFCAf1T4/hqdefault.jpg)](https://www.youtube.com/watch?v=EM2xFCAf1T4)

`bru::rig_animate` (SOP, Tab menu: Bru Tools). Animates an APEX rig with plain Houdini parameters. The node evaluates the graph; its viewer state lets you drag the controls and handles in the viewport.

## Why I made this

I wanted to understand APEX and how it works internally.

Also, I wanted to see if a workflow without the builtin Scene Animate was possible.

Scene Animate is great - it has many features. However I wanted a pipeline using Houdini parameters and with as little abstraction as possible.

Rig animate is not "better", it is different and some people might find this useful.

## Quick overview

- The controls are spare parameters on the node, so keys, expressions, channel references and the Animation Editor work as usual.
- The parameters are offsets added to the incoming parms, so several nodes in a chain are animation layers.
- The control shapes are part of the graph, so you see them without entering the state.
- The state measures what a drag does by nudging the parameter and watching the control move. It doesn't care what sits between the graph input and the outputs: a control can drive a remap, a blend, a non-transform parameter, and limits can live in the graph.

To build controls that follow the conventions below, use the [builders](#builders).

## Quick start

1. Make an APEX graph. Promote the inputs you want to animate (Float, Vector2 or Vector3).
2. Wire the graph into input 2 (Rig) and the geometry it needs into input 3 (Geometry). A packed character folder needs an Unpack Folder before the Rig input; the Geometry input can take the folder.
3. Set **Output Geometry** to the graph output you want to see, e.g. `Base.shp`.
4. Type a name in **Graph Input** (or `*` for all inputs) and press **Add Parameter**. The controls appear in the Controls folder.
5. A control shows in the viewport only if the graph has an output `<name>__xform` that says where it is (see [Graph conventions](#graph-conventions)). The builders make it.
6. Select the node and press Enter in the viewport. Drag sliders and pads directly; click a Vector3 control to get its handle.

## Inputs and outputs

| | Input | Output |
|---|---|---|
| 0 | Mesh of the layer below, passed on when the node is bypassed | The evaluated geometry |
| 1 | Parms: geometry with a `parms` detail dictionary (optional) | Parms with this node's values added |
| 2 | Rig: the graph (not a folder) | Rig, passed through |
| 3 | Geometry: packed prims named after the graph's geometry inputs (`Base.shp`, `Base.skel`) | Geometry, passed through |

The graph gets `incoming value + Blend × parameter`. A key missing from the incoming parms counts as 0. Everything else in the parms passes through untouched.

## Parameters

| Parameter | |
|---|---|
| Blend | Scales what this node adds. Can be keyed |
| Cache Parms, Max Frames | Caches the merged parms per frame, for fast playback with many parameters |
| Output Geometry | Graph output written to output 0 |
| Control Shapes | Graph outputs holding the control shapes, separated by spaces. Only the shapes of the edited layer's controls are drawn |
| Recompute Normals, Cusp Angle | New vertex normals on output 0 and on the mesh drawn while dragging |
| Graph Input, Add Parameter | Make control parameters, see below |
| New Layer, New Layer with Controls, Copy Controls From Below | See [Layers](#layers) |
| Zero Controls | Sets this node's controls to 0. Keyed ones get a key; locked and expression-driven ones keep their value |
| Edit Layer | The layer the drags write to. Empty: this node |
| Drag Mode | Per Control uses each parameter's `drag` tag; Screen for All drags every slider and pad in `screen` mode |
| Shapes While Dragging | All shapes, only the dragged control's, or none |

## Control parameters

A spare parameter is a control when it has the tag `control` = `1`. Add Parameter sets it. The folder doesn't matter, so you can move and group controls freely.

**Graph Input** takes names and patterns, separated by spaces:

| Graph Input | Adds |
|---|---|
| `jaw_ctrl` | that input |
| `*` | every Float, Vector2 and Vector3 input |
| `eye_* ^eye_l_*` | the `eye_` inputs without the `eye_l_` ones |
| `/Face` | inputs whose `folder` setting is `Face` or inside it (`/face/eye*` works too; type a space as `?`) |

The menu lists the folders and the inputs that aren't controls yet.

- Running Add Parameter on an existing control applies the graph's settings again and moves it to its folder, with its keys.
- A hand-made spare parameter with the name and size of a graph input becomes a control when you run Add Parameter on that name. Its value and keys stay.

The settings of a control are parameter tags (Edit Parameter Interface → Tags):

| Tag | Values | |
|---|---|---|
| `control` | `1` | marks a control |
| `drag` | `plane` (default), `screen`, `follow` | how it drags. Vector3 takes `plane` or `follow` |
| `px_scale` | default `0.01` | value per pixel in `screen` |
| `drag_axis` | `x` (default), `y` | Float only: screen axis of a slider when nothing moves with its value |
| `handle` | `translate` (default), `rotate`, `scale` | Vector3 only: which part of the handle changes it. Add Parameter guesses it from the TransformObject port the input feeds |

### Settings in the graph

The graph can carry these settings, so Add Parameter makes the control ready to use. They go in a dictionary property `bructrl_settings` on the node named `<key>` (the value node of an abstract control, the joint of a transform control). The builders write it with their `settings` argument. By hand:

```
graph.UpdateNodeProperties(graph.FindNode('m_jaw'), {'bructrl_settings': {'folder': 'Face/Jaw', 'drag': 'follow', 'm_jaw_r': {'drag': 'plane'}}}, False)
```

| Setting | |
|---|---|
| `folder` | folder inside Controls, levels separated by `/` |
| `drag`, `px_scale`, `drag_axis`, `handle` | the tags of the same name |
| `hidden` | `True`: Add Parameter skips the input, also for `*` |
| an input's name | a dictionary of settings for that input only |

Only Add Parameter reads the settings. After that the tags are what counts.

## Graph conventions

Everything is found by name; any graph that follows these names works. Only the input itself is required.

`<name>` is the graph input. `<key>` is the same, except that a Vector3 drops a trailing `_t`, `_r` or `_s` when there's no output under the full name, so `jaw_t`, `jaw_r`, `jaw_s` share one handle at `jaw__xform`.

| In the graph | Type | Used for | If missing |
|---|---|---|---|
| Input `<name>` | Float, Vector2, Vector3 | the value: slider, pad or handle | the parameter does nothing |
| Output `<key>__xform` | Matrix4 | where the control is | parameter only, no viewport control |
| Output `<key>__frame` | Matrix4 | axes the handle aligns to (usually the parent's) | marker, else `__xform` |
| Output `<name>__eff` | same as input | the value after the graph's own limits (a clamp, not a remap) | no limit |
| Output `<key>__visible` | Bool | False hides the control: no shape, no box, can't be picked | always shown |
| Property `bructrl_settings` on node `<key>` | Dict | settings for Add Parameter | default tags |
| Property `bructrl_action` on node `<key>` | Dict | what a click runs, see [Click actions](#click-actions) | a click only selects |
| Outputs named in Control Shapes | Geometry | the control shapes | every control is a small box |
| Prims named `<key>` in them | any | the control's shape | a small box |
| Prims named `<key>__marker` in them | any | the part that moves with the value; this is what you pick and drag | the whole shape is picked |

- Inputs should do nothing at 0, so a missing key changes nothing. Make scale a delta added to the base scale.
- `__frame` should come from upstream of what the input drives, or the handle turns while you drag.
- Output names may only use letters, digits, `_` and `.`.
- Shapes can be any prims, packed ones too. Keep the prim order and names the same from frame to frame.
- On big rigs split the shapes into several outputs (`Face_Control.shp`, `Body_Control.shp`) and give each layer only its own in Control Shapes.
- Shapes are drawn as control geometry: they hide when the viewport's Node Guides are off.

## Dragging

| Mode | What it does | Cost |
|---|---|---|
| `plane` | The grabbed point follows the cursor on a plane measured at drag start. Exact while the marker moves in a straight line, else it drifts | measured once |
| `screen` | Pixels × `px_scale`, in the direction the marker moves on screen | measured once |
| `follow` | Measured again on every mouse move. The point stays under the cursor even when its parent moves with the value | 5–30 evaluations per move |

- A control with nothing that moves with its value drags as `screen` (a Vector3 gets only a translate handle).
- Nothing is written while dragging. On release the parameter is set once, as one undo step; a keyed parameter gets a key on the current frame. Esc or right-click cancels.
- Locked and expression-driven parameters keep their value; the prompt says so.
- Rig-wide warnings go to the Log Viewer, under Bru APEX Control.

## Click actions

A control can run a Python function when it's clicked without dragging. The property `bructrl_action` on node `<key>` names it:

```
{'function': 'bru_rig_animate.snap_switch', 'settings': {...}}
```

`function` is `module.function`, imported from `python3.13libs` of any Houdini path. It gets an action context and `settings`, and may return a message for the prompt. Everything it writes is one undo step.

| Context | |
|---|---|
| `key`, `setkeys` | the clicked control; whether Shift was held |
| `value(name)` | a graph input's value, all layers added |
| `xform(output, inputs=None)` | a Matrix4 output, optionally as if `inputs` (`{input: value}`) had those values |
| `snap({key: Matrix4}, inputs=None)` | translate and rotate values that put the controls onto those transforms |
| `commit({input: value})` | writes values like a drag; with `setkeys` as keys on this frame and the one before |
| `notes` | lines added to the prompt |

`bru_rig_animate.snap_switch` is the action [`bructrl.create_switch_control`](#create_switch_control) sets up (IK/FK and space switches without a jump).

## Layers

Several Rig Animate nodes in a chain are additive layers. Wire them straight across: 0 → 0, 1 → 1, 2 → 2, 3 → 3. Only the displayed layer runs the rig; the ones below only add their values.

- **Mute:** bypass the layer. **Weight:** Blend.
- **Edit a lower layer:** stay on the top one, pick the lower one in Edit Layer and drag. You see the final result; the values go to the chosen layer. Bypassed layers and ones with Blend 0 can't be edited this way.
- Only layers and Nulls may sit between layers, or Edit Layer can't reach past them.
- **New Layer** inserts an empty layer above this one and moves the wires and flags to it. **New Layer with Controls** also copies the controls, at zero. **Copy Controls From Below** adds the controls this layer lacks, at zero.

## Builders

APEX Script functions (namespace `bructrl`) that add controls following the [graph conventions](#graph-conventions). Library: `apexgraph/bructrl_lib.bgeo` (source text in `apexscript/bructrl_lib.apex`; Houdini loads only the `.bgeo`).

The rigs they make contain only stock Houdini nodes, so the finished rig doesn't need this package.

Use them in an APEX Script SOP:

```
geo = BindInput(Base__dot__rig = Geometry())
graph = geo.graph.LoadFromGeometry()
graph = bructrl.create_abstract_control(graph, ctrl_name='jaw_ctrl', axes='xy', parent='m_jaw_tip', min=Vector3(-0.5, -1, 0), max=Vector3(0.5, 0, 0), lock_range=True)
graph = bructrl.connect_driver(graph, driver='jaw_ctrl', axis='y', target='m_jaw', port='r', comp='x', fit_src=Vector2(0, -1), fit_dst=Vector2(0, -25))
BindOutput(graph)
```

- Builders only create. If a name is taken they warn and leave the existing nodes alone. To change something, change the call.
- `target` and `parent` patterns match top-level nodes only (run the builders before packing subnets).
- The builders don't lay out nodes. Add `graph.Layout()` at the end to read the graph.
- Colours: abstract controls and switches orange, `_drv` layers purple, connections green, transform controls red, helpers grey-blue.

### create_abstract_control

A control that isn't a joint: a slider, a pad or a handle.

| Argument | |
|---|---|
| `ctrl_name` | name of the graph input and the control |
| `axes` | `'x'` Float, `'xy'` Vector2, `'xyz'` Vector3 |
| `parent` | node whose `xform` places the control. Empty: the origin |
| `min`, `max`, `lock_range` | with `lock_range` the value is clamped to `min`..`max` |
| `add_tags` | extra tags on the value node |
| `settings` | [settings](#settings-in-the-graph) for Add Parameter, e.g. `{'folder': 'Face', 'drag': 'screen'}` |

### create_transform_control

Handles for existing joints.

| Argument | |
|---|---|
| `target` | joint name or pattern (`'m_*'`, `'%tag(face)'`) |
| `channels` | any of `t`, `r`, `s`, default `'tr'`. Makes inputs `<joint>_t`, `<joint>_r`, `<joint>_s`; scale is a delta (0 = unchanged) |
| `add_tags` | extra tags on the joint |
| `settings` | settings of each joint's controls; an entry named after an input (`'m_jaw_r'`) is for that input only |

The joint's `t` and `r` must be unwired and zero, `s` unwired. Each joint gets a parent `<joint>_drv`, where drivers go, so driver and animator combine as transforms.

### connect_driver

A control drives a port. Call it as often as needed; contributions to one port add up.

| Argument | |
|---|---|
| `driver`, `axis` | the control, and `'x'`, `'y'` or `'z'` of a Vector2/Vector3 one |
| `target`, `port`, `comp` | node name or pattern, its Float/Vector2/Vector3 input, and the component (empty for a Float) |
| `fit_src`, `fit_dst` | the driver's range and the range it maps to |
| `mode` | `'linear'` goes past the range, `'clamp'` stops |

A joint's `t`, `r` and `s` are driven on its `<joint>_drv`. A driver on `s` is a delta: `fit_dst=Vector2(0, 0.5)` scales up to 1.5.

### create_switch_control

A switch for a Float port: IK/FK switch, space switch. Dragging blends. A click switches and snaps the controls to their snap targets, so the pose doesn't jump. Shift+click also keys them (this frame and the one before), so the switch is a step.

```
graph = bruhelper.create_ik(graph, guides, skel, joints_tag='l_leg_0', ikfk_switch=True, user_tag='l_leg_0_ik', controls_user_tag='l_leg_0_ctrl')
graph = bructrl.create_transform_control(graph, target='l_leg_0_ik_goal l_leg_0_ik_pole l_leg_0_ik_root', channels='tr')
graph = bructrl.create_transform_control(graph, target='%tag(l_leg_0_ctrl) & *_fk', channels='r')
graph = bructrl.create_switch_control(graph, ctrl_name='l_leg_0_switch', target='l_leg_0_ikfk', parent='l_coxa_0')
```

| Argument | |
|---|---|
| `ctrl_name` | name of the graph input and the control |
| `target`, `port` | the node and its Float input the switch drives (default port `parm`, a `Value<Float>`). Must be unwired |
| `mapping_a`, `mapping_b` | `{control: snap target}` used when the switch leaves 0 (`a`) or returns to 0 (`b`). Added to the target's property `snap_mapping`, which [`bruhelper.create_ik`](bruhelper_lib.md#create_ik) writes |
| `parent` | node whose `xform` places the control. Empty: the origin |
| `add_tags`, `settings` | as for `create_abstract_control` |
| `hide_unused` | default on: hides the controls of the side not in use, see below |

- The value is clamped to 0..1. A click at 0 sets 1 and snaps `mapping_a`, otherwise sets 0 and snaps `mapping_b`.
- With `hide_unused`, the controls of `mapping_a` show while the value is above 0, those of `mapping_b` while it is below 1, so at 0 only one side shows, at 1 only the other, in between both. A control in both mappings always shows. Each control gets an output `<key>__visible` for Rig Animate and a `rig::ControlShape` node `<key>_controlshape` for Scene Animate. A control in several switches shows only when all of them allow it. If one of those names is already taken by something else, that control always shows and a warning names it.
- In Rig Animate the shown controls change when you release the switch, not while you drag it.
- The click works in Scene Animate too (the builder also writes SideFX's control action).
- The mapped controls must be controls by the time of the click (in Rig Animate: Add Parameter). Only their translate and rotate move.

### create_control_shape

Gives a control its shape. One shape can serve many controls; its prims are renamed per control.

| Argument | |
|---|---|
| `key` | the control |
| `shape` | geometry (packed prims too). Prims named `marker` or ending in `__marker` become the moving part `<key>__marker`, the rest `<key>` |
| `marker_axis` | `'x'` or `'y'`: the axis a Float moves the marker along |
| `offset_t`, `offset_r`, `offset_s` | the shape's placement relative to the control |
| `shapes_output` | graph output the shape is merged into, default `Control.shp` |

The whole shape follows `<key>__xform`. Marker prims also move by the value, one unit per unit, along the shape's own axes. Draw a slider's or pad's frame to match the limits in the graph. A shape with marker prims needs `<key>` to be a graph input.

Bind the shape as one more input of the SOP:

```
geo = BindInput(Base__dot__rig = Geometry())
shape = BindInput(shape = Geometry())
graph = geo.graph.LoadFromGeometry()
graph = bructrl.create_control_shape(graph, key='jaw_ctrl', shape=shape, offset_t=Vector3(0, 0.5, -0.25), offset_s=Vector3(0.5, 0.5, 0.5))
BindOutput(graph)
```

For anything else, build the shape yourself: the state needs only prims named `<key>` / `<key>__marker` in a shapes output and `<key>__xform`. To share the builder's output, wire your geometry into `<shapes_output>__merge` on a subport named `<key>`.

## Many parameters

Thousands of parameters on one node slow Houdini down (playback, the parameter pane).

- Split the controls over several layers. Add one empty layer on top and use its Edit Layer to edit the others.
- Turn on Cache Parms. It caches the merged parms per frame while Houdini is idle; playback outside the state then runs only the rig. Keep the playback range no longer than Max Frames.
- `plane` and `screen` are cheaper than `follow`.

## Limits

- Rotations add and blend per Euler component. Fine for tweaks and one-axis rotations, wrong for large multi-axis offsets. Give layers that must combine as real rotations separate inputs (e.g. two nested TransformObjects).
- Only Float, Vector2 and Vector3 inputs can be controls.
- Baking to an APEX animation layer (APEX Scene Add Animation) loses Vector2 controls without a warning. Split a Vector2 into two Floats in a rig you want to bake.
