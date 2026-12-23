## What is this
Various tools that make your life easier in Houdini.

I use these tools in my own workflows, so they might be awkward for yours. I test them only by using them, so strange bugs can happen - drop me a line if you find one.

These will grow in number and, hopefully, quality.

They include things I use daily or I find interesting and fun to play around with.

## What is here now
All these have their own readme files, where you will find instructions on how to use them.

[Rig Animate](docs/rig_animate.md) - an alternative to Houdini's APEX Scene Animate. Not only that - it comes with [APEX builder functions](docs/rig_animate.md#builders) for controls, whose rigs work in the usual Scene Animate workflow too.

[Curvenet tools](docs/curvenet.md) (Curvenet Region, Curvenet Capture) - automatic capture weights from curves with radial, u, v attributes.

[bruhelper](docs/bruhelper_lib.md) APEX function library - additional APEX helper functions (extract a part of a rig, IK, control curves).

## Install
Made and tested in Houdini 22.0 Indie (Python 3.13).

1. Download or clone this repository.
2. Save this as `bru_tools.json` in the `packages` folder of your Houdini preferences (`~/houdini22.0/packages/` on Linux, `Documents/houdini22.0/packages/` on Windows, `~/Library/Preferences/houdini/22.0/packages/` on macOS), with the path to the repository folder

```json
{
    "env": [{ "BRU_TOOLS": "/path/to/bru_hindie_tools" }],
    "path": "$BRU_TOOLS"
}
```

3. Restart Houdini. The nodes are in the Tab menu under Bru Tools.

## License
You can use the tools freely, also in commercial work. Tools that include or build on this code must be released under the GPL too, with their source.
