# bevy_spring_bones

`VRMC_springBone` for Bevy: the capes, skirts, scarves and hair of a glTF character sway, by the step the
extension's specification defines, run every frame on the rotations the animation leaves.

> ⚠️ **Vibe Coded.** Written by AI agents working from a human's direction, covered by tests rather than a line-by-line human review. Read the code before you rely on it for something you care about.

[![CI](https://github.com/dark-incorporated/bevy_spring_bones/actions/workflows/ci.yml/badge.svg)](https://github.com/dark-incorporated/bevy_spring_bones/actions/workflows/ci.yml)
[![Bevy](https://img.shields.io/badge/bevy-0.20-blue.svg)](https://bevyengine.org)
[![licence](https://img.shields.io/badge/licence-MIT%20OR%20Apache--2.0-blue.svg)](#licence)

**Status:** new (0.1, not yet published) · Bevy 0.20 · MSRV 1.97.1

**Why:** a garment drafted in code is baked into a clip for review, and has to look the same in the game.
The bake (`Ladvien/golem_mcp`'s `golem_blender.dressing.chains`) and this crate are one algorithm, and the
crate's tests replay the bake's golden files to prove it.

## Quick start

```sh
cargo add bevy_spring_bones
```

```rust,no_run
use bevy::asset::AssetPlugin;
use bevy::gltf::GltfPlugin;
use bevy::prelude::*;
use bevy_spring_bones::SpringBonePlugin;

App::new()
    .add_plugins((MinimalPlugins, AssetPlugin::default(), GltfPlugin::default()))
    .add_plugins(SpringBonePlugin::default())
    .run();
```

Under `DefaultPlugins` the same line is `.add_plugins(SpringBonePlugin::default())`, in either order with
`GltfPlugin`. Every glTF scene that carries `VRMC_springBone` then sways; there is nothing to attach.

## How it works

- **Loading.** The plugin registers a `GltfExtensionHandler` (Bevy 0.20's glTF hook). It reads the extension at the
  file's root, checks it against the node tree, marks the nodes the springs read or move with `SpringBoneNode`,
  and puts `SpringBones` on each scene's root. A file that breaks the specification is logged with the field, the
  value and what would be accepted, and loads without springs; nothing is clamped.
- **Running.** After animation (`AnimationSystems`) and before transform propagation, each scene's
  `SpringBoneRuntime` reads the world transforms of the nodes its chains hang from and collide with (walking the
  ancestors' local transforms: the global ones are last frame's), steps the simulation, and writes each head
  node's new rotation.
- **Timestep.** `SpringBoneTimestep::Delta` (the default) steps by the frame's delta time; `Fixed(seconds)` steps
  by that every frame, whatever the frame took, so that a recorded clip replays exactly. A frame of no time does
  not step.
- **No `App` needed.** The step is plain functions: `SpringRig::new(nodes, data)`, `Simulation::new(rig, pose)`
  and `Simulation::step(pose, dt)`.

The step is the specification's, with UniVRM's formulas where the specification is silent; its module documents
each place it differs from UniVRM and why.

## Limits

Each is refused by name, not guessed at.

- Nodes a chain moves have scale 1, and so do the ancestors of every node the step reads (a scaled character
  does not sway, and logs why once).
- Not implemented: plane and inside colliders (`VRMC_springBone_extended_collider`), angle limits
  (`VRMC_springBone_limit`), UniVRM's external force.
- A joint node's own animation is ignored: it keeps its rest translation and rotation, and the step writes its
  rotation.

## Tests

`cargo nextest run` replays three golden files from `tests/golden/` (a swinging root, a capsule collision, gravity
and drag under a moving centre) through the crate's 32-bit step, against the reference's 64-bit results: tails
within 0.1 mm, head rotations within 1 mrad, and the same count of colliders pushing each tail on every frame. The
same run loads a tiny glTF through the hook on a `MinimalPlugins` app and compares the rotations the plugin
writes with a plain simulation fed the same poses. `cargo test --doc` runs the doctests, which nextest does not.

## Licence

MIT OR Apache-2.0, at your option. See `LICENSE-MIT` and `LICENSE-APACHE`.
