# Changelog

All notable changes to this crate are recorded here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the crate follows [Semantic Versioning](https://semver.org/).

## [Unreleased]

### Added

- **`VRMC_springBone` 1.0 for Bevy 0.20.** `SpringBonePlugin` registers a glTF extension handler (`SpringBoneGltfHandler`) that reads the extension's springs, joints, colliders (spheres and capsules) and collider groups, checks them against the node tree and refuses what breaks the specification by field, value and range; and a pair of systems that step every chain each frame after animation and before transform propagation (`SpringBoneSystems::Build`, `SpringBoneSystems::Step`). `SpringBoneTimestep::Delta` or `Fixed(seconds)`.
- **The step as plain functions:** `SpringRig`, `Simulation`, `Pose`, `Rigid`, `StepOutput`, `collide_sphere` and `collide_capsule`, with no `App` in sight.
- **`tests/golden.rs`:** three golden files written by `Ladvien/golem_mcp`'s `scripts/write_spring_golden.py` from its Python reference step, replayed here in 32-bit floats within `SPRING_MATCH_TOL_M` = 1e-4 m (tails) and 1e-3 rad (head rotations), with the same collider contacts on every frame.
- **`tests/app.rs`:** a tiny glTF loaded through the hook on a `MinimalPlugins` app, animated, and compared with a plain simulation of the same poses.
