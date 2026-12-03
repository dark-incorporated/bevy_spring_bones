//! `VRMC_springBone` for Bevy: capes, skirts, scarves and hair that sway.
//!
//! A glTF file that carries the [`VRMC_springBone`](https://github.com/vrm-c/vrm-specification/tree/master/specification/VRMC_springBone-1.0)
//! extension names chains of nodes, the colliders that push them and the settings of each joint. This crate
//! reads that through Bevy 0.20's glTF extension hook, and every frame, after animation and before transform
//! propagation, runs the specification's Verlet step on each chain and writes the result into the head nodes'
//! rotations.
//!
//! ```no_run
//! use bevy::asset::AssetPlugin;
//! use bevy::gltf::GltfPlugin;
//! use bevy::prelude::*;
//! use bevy_spring_bones::SpringBonePlugin;
//!
//! App::new()
//!     .add_plugins((MinimalPlugins, AssetPlugin::default(), GltfPlugin::default()))
//!     .add_plugins(SpringBonePlugin::default())
//!     .run();
//! ```
//!
//! The step itself is plain functions over plain data and needs no `App`: build a [`SpringRig`] from a node
//! tree and a [`SpringBoneData`], start a [`Simulation`] at a [`Pose`], and call [`Simulation::step`] with the
//! world transforms of the driven nodes. That is how the tests replay the golden files that
//! `golem_mcp`'s reference implementation writes: the bake and the game are one algorithm, proven equal.
//!
//! Limits, each refused by name rather than guessed at: nodes a chain moves have scale 1, and so do the
//! ancestors of any node the step reads; plane and inside colliders (`VRMC_springBone_extended_collider`),
//! angle limits and external force are not implemented.

mod gltf;
mod model;
mod rig;
mod runtime;
mod step;

pub use gltf::SpringBoneGltfHandler;
pub use model::{
    Collider, ColliderGroup, ColliderShape, DEFAULT_DRAG_FORCE, DEFAULT_GRAVITY_DIR,
    DEFAULT_GRAVITY_POWER_MPS, DEFAULT_HIT_RADIUS_M, DEFAULT_STIFFNESS_MPS, EXTENSION_NAME, Joint, RestNode,
    SPEC_VERSION, Spring, SpringBoneData, SpringBoneError,
};
pub use rig::{HeadRef, ROTATION_TOLERANCE, SCALE_TOLERANCE, SpringRig};
pub use runtime::{
    SpringBoneNode, SpringBonePlugin, SpringBoneRuntime, SpringBoneSettings, SpringBoneSystems,
    SpringBoneTimestep, SpringBones, SpringBonesRejected,
};
pub use step::{Pose, Rigid, Simulation, StepOutput, collide_capsule, collide_sphere};
