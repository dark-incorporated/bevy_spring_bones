//! The reference step: Verlet integration of every chain, a frame at a time, with no ECS in sight.
//!
//! This is the step of `VRMC_springBone` 1.0 as the specification and UniVRM define it. The Python module
//! `golem_blender.dressing.chains` in `Ladvien/golem_mcp` is its twin, and the golden files under
//! `tests/golden/` are what that module computes; `tests/golden.rs` replays them through [`Simulation`] within
//! [`SPRING_MATCH_TOL_M`](https://github.com/dark-incorporated/bevy_spring_bones/blob/main/tests/golden.rs).
//!
//! Sources:
//! - the specification, <https://github.com/vrm-c/vrm-specification/blob/94e82dd346fa6cf0337c4421728640e5252dd38e/specification/VRMC_springBone-1.0/README.md>;
//! - UniVRM at commit `efd20f62f1bf0ac3fcc34de1e497324c5197d146`, under
//!   `Packages/UniGLTF/Runtime/SpringBoneJobs/`: `UpdateFastSpringBoneJob.cs` (the step),
//!   `SpringBoneCollision.cs` (the push), `InputPorts/FastSpringBoneBuffer.cs` (the bone axis, length and rest
//!   rotation), `FastSpringBoneConbinedBuffer.cs` (the tails start at rest with no velocity) and
//!   `Utils/MathHelper.cs` (`FromToRotation`);
//! - three-vrm for the capsule, `packages/three-vrm-springbone/src/VRMSpringBoneColliderShapeCapsule.ts`.
//!
//! For each head joint, in chain order:
//!
//! ```text
//! inertia   = (currentTail - prevTail) * (1 - dragForce)
//! stiffness = dt * stiffness * (parentWorldRot * restLocalRot * boneAxis)
//! external  = dt * gravityPower * gravityDir
//! nextTail  = head + normalize(currentTail + inertia + stiffness + external - head) * boneLength
//! for each collider: if the tail is inside, push it out, then constrain the length again
//! ```
//!
//! It differs from UniVRM in these ways, on purpose:
//! 1. A capsule pushes from the point of its axis nearest to the tail being moved (the specification, three-vrm);
//!    UniVRM measures from the head joint.
//! 2. The bone axis and length are the tail's rest position in the head's frame through any nodes the chain
//!    skips; UniVRM reads the tail node's own local position, which is that only for a direct child.
//! 3. The nodes a chain skips follow their parents, so a head's turn moves the next head.
//! 4. The turn aligning the rest bone with the new one is built from the half vector, not `acos` of the dot
//!    product, which loses all precision near 0 degrees.
//! 5. Transforms are rigid (scale 1); a joint node's own animation is ignored (it keeps its rest translation and
//!    rotation, and the step writes its rotation); planes, inside shapes, angle limits and external force are
//!    not implemented.

use bevy::math::{Quat, Vec3};

use crate::model::ColliderShape;
use crate::rig::{Center, SpringRig};

/// The smallest normal 32-bit float: below it a vector's length squared is too small to normalise, as in
/// Unity.Mathematics' `normalizesafe`.
const NORMALIZE_MIN_LENGTH_SQ: f32 = f32::MIN_POSITIVE;
/// Vectors shorter than this (metres) give no rotation to `from_to`.
const FROM_TO_MIN_LENGTH: f32 = 1.0e-6;

/// `v / |v|`, or the zero vector when `v` is too short to normalise.
pub(crate) fn normalize_safe(v: Vec3) -> Vec3 {
    let length_sq = v.length_squared();
    if length_sq > NORMALIZE_MIN_LENGTH_SQ { v / length_sq.sqrt() } else { Vec3::ZERO }
}

/// `q` turning `v`.
pub(crate) fn rotate(q: Quat, v: Vec3) -> Vec3 {
    let u = Vec3::new(q.x, q.y, q.z);
    let t = u.cross(v) * 2.0;
    v + t * q.w + u.cross(t)
}

fn normalize_quat(q: Quat) -> Quat {
    let length_sq = q.length_squared();
    if length_sq > NORMALIZE_MIN_LENGTH_SQ { q * (1.0 / length_sq.sqrt()) } else { Quat::IDENTITY }
}

/// The shortest rotation turning direction `a` onto direction `b`.
fn from_to(a: Vec3, b: Vec3) -> Quat {
    let min_sq = FROM_TO_MIN_LENGTH * FROM_TO_MIN_LENGTH;
    if a.length_squared() < min_sq || b.length_squared() < min_sq {
        return Quat::IDENTITY;
    }
    let (a, b) = (normalize_safe(a), normalize_safe(b));
    let d = a.dot(b);
    if d < -1.0 + FROM_TO_MIN_LENGTH {
        let mut axis = a.cross(Vec3::X);
        if axis.length_squared() < min_sq {
            axis = a.cross(Vec3::Y);
        }
        let axis = normalize_safe(axis);
        return Quat::from_xyzw(axis.x, axis.y, axis.z, 0.0);
    }
    let c = a.cross(b);
    normalize_quat(Quat::from_xyzw(c.x, c.y, c.z, 1.0 + d))
}

/// A rigid transform: a rotation, then a translation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rigid {
    /// The rotation, a unit quaternion.
    pub rotation: Quat,
    /// The translation, in metres.
    pub translation: Vec3,
}

impl Rigid {
    /// No rotation, no translation.
    pub const IDENTITY: Self = Self { rotation: Quat::IDENTITY, translation: Vec3::ZERO };

    /// A local point in the world.
    pub fn point(self, p: Vec3) -> Vec3 {
        self.translation + rotate(self.rotation, p)
    }

    /// A world point in the local frame.
    pub fn inverse_point(self, p: Vec3) -> Vec3 {
        rotate(self.rotation.conjugate(), p - self.translation)
    }
}

/// The world transforms of the nodes a rig reads but does not move: [`SpringRig::driven_nodes`].
pub trait Pose {
    /// The world transform of `node`, which is one of [`SpringRig::driven_nodes`].
    fn world(&self, node: usize) -> Rigid;
}

impl<F: Fn(usize) -> Rigid> Pose for F {
    fn world(&self, node: usize) -> Rigid {
        self(node)
    }
}

/// A step's result, one entry per head in [`SpringRig::heads`] order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StepOutput {
    /// The world position of each pair's tail after the step.
    pub tails: Vec<Vec3>,
    /// The head node's new local rotation, with `w >= 0`.
    pub rotations: Vec<Quat>,
    /// How many colliders pushed each tail.
    pub contacts: Vec<u32>,
}

impl StepOutput {
    fn clear(&mut self) {
        self.tails.clear();
        self.rotations.clear();
        self.contacts.clear();
    }
}

/// The tail pushed out of a sphere to touch it, or `None` when it is clear. `radius` is the collider's radius
/// plus the joint's hit radius.
pub fn collide_sphere(center: Vec3, radius: f32, tail: Vec3) -> Option<Vec3> {
    let delta = tail - center;
    let distance = delta.length() - radius;
    (distance < 0.0).then(|| tail - normalize_safe(delta) * distance)
}

/// The tail pushed out of the capsule from `head` to `end`, or `None` when it is clear. The nearest point of
/// the axis is taken from the tail itself (the specification, three-vrm).
pub fn collide_capsule(head: Vec3, end: Vec3, radius: f32, tail: Vec3) -> Option<Vec3> {
    let axis = end - head;
    let length_sq = axis.length_squared();
    let mut delta = tail - head;
    let along = axis.dot(delta);
    if along <= 0.0 {
        // beside the head's end: a sphere there
    } else if length_sq <= along {
        delta -= axis; // beside the end's cap
    } else {
        delta -= axis * (along / length_sq);
    }
    let distance = delta.length() - radius;
    (distance < 0.0).then(|| tail - normalize_safe(delta) * distance)
}

/// A rig and the state of its tails: the previous and current tail of every head, kept in the chain's centre
/// space when it has one.
pub struct Simulation {
    rig: SpringRig,
    current: Vec<Vec3>,
    previous: Vec<Vec3>,
    output: StepOutput,
    world: Vec<Rigid>,
    colliders: Vec<(Vec3, Vec3)>,
}

/// The chain's root world transform and its centre space, before this frame's update.
fn chain_frame(chain: &crate::rig::Chain, pose: &impl Pose) -> (Rigid, Option<Rigid>) {
    let root = chain.root_parent.map_or(Rigid::IDENTITY, |node| pose.world(node));
    let center = match chain.center {
        Center::None => None,
        Center::Driven(node) => Some(pose.world(node)),
        Center::First => Some(Rigid {
            rotation: root.rotation * chain.rest_rotation[0],
            translation: root.point(chain.rest_translation[0]),
        }),
    };
    (root, center)
}

impl Simulation {
    /// Start a simulation with every tail at rest in `pose` and no velocity.
    pub fn new(rig: SpringRig, pose: &impl Pose) -> Self {
        let mut current = Vec::with_capacity(rig.heads().len());
        let mut world = Vec::new();
        for chain in &rig.chains {
            let (root, center) = chain_frame(chain, pose);
            world.clear();
            for k in 0..chain.path.len() {
                let parent = chain.parent_slot[k].map_or(root, |p| world[p]);
                world.push(Rigid {
                    rotation: parent.rotation * chain.rest_rotation[k],
                    translation: parent.point(chain.rest_translation[k]),
                });
            }
            for head in &chain.heads {
                let tail = world[head.tail_slot].translation;
                current.push(center.map_or(tail, |c| c.inverse_point(tail)));
            }
        }
        let previous = current.clone();
        Self { rig, current, previous, output: StepOutput::default(), world, colliders: Vec::new() }
    }

    /// The latest step's result; empty before the first step.
    pub fn output(&self) -> &StepOutput {
        &self.output
    }

    /// The rig being simulated.
    pub fn rig(&self) -> &SpringRig {
        &self.rig
    }

    /// Advance every chain by `dt_s` seconds with the driven nodes at `pose`; the result borrows the
    /// simulation's own buffers and holds until the next step.
    pub fn step(&mut self, pose: &impl Pose, dt_s: f32) -> &StepOutput {
        let Self { rig, current, previous, output, world, colliders } = self;
        output.clear();
        for chain in &rig.chains {
            let (root, center) = chain_frame(chain, pose);
            colliders.clear();
            for plan in &chain.colliders {
                let node = pose.world(plan.node);
                colliders.push(match plan.shape {
                    ColliderShape::Sphere { offset, .. } => (node.point(offset), node.point(offset)),
                    ColliderShape::Capsule { offset, tail, .. } => (node.point(offset), node.point(tail)),
                });
            }
            world.clear();
            for k in 0..chain.path.len() {
                let parent = chain.parent_slot[k].map_or(root, |p| world[p]);
                let position = parent.point(chain.rest_translation[k]);
                let Some(h) = chain.head_at_slot[k] else {
                    world.push(Rigid {
                        rotation: parent.rotation * chain.rest_rotation[k],
                        translation: position,
                    });
                    continue;
                };
                let head = &chain.heads[h];
                let index = chain.head_base + h;
                let rest_world = parent.rotation * head.rest_rotation;
                let rest_direction = rotate(rest_world, head.axis);
                let (mut now, mut before) = (current[index], previous[index]);
                if let Some(c) = center {
                    now = c.point(now);
                    before = c.point(before);
                }
                let inertia = (now - before) * (1.0 - head.joint.drag_force);
                let stiffness = rest_direction * (dt_s * head.joint.stiffness);
                let external = head.joint.gravity_dir * (dt_s * head.joint.gravity_power);
                let mut tail =
                    position + normalize_safe(now + inertia + stiffness + external - position) * head.length;
                let mut contacts = 0;
                for (plan, &(from, to)) in chain.colliders.iter().zip(colliders.iter()) {
                    let pushed = match plan.shape {
                        ColliderShape::Sphere { radius, .. } => {
                            collide_sphere(from, radius + head.joint.hit_radius, tail)
                        }
                        ColliderShape::Capsule { radius, .. } => {
                            collide_capsule(from, to, radius + head.joint.hit_radius, tail)
                        }
                    };
                    if let Some(pushed) = pushed {
                        contacts += 1;
                        tail = position + normalize_safe(pushed - position) * head.length;
                    }
                }
                previous[index] = current[index];
                current[index] = center.map_or(tail, |c| c.inverse_point(tail));
                let turn = from_to(rest_direction, tail - position);
                let local = normalize_quat(parent.rotation.conjugate() * (turn * rest_world));
                world.push(Rigid { rotation: parent.rotation * local, translation: position });
                output.tails.push(tail);
                output.rotations.push(if local.w >= 0.0 { local } else { -local });
                output.contacts.push(contacts);
            }
        }
        &self.output
    }
}
