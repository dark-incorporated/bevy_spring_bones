//! A spring rig: the extension's chains checked against the node tree and planned for the step.
//!
//! [`SpringRig::new`] applies the specification's rules (a joint is an ancestor of the next; no node belongs to
//! two springs; a centre is the first joint or one of its ancestors) and two the step needs: a collider and a
//! centre sit on nodes the animation drives, and the nodes a chain moves have scale 1. A violation is refused
//! with the field, the value and what would be accepted.

use bevy::math::{Quat, Vec3};

use crate::model::{ColliderShape, Joint, RestNode, SpringBoneData, SpringBoneError};
use crate::step::{normalize_safe, rotate};

/// How far from 1 a chain node's scale may be, per axis: glTF stores scale as 32-bit floats.
pub const SCALE_TOLERANCE: f32 = 1.0e-4;

/// How far from 1 the length of a chain node's rotation may be: glTF stores rotations as 32-bit floats.
pub const ROTATION_TOLERANCE: f32 = 1.0e-4;

/// One simulated pair: which spring, and which joint of it is the head.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HeadRef {
    /// Index into the extension's `springs`.
    pub spring: usize,
    /// Index of the head joint within the spring.
    pub joint: usize,
}

/// Where a chain's inertia is measured.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Center {
    /// World space.
    None,
    /// The chain's first joint, at rest rotation before this frame's update.
    First,
    /// A node the animation drives.
    Driven(usize),
}

pub(crate) struct HeadPlan {
    pub joint: Joint,
    pub head_slot: usize,
    pub tail_slot: usize,
    /// The tail's rest direction in the head's frame.
    pub axis: Vec3,
    /// The distance from head to tail, in metres.
    pub length: f32,
    /// The head's rest local rotation (UniVRM's `initialLocalRotation`).
    pub rest_rotation: Quat,
}

pub(crate) struct ColliderPlan {
    pub node: usize,
    pub shape: ColliderShape,
}

pub(crate) struct Chain {
    /// Node indices, first joint down to last, including nodes between joints.
    pub path: Vec<usize>,
    /// For each path slot, its parent's slot; `None` for slot 0, whose parent is `root_parent`.
    pub parent_slot: Vec<Option<usize>>,
    /// The node above the first joint, which the pose must supply; `None` when the first joint is a root.
    pub root_parent: Option<usize>,
    pub rest_translation: Vec<Vec3>,
    pub rest_rotation: Vec<Quat>,
    pub center: Center,
    /// For each path slot, the index in `heads` of the pair it heads.
    pub head_at_slot: Vec<Option<usize>>,
    pub heads: Vec<HeadPlan>,
    pub colliders: Vec<ColliderPlan>,
    /// The global head index of `heads[0]`.
    pub head_base: usize,
}

/// The extension's springs over a node tree, validated and ready to simulate with
/// [`Simulation`](crate::Simulation).
pub struct SpringRig {
    pub(crate) chains: Vec<Chain>,
    driven: Vec<usize>,
    heads: Vec<HeadRef>,
    referenced: Vec<usize>,
}

fn check_node(field: &str, node: usize, count: usize) -> Result<(), SpringBoneError> {
    if node < count {
        Ok(())
    } else {
        Err(SpringBoneError::new(field, node, format!("it must be a node in 0..{}", count.saturating_sub(1))))
    }
}

/// Parent, grandparent, ... root of `node`.
fn ancestors(nodes: &[RestNode], node: usize) -> Result<Vec<usize>, SpringBoneError> {
    let mut chain = Vec::new();
    let mut parent = nodes[node].parent;
    while let Some(p) = parent {
        chain.push(p);
        if chain.len() > nodes.len() {
            return Err(SpringBoneError::new("nodes", node, format!("node {node} is its own ancestor")));
        }
        parent = nodes[p].parent;
    }
    Ok(chain)
}

impl SpringRig {
    /// Validate `data` against `nodes` (the glTF's node tree, indexed as the file indexes it) and plan the chains.
    pub fn new(nodes: &[RestNode], data: &SpringBoneData) -> Result<Self, SpringBoneError> {
        let count = nodes.len();
        for (i, node) in nodes.iter().enumerate() {
            if let Some(p) = node.parent
                && (p >= count || p == i)
            {
                return Err(SpringBoneError::new(
                    format!("nodes[{i}].parent"),
                    p,
                    format!("it must be a node in 0..{} other than itself", count - 1),
                ));
            }
        }
        let all_ancestors = (0..count).map(|i| ancestors(nodes, i)).collect::<Result<Vec<_>, _>>()?;
        for (i, c) in data.colliders.iter().enumerate() {
            check_node(&format!("colliders[{i}].node"), c.node, count)?;
        }
        for (i, g) in data.collider_groups.iter().enumerate() {
            if g.colliders.is_empty() {
                return Err(SpringBoneError::new(
                    format!("colliderGroups[{i}].colliders"),
                    "[]",
                    "it needs at least 1 collider",
                ));
            }
            for &member in &g.colliders {
                if member >= data.colliders.len() {
                    return Err(SpringBoneError::new(
                        format!("colliderGroups[{i}].colliders"),
                        member,
                        format!("it must be in 0..{}", data.colliders.len().saturating_sub(1)),
                    ));
                }
            }
        }
        let mut paths = Vec::new();
        let mut moved: Vec<Option<usize>> = vec![None; count]; // node -> the spring that moves it
        for (s, spring) in data.springs.iter().enumerate() {
            if spring.joints.is_empty() {
                return Err(SpringBoneError::new(
                    format!("springs[{s}].joints"),
                    "[]",
                    "it needs at least 1 joint",
                ));
            }
            for (j, joint) in spring.joints.iter().enumerate() {
                check_node(&format!("springs[{s}].joints[{j}].node"), joint.node, count)?;
            }
            for &member in &spring.collider_groups {
                if member >= data.collider_groups.len() {
                    return Err(SpringBoneError::new(
                        format!("springs[{s}].colliderGroups"),
                        member,
                        format!("it must be in 0..{}", data.collider_groups.len().saturating_sub(1)),
                    ));
                }
            }
            let mut path = vec![spring.joints[0].node];
            let mut joint_slots = vec![0];
            for j in 1..spring.joints.len() {
                let (head, tail) = (spring.joints[j - 1].node, spring.joints[j].node);
                if !all_ancestors[tail].contains(&head) {
                    return Err(SpringBoneError::new(
                        format!("springs[{s}].joints[{j}].node"),
                        tail,
                        format!("joint {} (node {head}) must be an ancestor of it", j - 1),
                    ));
                }
                let mut between = Vec::new();
                let mut node = tail;
                while node != head {
                    between.push(node);
                    node = nodes[node].parent.unwrap_or(head);
                }
                path.extend(between.into_iter().rev());
                joint_slots.push(path.len() - 1);
            }
            for &node in &path {
                if let Some(other) = moved[node] {
                    return Err(SpringBoneError::new(
                        format!("springs[{s}].joints"),
                        node,
                        format!("node {node} already belongs to spring {other}"),
                    ));
                }
                moved[node] = Some(s);
                let rotation = nodes[node].rotation;
                if (rotation.length() - 1.0).abs() > ROTATION_TOLERANCE {
                    return Err(SpringBoneError::new(
                        format!("nodes[{node}].rotation"),
                        rotation,
                        "it must be a unit quaternion",
                    ));
                }
                let scale = nodes[node].scale;
                if (scale - Vec3::ONE).abs().max_element() > SCALE_TOLERANCE {
                    return Err(SpringBoneError::new(
                        format!("nodes[{node}].scale"),
                        scale,
                        "a node a spring moves must have scale 1: the step is evaluated in rigid world units",
                    ));
                }
            }
            paths.push((path, joint_slots));
        }
        let mut driven = Vec::new();
        let mut chains = Vec::new();
        let mut heads = Vec::new();
        for (s, (spring, (path, joint_slots))) in data.springs.iter().zip(paths).enumerate() {
            let first = path[0];
            let center = match spring.center {
                None => Center::None,
                Some(c) => {
                    check_node(&format!("springs[{s}].center"), c, count)?;
                    if c != first && !all_ancestors[first].contains(&c) {
                        return Err(SpringBoneError::new(
                            format!("springs[{s}].center"),
                            c,
                            format!("it must be the first joint (node {first}) or an ancestor of it"),
                        ));
                    }
                    if let Some(other) = moved[c].filter(|&other| other != s) {
                        return Err(SpringBoneError::new(
                            format!("springs[{s}].center"),
                            c,
                            format!("spring {other} moves that node"),
                        ));
                    }
                    if c == first {
                        Center::First
                    } else {
                        driven.push(c);
                        Center::Driven(c)
                    }
                }
            };
            let mut colliders = Vec::new();
            for &g in &spring.collider_groups {
                for &c in &data.collider_groups[g].colliders {
                    let collider = &data.colliders[c];
                    if let Some(other) = moved[collider.node] {
                        return Err(SpringBoneError::new(
                            format!("colliders[{c}].node"),
                            collider.node,
                            format!(
                                "spring {other} moves that node; a collider needs a node the animation drives"
                            ),
                        ));
                    }
                    driven.push(collider.node);
                    colliders.push(ColliderPlan { node: collider.node, shape: collider.shape.clone() });
                }
            }
            let root_parent = nodes[first].parent;
            driven.extend(root_parent);
            let slot_of = |node: usize| path.iter().position(|&n| n == node);
            let parent_slot = path
                .iter()
                .enumerate()
                .map(|(k, &n)| if k == 0 { None } else { nodes[n].parent.and_then(slot_of) })
                .collect::<Vec<_>>();
            let rest_translation = path.iter().map(|&n| nodes[n].translation).collect::<Vec<_>>();
            let rest_rotation = path.iter().map(|&n| nodes[n].rotation).collect::<Vec<_>>();
            let mut head_plans = Vec::new();
            let mut head_at_slot = vec![None; path.len()];
            for (pair, slots) in spring.joints.windows(2).zip(joint_slots.windows(2)) {
                let (head_slot, tail_slot) = (slots[0], slots[1]);
                // The tail's rest position in the head's frame, through any nodes the chain skips.
                let mut p = Vec3::ZERO;
                for k in (head_slot + 1..=tail_slot).rev() {
                    p = rest_translation[k] + rotate(rest_rotation[k], p);
                }
                head_at_slot[head_slot] = Some(head_plans.len());
                head_plans.push(HeadPlan {
                    joint: pair[0].clone(),
                    head_slot,
                    tail_slot,
                    axis: normalize_safe(p),
                    length: p.length(),
                    rest_rotation: rest_rotation[head_slot],
                });
            }
            let head_base = heads.len();
            heads.extend((0..head_plans.len()).map(|joint| HeadRef { spring: s, joint }));
            chains.push(Chain {
                path,
                parent_slot,
                root_parent,
                rest_translation,
                rest_rotation,
                center,
                head_at_slot,
                heads: head_plans,
                colliders,
                head_base,
            });
        }
        driven.sort_unstable();
        driven.dedup();
        let mut referenced: Vec<usize> =
            chains.iter().flat_map(|c| c.path.iter().copied()).chain(driven.iter().copied()).collect();
        referenced.sort_unstable();
        referenced.dedup();
        Ok(Self { chains, driven, heads, referenced })
    }

    /// The nodes whose world transform a [`Pose`](crate::Pose) must supply: each chain's root parent, each centre
    /// above the first joint and each collider's node, sorted and without repeats.
    pub fn driven_nodes(&self) -> &[usize] {
        &self.driven
    }

    /// Every simulated pair, in the order [`StepOutput`](crate::StepOutput) lists them.
    pub fn heads(&self) -> &[HeadRef] {
        &self.heads
    }

    /// The node of each head, in [`heads`](Self::heads) order: the nodes whose rotation the step writes.
    pub fn head_nodes(&self) -> impl Iterator<Item = usize> + '_ {
        self.chains.iter().flat_map(|chain| chain.heads.iter().map(|head| chain.path[head.head_slot]))
    }

    /// Every node the rig reads or moves: the driven nodes and the chains' own, sorted and without repeats.
    pub fn referenced_nodes(&self) -> &[usize] {
        &self.referenced
    }
}
