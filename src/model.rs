//! The `VRMC_springBone` 1.0 extension's data, read from the glTF's JSON.
//!
//! The model follows the specification's JSON schema field for field; every number is checked against the
//! schema's minimum and maximum when it is read, and a value out of range is refused with the field, the
//! value and the range, never clamped. A field left out takes the schema's default.
//!
//! Specification: <https://github.com/vrm-c/vrm-specification/blob/94e82dd346fa6cf0337c4421728640e5252dd38e/specification/VRMC_springBone-1.0/README.md>
//! (its `schema/` folder holds the defaults and bounds used here).

use core::fmt;

use bevy::gltf::gltf::json::Value;
use bevy::math::{Quat, Vec3};
use bevy::reflect::Reflect;

/// The extension's name in a glTF file's `extensions` object.
pub const EXTENSION_NAME: &str = "VRMC_springBone";
/// The only `specVersion` this crate reads.
pub const SPEC_VERSION: &str = "1.0";

/// A joint's default `hitRadius`, in metres.
pub const DEFAULT_HIT_RADIUS_M: f32 = 0.0;
/// A joint's default `stiffness`, in metres per second.
pub const DEFAULT_STIFFNESS_MPS: f32 = 1.0;
/// A joint's default `gravityPower`, in metres per second.
pub const DEFAULT_GRAVITY_POWER_MPS: f32 = 0.0;
/// A joint's default `gravityDir`.
pub const DEFAULT_GRAVITY_DIR: Vec3 = Vec3::new(0.0, -1.0, 0.0);
/// A joint's default `dragForce`.
pub const DEFAULT_DRAG_FORCE: f32 = 0.5;

/// A value that the specification or this crate refuses, with where it was and what would be accepted.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SpringBoneError {
    /// The field, in the JSON's own spelling: `springs[0].joints[1].dragForce`.
    pub field: String,
    /// The value it held.
    pub value: String,
    /// What would have been accepted.
    pub allowed: String,
}

impl SpringBoneError {
    pub(crate) fn new(
        field: impl Into<String>,
        value: impl fmt::Display,
        allowed: impl Into<String>,
    ) -> Self {
        Self { field: field.into(), value: value.to_string(), allowed: allowed.into() }
    }
}

impl fmt::Display for SpringBoneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} = {} is refused: {}", self.field, self.value, self.allowed)
    }
}

impl core::error::Error for SpringBoneError {}

/// One glTF node's rest transform and its parent.
#[derive(Clone, Debug, PartialEq, Reflect)]
pub struct RestNode {
    /// The node's parent, `None` for a root.
    pub parent: Option<usize>,
    /// Local translation, in metres.
    pub translation: Vec3,
    /// Local rotation, a unit quaternion.
    pub rotation: Quat,
    /// Local scale; the nodes a chain moves must have scale 1.
    pub scale: Vec3,
}

impl RestNode {
    /// A node under `parent` with the given translation and rotation and scale 1.
    pub fn new(parent: Option<usize>, translation: Vec3, rotation: Quat) -> Self {
        Self { parent, translation, rotation, scale: Vec3::ONE }
    }
}

/// A collider's shape, in the frame of the node it is fixed to.
#[derive(Clone, Debug, PartialEq, Reflect)]
pub enum ColliderShape {
    /// A sphere centred on `offset`.
    Sphere {
        /// Centre, in the node's frame.
        offset: Vec3,
        /// Radius, in metres.
        radius: f32,
    },
    /// The segment from `offset` to `tail`, swept by a sphere of `radius`.
    Capsule {
        /// One end of the axis, in the node's frame.
        offset: Vec3,
        /// Radius, in metres.
        radius: f32,
        /// The other end of the axis, in the node's frame.
        tail: Vec3,
    },
}

/// A collider: a shape fixed to a node.
#[derive(Clone, Debug, PartialEq, Reflect)]
pub struct Collider {
    /// The node the shape is fixed to.
    pub node: usize,
    /// The shape.
    pub shape: ColliderShape,
}

/// Colliders that a spring is tested against together.
#[derive(Clone, Debug, PartialEq, Reflect)]
pub struct ColliderGroup {
    /// The group's name, if the file gives one.
    pub name: Option<String>,
    /// Indices into the extension's `colliders`.
    pub colliders: Vec<usize>,
}

/// A node of a chain, with the settings of the pair it heads.
#[derive(Clone, Debug, PartialEq, Reflect)]
pub struct Joint {
    /// The node.
    pub node: usize,
    /// The radius of the tail's sphere against colliders, in metres.
    pub hit_radius: f32,
    /// The pull back to the rest pose, in metres per second.
    pub stiffness: f32,
    /// The gravity's strength, in metres per second.
    pub gravity_power: f32,
    /// The gravity's direction (not normalised: the specification multiplies it as given).
    pub gravity_dir: Vec3,
    /// The share of the last step's movement that is lost, 0 to 1.
    pub drag_force: f32,
}

/// A chain of joints, each an ancestor of the next.
#[derive(Clone, Debug, PartialEq, Reflect)]
pub struct Spring {
    /// The spring's name, if the file gives one.
    pub name: Option<String>,
    /// The chain; the last joint is only a tail.
    pub joints: Vec<Joint>,
    /// Indices into the extension's `colliderGroups`.
    pub collider_groups: Vec<usize>,
    /// The node whose frame the inertia is measured in, if any.
    pub center: Option<usize>,
}

/// The whole extension.
#[derive(Clone, Debug, Default, PartialEq, Reflect)]
pub struct SpringBoneData {
    /// `colliders`.
    pub colliders: Vec<Collider>,
    /// `colliderGroups`.
    pub collider_groups: Vec<ColliderGroup>,
    /// `springs`.
    pub springs: Vec<Spring>,
}

impl SpringBoneData {
    /// Read the object found at a glTF file's `extensions.VRMC_springBone`.
    pub fn from_extension(extension: &Value) -> Result<Self, SpringBoneError> {
        let version = extension.get("specVersion");
        if version.and_then(Value::as_str) != Some(SPEC_VERSION) {
            let shown = version.map_or_else(|| "missing".to_string(), Value::to_string);
            return Err(SpringBoneError::new(
                "specVersion",
                shown,
                format!("only \"{SPEC_VERSION}\" is supported"),
            ));
        }
        let colliders = items(extension, "colliders", "colliders")?
            .enumerate()
            .map(|(i, c)| read_collider(&format!("colliders[{i}]"), c))
            .collect::<Result<Vec<_>, _>>()?;
        let collider_groups = items(extension, "colliderGroups", "colliderGroups")?
            .enumerate()
            .map(|(i, g)| read_group(&format!("colliderGroups[{i}]"), g))
            .collect::<Result<Vec<_>, _>>()?;
        let springs = items(extension, "springs", "springs")?
            .enumerate()
            .map(|(i, s)| read_spring(&format!("springs[{i}]"), s))
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Self { colliders, collider_groups, springs })
    }
}

fn items<'a>(
    parent: &'a Value,
    key: &str,
    field: &str,
) -> Result<impl Iterator<Item = &'a Value> + use<'a>, SpringBoneError> {
    match parent.get(key) {
        None => Ok([].iter()),
        Some(Value::Array(array)) => Ok(array.iter()),
        Some(other) => Err(SpringBoneError::new(field, other, "it must be an array")),
    }
}

fn read_index(field: &str, value: Option<&Value>) -> Result<usize, SpringBoneError> {
    let shown = value.map_or_else(|| "missing".to_string(), Value::to_string);
    value
        .and_then(Value::as_u64)
        .and_then(|n| usize::try_from(n).ok())
        .ok_or_else(|| SpringBoneError::new(field, shown, "it must be a non-negative integer index"))
}

fn read_number(
    field: &str,
    value: Option<&Value>,
    default: f32,
    min: f32,
    max: f32,
) -> Result<f32, SpringBoneError> {
    let Some(value) = value else { return Ok(default) };
    let number = value.as_f64().map(|n| n as f32).filter(|n| n.is_finite() && (min..=max).contains(n));
    number.ok_or_else(|| {
        let upper = if max.is_finite() { format!(" and at most {max}") } else { String::new() };
        SpringBoneError::new(field, value, format!("it must be a number of at least {min}{upper}"))
    })
}

fn read_vec3(field: &str, value: Option<&Value>, default: Vec3) -> Result<Vec3, SpringBoneError> {
    let Some(value) = value else { return Ok(default) };
    let numbers: Option<Vec<f32>> = value
        .as_array()
        .filter(|a| a.len() == 3)
        .and_then(|a| a.iter().map(|n| n.as_f64().map(|n| n as f32).filter(|n| n.is_finite())).collect());
    match numbers.as_deref() {
        Some(&[x, y, z]) => Ok(Vec3::new(x, y, z)),
        _ => Err(SpringBoneError::new(field, value, "it must be 3 finite numbers")),
    }
}

fn read_collider(field: &str, value: &Value) -> Result<Collider, SpringBoneError> {
    let node = read_index(&format!("{field}.node"), value.get("node"))?;
    let shape = value.get("shape").filter(|s| s.is_object());
    let shape = shape
        .ok_or_else(|| SpringBoneError::new(format!("{field}.shape"), "missing", "it must be an object"))?;
    let (sphere, capsule) = (shape.get("sphere"), shape.get("capsule"));
    let read = |name: &str, body: &Value| -> Result<(Vec3, f32), SpringBoneError> {
        let offset = read_vec3(&format!("{field}.shape.{name}.offset"), body.get("offset"), Vec3::ZERO)?;
        let radius = read_number(
            &format!("{field}.shape.{name}.radius"),
            body.get("radius"),
            0.0,
            0.0,
            f32::INFINITY,
        )?;
        Ok((offset, radius))
    };
    let shape = match (sphere, capsule) {
        (Some(body), None) => {
            let (offset, radius) = read("sphere", body)?;
            ColliderShape::Sphere { offset, radius }
        }
        (None, Some(body)) => {
            let (offset, radius) = read("capsule", body)?;
            let tail = read_vec3(&format!("{field}.shape.capsule.tail"), body.get("tail"), Vec3::ZERO)?;
            ColliderShape::Capsule { offset, radius, tail }
        }
        _ => {
            return Err(SpringBoneError::new(
                format!("{field}.shape"),
                shape,
                "it must hold exactly one of sphere and capsule",
            ));
        }
    };
    Ok(Collider { node, shape })
}

fn read_group(field: &str, value: &Value) -> Result<ColliderGroup, SpringBoneError> {
    let colliders = items(value, "colliders", &format!("{field}.colliders"))?
        .enumerate()
        .map(|(i, c)| read_index(&format!("{field}.colliders[{i}]"), Some(c)))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(ColliderGroup { name: value.get("name").and_then(Value::as_str).map(str::to_owned), colliders })
}

fn read_spring(field: &str, value: &Value) -> Result<Spring, SpringBoneError> {
    let joints = items(value, "joints", &format!("{field}.joints"))?
        .enumerate()
        .map(|(i, j)| read_joint(&format!("{field}.joints[{i}]"), j))
        .collect::<Result<Vec<_>, _>>()?;
    let collider_groups = items(value, "colliderGroups", &format!("{field}.colliderGroups"))?
        .enumerate()
        .map(|(i, g)| read_index(&format!("{field}.colliderGroups[{i}]"), Some(g)))
        .collect::<Result<Vec<_>, _>>()?;
    let center = value.get("center").map(|c| read_index(&format!("{field}.center"), Some(c))).transpose()?;
    Ok(Spring {
        name: value.get("name").and_then(Value::as_str).map(str::to_owned),
        joints,
        collider_groups,
        center,
    })
}

fn read_joint(field: &str, value: &Value) -> Result<Joint, SpringBoneError> {
    let number = |key: &str, default: f32, max: f32| {
        read_number(&format!("{field}.{key}"), value.get(key), default, 0.0, max)
    };
    Ok(Joint {
        node: read_index(&format!("{field}.node"), value.get("node"))?,
        hit_radius: number("hitRadius", DEFAULT_HIT_RADIUS_M, f32::INFINITY)?,
        stiffness: number("stiffness", DEFAULT_STIFFNESS_MPS, f32::INFINITY)?,
        gravity_power: number("gravityPower", DEFAULT_GRAVITY_POWER_MPS, f32::INFINITY)?,
        gravity_dir: read_vec3(&format!("{field}.gravityDir"), value.get("gravityDir"), DEFAULT_GRAVITY_DIR)?,
        drag_force: number("dragForce", DEFAULT_DRAG_FORCE, 1.0)?,
    })
}
