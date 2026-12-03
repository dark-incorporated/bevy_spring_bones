//! The runtime: components, the plugin and the systems that run the step on a spawned glTF scene.
//!
//! Each frame, after animation and before transform propagation, every [`SpringBoneRuntime`] reads the world
//! transforms of the nodes its chains hang from and are pushed by, walking each one's ancestors' local
//! [`Transform`]s (the [`GlobalTransform`](bevy::transform::components::GlobalTransform) is still last frame's),
//! steps the simulation, and writes each head's new rotation to its [`Transform`].

use bevy::app::{AnimationSystems, App, Plugin, PostUpdate};
use bevy::ecs::component::Component;
use bevy::ecs::entity::Entity;
use bevy::ecs::hierarchy::{ChildOf, Children};
use bevy::ecs::prelude::{Commands, IntoScheduleConfigs, Query, Res, SystemSet, With, Without};
use bevy::ecs::reflect::ReflectComponent;
use bevy::gltf::extensions::GltfExtensionHandlers;
use bevy::log::{error, warn_once};
use bevy::math::Vec3;
use bevy::reflect::Reflect;
use bevy::time::Time;
use bevy::transform::TransformSystems;
use bevy::transform::components::Transform;

use crate::gltf::SpringBoneGltfHandler;
use crate::model::{RestNode, SpringBoneData};
use crate::rig::{SCALE_TOLERANCE, SpringRig};
use crate::step::{Pose, Rigid, Simulation, StepOutput};

/// On a node entity the springs read or move: its index in the glTF file's `nodes`.
#[derive(Component, Reflect, Clone, Debug, PartialEq, Eq)]
#[reflect(Component)]
pub struct SpringBoneNode(pub usize);

/// On a glTF scene's root entity: the file's springs and its node tree, as the loader read them.
#[derive(Component, Reflect, Clone, Debug, PartialEq)]
#[reflect(Component)]
pub struct SpringBones {
    /// Every node's parent and rest transform, indexed as the file indexes its nodes.
    pub nodes: Vec<RestNode>,
    /// The extension's colliders, groups and springs.
    pub data: SpringBoneData,
}

/// On a scene root with [`SpringBones`]: the simulation and the entities it moves, built the first time the
/// scene's nodes are in the world.
#[derive(Component)]
pub struct SpringBoneRuntime {
    simulation: Simulation,
    /// `entities[node]` is the entity of glTF node `node`, for each node the rig references.
    entities: Vec<Option<Entity>>,
    driven_nodes: Vec<usize>,
    driven_worlds: Vec<Rigid>,
    heads: Vec<Entity>,
}

impl SpringBoneRuntime {
    /// The latest step's result, or an empty one before the first.
    pub fn output(&self) -> &StepOutput {
        self.simulation.output()
    }
}

/// On a scene root whose springs could not be built, so that they are not tried every frame.
#[derive(Component)]
pub struct SpringBonesRejected;

/// How long each step is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpringBoneTimestep {
    /// The frame's own delta time, as UniVRM steps. A frame of no time does not step.
    Delta,
    /// This many seconds every frame, whatever the frame took: a replay of a recorded clip is exact.
    Fixed(f32),
}

/// The plugin's settings, as a resource.
#[derive(bevy::ecs::resource::Resource, Clone, Copy, Debug, PartialEq)]
pub struct SpringBoneSettings {
    /// How long each step is.
    pub timestep: SpringBoneTimestep,
}

/// The systems of this crate, for ordering against your own.
#[derive(SystemSet, Clone, Debug, PartialEq, Eq, Hash)]
pub enum SpringBoneSystems {
    /// Builds a [`SpringBoneRuntime`] for each new scene with [`SpringBones`].
    Build,
    /// Steps the springs and writes their rotations.
    Step,
}

/// Spring bones for glTF scenes: registers the glTF hook and the systems.
///
/// Add it after [`GltfPlugin`](bevy::gltf::GltfPlugin), or before: the handler list is created by whichever
/// comes first.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringBonePlugin {
    /// How long each step is.
    pub timestep: SpringBoneTimestep,
}

impl Default for SpringBonePlugin {
    fn default() -> Self {
        Self { timestep: SpringBoneTimestep::Delta }
    }
}

impl Plugin for SpringBonePlugin {
    fn build(&self, app: &mut App) {
        if let SpringBoneTimestep::Fixed(dt) = self.timestep {
            assert!(
                dt.is_finite() && dt > 0.0,
                "SpringBonePlugin timestep Fixed({dt}) is refused: it must be a positive, finite number of seconds"
            );
        }
        app.init_resource::<GltfExtensionHandlers>();
        #[cfg(target_family = "wasm")]
        bevy::tasks::block_on(async {
            app.world_mut()
                .resource_mut::<GltfExtensionHandlers>()
                .0
                .write()
                .await
                .push(Box::new(SpringBoneGltfHandler::default()))
        });
        #[cfg(not(target_family = "wasm"))]
        app.world_mut()
            .resource_mut::<GltfExtensionHandlers>()
            .0
            .write_blocking()
            .push(Box::new(SpringBoneGltfHandler::default()));
        app.register_type::<SpringBoneNode>()
            .register_type::<SpringBones>()
            .insert_resource(SpringBoneSettings { timestep: self.timestep })
            .configure_sets(
                PostUpdate,
                (SpringBoneSystems::Build, SpringBoneSystems::Step)
                    .chain()
                    .after(AnimationSystems)
                    .before(TransformSystems::Propagate),
            )
            .add_systems(
                PostUpdate,
                (
                    build_runtimes.in_set(SpringBoneSystems::Build),
                    step_runtimes.in_set(SpringBoneSystems::Step),
                ),
            );
    }
}

/// A scene root whose springs have not been built, and have not been refused.
type Unbuilt = (Without<SpringBoneRuntime>, Without<SpringBonesRejected>);

type Transforms<'w, 's> = Query<'w, 's, (&'static mut Transform, Option<&'static ChildOf>)>;

/// The world transform of `entity` from its ancestors' local transforms, and its accumulated scale.
fn world_of(entity: Entity, transforms: &Transforms) -> Option<(Rigid, Vec3)> {
    let (local, parent) = transforms.get(entity).ok()?;
    let (above, above_scale) = match parent {
        Some(parent) => world_of(parent.parent(), transforms)?,
        None => (Rigid::IDENTITY, Vec3::ONE),
    };
    let rigid = Rigid {
        rotation: above.rotation * local.rotation,
        translation: above.translation + crate::step::rotate(above.rotation, above_scale * local.translation),
    };
    Some((rigid, above_scale * local.scale))
}

struct DrivenPose<'a> {
    nodes: &'a [usize],
    worlds: &'a [Rigid],
}

impl Pose for DrivenPose<'_> {
    fn world(&self, node: usize) -> Rigid {
        match self.nodes.binary_search(&node) {
            Ok(slot) => self.worlds[slot],
            Err(_) => {
                debug_assert!(false, "the step asked for node {node}, which the rig does not list as driven");
                Rigid::IDENTITY
            }
        }
    }
}

fn driven_worlds(
    nodes: &[usize],
    entities: &[Option<Entity>],
    transforms: &Transforms,
    out: &mut Vec<Rigid>,
) -> Result<(), String> {
    out.clear();
    for &node in nodes {
        let entity =
            entities.get(node).copied().flatten().ok_or_else(|| format!("node {node} has no entity"))?;
        let (rigid, scale) =
            world_of(entity, transforms).ok_or_else(|| format!("node {node} has no Transform"))?;
        if (scale - Vec3::ONE).abs().max_element() > SCALE_TOLERANCE {
            return Err(format!(
                "node {node} is scaled {scale}: the step is evaluated in rigid world units, so a scaled character does not sway"
            ));
        }
        out.push(rigid);
    }
    Ok(())
}

fn build_runtimes(
    mut commands: Commands,
    roots: Query<(Entity, &SpringBones), Unbuilt>,
    children: Query<&Children>,
    markers: Query<&SpringBoneNode>,
    transforms: Transforms,
) {
    for (root, bones) in &roots {
        let built = (|| -> Result<SpringBoneRuntime, String> {
            let rig = SpringRig::new(&bones.nodes, &bones.data).map_err(|e| e.to_string())?;
            let mut entities = vec![None; bones.nodes.len()];
            for entity in children.iter_descendants(root) {
                if let Ok(SpringBoneNode(node)) = markers.get(entity) {
                    entities[*node] = Some(entity);
                }
            }
            let driven_nodes = rig.driven_nodes().to_vec();
            let mut driven_worlds_now = Vec::with_capacity(driven_nodes.len());
            driven_worlds(&driven_nodes, &entities, &transforms, &mut driven_worlds_now)?;
            let mut heads = Vec::new();
            for chain_head in rig.head_nodes() {
                let entity = entities
                    .get(chain_head)
                    .copied()
                    .flatten()
                    .ok_or_else(|| format!("node {chain_head} has no entity"))?;
                heads.push(entity);
            }
            let simulation =
                Simulation::new(rig, &DrivenPose { nodes: &driven_nodes, worlds: &driven_worlds_now });
            Ok(SpringBoneRuntime {
                simulation,
                entities,
                driven_nodes,
                driven_worlds: driven_worlds_now,
                heads,
            })
        })();
        match built {
            Ok(runtime) => {
                commands.entity(root).insert(runtime);
            }
            Err(refusal) => {
                error!("spring bones on {root}: {refusal}");
                commands.entity(root).insert(SpringBonesRejected);
            }
        }
    }
}

fn step_runtimes(
    time: Res<Time>,
    settings: Res<SpringBoneSettings>,
    mut runtimes: Query<(Entity, &mut SpringBoneRuntime), With<SpringBones>>,
    mut transforms: Transforms,
) {
    let dt = match settings.timestep {
        SpringBoneTimestep::Delta => time.delta_secs(),
        SpringBoneTimestep::Fixed(dt) => dt,
    };
    if dt <= 0.0 {
        return;
    }
    for (root, mut runtime) in &mut runtimes {
        let SpringBoneRuntime { simulation, entities, driven_nodes, driven_worlds: worlds, heads } =
            &mut *runtime;
        if let Err(refusal) = driven_worlds(driven_nodes, entities, &transforms, worlds) {
            warn_once!("spring bones on {root} do not step: {refusal}");
            continue;
        }
        let output = simulation.step(&DrivenPose { nodes: driven_nodes, worlds }, dt);
        for (entity, rotation) in heads.iter().zip(&output.rotations) {
            if let Ok((mut transform, _)) = transforms.get_mut(*entity) {
                transform.rotation = *rotation;
            }
        }
    }
}
