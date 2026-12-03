//! The glTF hook: reads `VRMC_springBone` while Bevy loads a file and marks what the runtime needs.
//!
//! Bevy 0.20's [`GltfExtensionHandler`] is called for the file's root, for each node as its entity is built, and
//! when each scene is complete. The handler reads the extension at the root and checks it against the node tree,
//! marks every node the springs read or move with [`SpringBoneNode`], and puts a [`SpringBones`] component on each
//! scene's root entity. A file that breaks the specification is logged with the field, the value and what would
//! be accepted, and loads as if it had no springs: a handler cannot fail a load.

use bevy::asset::LoadContext;
use bevy::ecs::world::{EntityWorldMut, World};
use bevy::gltf::extensions::{ErasedGltfExtensionHandler, GltfExtensionHandler};
use bevy::gltf::{GltfLoaderSettings, gltf};
use bevy::log::error;
use bevy::math::{Quat, Vec3};

use crate::model::{EXTENSION_NAME, RestNode, SpringBoneData};
use crate::rig::SpringRig;
use crate::runtime::{SpringBoneNode, SpringBones};

#[derive(Clone)]
struct Loaded {
    nodes: Vec<RestNode>,
    data: SpringBoneData,
    /// Sorted node indices the springs read or move.
    referenced: Vec<usize>,
}

/// The glTF extension handler of this crate. [`SpringBonePlugin`](crate::SpringBonePlugin) registers it; it holds
/// the state of one load and Bevy clones it for each.
#[derive(Clone, Default)]
pub struct SpringBoneGltfHandler {
    loaded: Option<Loaded>,
    /// The referenced nodes seen in the scene being built.
    seen: Vec<usize>,
}

/// The file's node tree: each node's parent and rest transform.
fn rest_nodes(document: &gltf::Document) -> Vec<RestNode> {
    let mut nodes: Vec<RestNode> = document
        .nodes()
        .map(|node| {
            let (translation, rotation, scale) = node.transform().decomposed();
            RestNode {
                parent: None,
                translation: Vec3::from_array(translation),
                rotation: Quat::from_array(rotation),
                scale: Vec3::from_array(scale),
            }
        })
        .collect();
    for node in document.nodes() {
        for child in node.children() {
            nodes[child.index()].parent = Some(node.index());
        }
    }
    nodes
}

impl GltfExtensionHandler for SpringBoneGltfHandler {
    fn dyn_clone(&self) -> Box<dyn ErasedGltfExtensionHandler> {
        Box::new(self.clone())
    }

    fn on_root(
        &mut self,
        load_context: &mut LoadContext<'_>,
        gltf: &gltf::Gltf,
        _settings: &GltfLoaderSettings,
    ) {
        self.loaded = None;
        let Some(extension) = gltf.extension_value(EXTENSION_NAME) else { return };
        let nodes = rest_nodes(gltf);
        let loaded = SpringBoneData::from_extension(extension).and_then(|data| {
            let referenced = SpringRig::new(&nodes, &data)?.referenced_nodes().to_vec();
            Ok(Loaded { nodes: nodes.clone(), data, referenced })
        });
        match loaded {
            Ok(loaded) => self.loaded = Some(loaded),
            Err(refusal) => error!("{}: {EXTENSION_NAME} is ignored: {refusal}", load_context.path()),
        }
    }

    fn on_gltf_node(
        &mut self,
        _load_context: &mut LoadContext<'_>,
        gltf_node: &gltf::Node,
        entity: &mut EntityWorldMut,
    ) {
        let Some(loaded) = &self.loaded else { return };
        if loaded.referenced.binary_search(&gltf_node.index()).is_ok() {
            self.seen.push(gltf_node.index());
            entity.insert(SpringBoneNode(gltf_node.index()));
        }
    }

    fn on_scene_completed(
        &mut self,
        _load_context: &mut LoadContext<'_>,
        _scene: &gltf::Scene,
        world_root_id: bevy::ecs::entity::Entity,
        scene_world: &mut World,
    ) {
        let seen = core::mem::take(&mut self.seen);
        let Some(loaded) = &self.loaded else { return };
        // A file with several scenes marks nodes in each; only a scene holding every node the springs need gets them.
        if loaded.referenced.iter().all(|node| seen.contains(node)) {
            scene_world
                .entity_mut(world_root_id)
                .insert(SpringBones { nodes: loaded.nodes.clone(), data: loaded.data.clone() });
        }
    }
}
