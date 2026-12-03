//! The plugin on a real `App`: a tiny glTF with a cape chain and a leg capsule is loaded through Bevy's glTF
//! hook, spawned as a scene, animated by a system that moves the body and the leg, and the rotations the plugin
//! writes are compared with a plain [`Simulation`] fed the same poses.
//!
//! Both sides are 32-bit and see the same inputs; they differ only in the order Bevy composes a transform's
//! ancestors against how `Rigid` is composed here, a few units in the last place per frame, so the comparison
//! allows `ROTATION_TOL_RAD` (1e-4, a tenth of the golden files' tolerance for a 0.1 m bone).

#![allow(clippy::unwrap_used, clippy::expect_used)]

use core::time::Duration;

use bevy::app::App;
use bevy::asset::{AssetPlugin, AssetServer};
use bevy::ecs::name::Name;
use bevy::ecs::prelude::{Commands, Entity, Query, Res, ResMut, Resource, With};
use bevy::gltf::{GltfAssetLabel, GltfPlugin};
use bevy::math::{Quat, Vec3};
use bevy::prelude::{MinimalPlugins, Update};
use bevy::transform::TransformPlugin;
use bevy::transform::components::Transform;
use bevy::world_serialization::{WorldAssetRoot, WorldSerializationPlugin};
use bevy_spring_bones::{
    ColliderShape, Rigid, Simulation, SpringBoneNode, SpringBonePlugin, SpringBoneRuntime,
    SpringBoneTimestep, SpringBones, SpringRig,
};

/// The most a head's rotation may differ from a plain replay of the same poses, in radians.
const ROTATION_TOL_RAD: f32 = 1.0e-4;
const STEP_S: f32 = 1.0 / 60.0;
/// How many frames to compare once the runtime exists.
const COMPARED_FRAMES: u32 = 90;
/// The frames to wait for the glTF to load before giving up.
const LOAD_FRAMES_MAX: u32 = 3000;

#[derive(Resource, Default)]
struct Frame(u32);

fn body_local(frame: u32) -> (Vec3, Quat) {
    let t = frame as f32 * STEP_S;
    (
        Vec3::new(
            0.08 * (core::f32::consts::TAU * 1.1 * t).sin(),
            1.0 + 0.02 * (core::f32::consts::TAU * 1.6 * t).sin(),
            0.0,
        ),
        Quat::IDENTITY,
    )
}

fn leg_local(frame: u32) -> (Vec3, Quat) {
    let t = frame as f32 * STEP_S;
    (Vec3::new(0.0, -0.25, 0.05), Quat::from_rotation_x(0.9 * (core::f32::consts::TAU * 0.8 * t).sin()))
}

fn animate(mut frame: ResMut<Frame>, mut nodes: Query<(&Name, &mut Transform)>) {
    for (name, mut transform) in &mut nodes {
        let (translation, rotation) = match name.as_str() {
            "body" => body_local(frame.0),
            "leg" => leg_local(frame.0),
            _ => continue,
        };
        transform.translation = translation;
        transform.rotation = rotation;
    }
    frame.0 += 1;
}

fn spawn(mut commands: Commands, assets: Res<AssetServer>, file: Res<ModelFile>) {
    commands.spawn(WorldAssetRoot(assets.load(GltfAssetLabel::Scene(0).from_asset(file.0))));
}

#[derive(Resource)]
struct ModelFile(&'static str);

fn app_with(file: &'static str) -> App {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        AssetPlugin {
            file_path: format!("{}/tests/assets", env!("CARGO_MANIFEST_DIR")),
            ..Default::default()
        },
        GltfPlugin::default(),
        WorldSerializationPlugin,
        SpringBonePlugin { timestep: SpringBoneTimestep::Fixed(STEP_S) },
    ))
    .init_resource::<Frame>()
    .insert_resource(ModelFile(file))
    .add_systems(bevy::prelude::Startup, spawn)
    .add_systems(Update, animate);
    app.finish();
    app.cleanup();
    app
}

fn update_until(app: &mut App, mut done: impl FnMut(&mut App) -> bool) -> bool {
    for _ in 0..LOAD_FRAMES_MAX {
        app.update();
        if done(app) {
            return true;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    false
}

fn angle_between(a: Quat, b: Quat) -> f32 {
    2.0 * (a * b.conjugate()).xyz().length().atan2((a * b.conjugate()).w.abs())
}

fn with_runtime(app: &mut App) -> bool {
    app.world_mut().query_filtered::<Entity, With<SpringBoneRuntime>>().iter(app.world()).next().is_some()
}

#[test]
fn a_loaded_chain_sways_exactly_as_the_plain_step_does() {
    let mut app = app_with("spring_chain.gltf");
    assert!(update_until(&mut app, with_runtime), "the scene never got a SpringBoneRuntime");
    let first_frame = app.world().resource::<Frame>().0 - 1;

    let world = app.world_mut();
    let (root, bones) = world.query::<(Entity, &SpringBones)>().single(world).unwrap();
    let bones = bones.clone();
    let head_entities: Vec<Entity> = {
        let mut markers = world.query::<(Entity, &SpringBoneNode)>();
        [1_usize, 2]
            .iter()
            .map(|&node| markers.iter(world).find(|(_, marker)| marker.0 == node).unwrap().0)
            .collect()
    };
    assert_eq!(bones.data.springs.len(), 1);
    assert_eq!(bones.data.springs[0].joints.iter().map(|j| j.node).collect::<Vec<_>>(), [1, 2, 3]);
    assert!(matches!(bones.data.colliders[0].shape, ColliderShape::Capsule { radius, .. } if radius == 0.08));
    let _ = root;

    let rig = SpringRig::new(&bones.nodes, &bones.data).unwrap();
    assert_eq!(rig.driven_nodes(), [0, 4]);
    let pose = |frame: u32| {
        move |node: usize| {
            let (body_t, body_q) = body_local(frame);
            let body = Rigid { rotation: body_q, translation: body_t };
            match node {
                0 => body,
                4 => {
                    let (leg_t, leg_q) = leg_local(frame);
                    Rigid { rotation: body.rotation * leg_q, translation: body.point(leg_t) }
                }
                other => panic!("the step asked for node {other}"),
            }
        }
    };
    let mut replay = Simulation::new(rig, &pose(first_frame));

    let mut rest = [Quat::IDENTITY; 2];
    let (mut worst, mut contacts, mut swing) = (0.0_f32, 0, 0.0_f32);
    for n in 0..COMPARED_FRAMES {
        let frame = first_frame + n;
        let expected = replay.step(&pose(frame), STEP_S).clone();
        if n > 0 {
            app.update();
        }
        for (h, entity) in head_entities.iter().enumerate() {
            let got = app.world().get::<Transform>(*entity).unwrap().rotation;
            if n == 0 {
                rest[h] = bones.nodes[h + 1].rotation;
            }
            worst = worst.max(angle_between(got, expected.rotations[h]));
            swing = swing.max(angle_between(got, rest[h]));
        }
        contacts += expected.contacts.iter().sum::<u32>();
    }
    println!(
        "max rotation deviation from the plain step {worst:.3e} rad (tolerance {ROTATION_TOL_RAD:e}); swing {swing:.3} rad; {contacts} contacts"
    );
    assert!(worst < ROTATION_TOL_RAD, "the plugin and the plain step differ by {worst:e} rad");
    assert!(swing > 0.1, "the chain never swayed: {swing} rad");
    assert!(contacts > 0, "the leg never touched the cape, so the collider path went untested");
}

#[test]
fn a_file_that_breaks_the_specification_loads_without_springs() {
    let mut app = app_with("spring_chain_refused.gltf");
    // The scene spawns once its root has the file's node entities.
    let spawned = update_until(&mut app, |app| {
        app.world_mut().query::<&Name>().iter(app.world()).any(|name| name.as_str() == "cape_0")
    });
    assert!(spawned, "the scene never spawned");
    app.update();
    assert_eq!(app.world_mut().query::<&SpringBones>().iter(app.world()).count(), 0);
    assert_eq!(app.world_mut().query::<&SpringBoneNode>().iter(app.world()).count(), 0);
}

#[test]
#[should_panic(expected = "Fixed(0) is refused")]
fn a_timestep_of_no_time_is_refused_by_name() {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, AssetPlugin::default(), GltfPlugin::default()))
        .add_plugins(SpringBonePlugin { timestep: SpringBoneTimestep::Fixed(0.0) });
}
