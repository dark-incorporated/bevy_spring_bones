//! The step's behaviour without a golden file, and the refusals of the data model and the rig.

#![allow(clippy::unwrap_used, clippy::expect_used)]

use bevy::gltf::gltf::json::Value;
use bevy::gltf::gltf::json::deserialize::from_str;
use bevy::math::{Quat, Vec3};
use bevy_spring_bones::{
    Collider, ColliderGroup, ColliderShape, Joint, RestNode, Rigid, Simulation, Spring, SpringBoneData,
    SpringBoneError, SpringRig, collide_capsule, collide_sphere,
};

const DT_S: f32 = 1.0 / 60.0;

fn joint(node: usize, stiffness: f32, drag: f32) -> Joint {
    Joint { node, hit_radius: 0.0, stiffness, gravity_power: 0.0, gravity_dir: Vec3::NEG_Y, drag_force: drag }
}

fn spring(joints: Vec<Joint>, center: Option<usize>) -> Spring {
    Spring { name: None, joints, collider_groups: vec![], center }
}

/// A body at the origin (node 0, driven) and a chain of one pair hanging 0.2 m below it.
fn hanging(stiffness: f32, drag: f32, center: Option<usize>) -> SpringRig {
    let nodes = [
        RestNode::new(None, Vec3::ZERO, Quat::IDENTITY),
        RestNode::new(Some(0), Vec3::ZERO, Quat::IDENTITY),
        RestNode::new(Some(1), Vec3::new(0.0, -0.2, 0.0), Quat::IDENTITY),
    ];
    let data = SpringBoneData {
        springs: vec![spring(vec![joint(1, stiffness, drag), joint(2, 0.0, 0.0)], center)],
        ..Default::default()
    };
    SpringRig::new(&nodes, &data).unwrap()
}

fn body_at(x: f32) -> impl Fn(usize) -> Rigid {
    move |_| Rigid { rotation: Quat::IDENTITY, translation: Vec3::new(x, 0.0, 0.0) }
}

#[test]
fn a_sphere_pushes_a_tail_out_to_the_sum_of_the_radii() {
    let pushed = collide_sphere(Vec3::ZERO, 0.12, Vec3::new(0.05, 0.0, 0.0)).unwrap();
    assert!((pushed - Vec3::new(0.12, 0.0, 0.0)).length() < 1e-6);
    assert!(collide_sphere(Vec3::ZERO, 0.12, Vec3::new(0.2, 0.0, 0.0)).is_none());
}

#[test]
fn a_capsule_pushes_from_the_nearest_point_of_its_axis() {
    let (head, end, radius) = (Vec3::ZERO, Vec3::Y, 0.12);
    let near = |tail: Vec3, want: Vec3| {
        let pushed = collide_capsule(head, end, radius, tail).unwrap();
        assert!((pushed - want).length() < 1e-6, "{pushed} is not {want}");
    };
    near(Vec3::new(0.05, 0.5, 0.0), Vec3::new(0.12, 0.5, 0.0));
    near(Vec3::new(0.0, 1.05, 0.0), Vec3::new(0.0, 1.12, 0.0));
    near(Vec3::new(0.0, -0.03, 0.0), Vec3::new(0.0, -0.12, 0.0));
    assert!(collide_capsule(head, end, radius, Vec3::new(0.3, 0.5, 0.0)).is_none());
    // a capsule of no length is a sphere
    let ball = collide_capsule(head, head, radius, Vec3::new(0.05, 0.0, 0.0)).unwrap();
    assert!((ball - Vec3::new(0.12, 0.0, 0.0)).length() < 1e-6);
}

#[test]
fn stiffness_returns_a_chain_to_rest_and_none_leaves_it_displaced() {
    let final_offset = |stiffness: f32| {
        let mut simulation = Simulation::new(hanging(stiffness, 0.3, None), &body_at(0.15));
        let mut tail = Vec3::ZERO;
        for frame in 0..500 {
            // a kick: the body slides 0.15 m over 20 frames, then stands still
            let x = if frame < 20 { 0.15 * (1.0 - frame as f32 / 20.0) } else { 0.0 };
            tail = simulation.step(&body_at(x), DT_S).tails[0];
        }
        (tail - Vec3::new(0.0, -0.2, 0.0)).length()
    };
    assert!(final_offset(4.0) < 1e-3);
    assert!(final_offset(0.0) > 0.05);
}

#[test]
fn a_centre_takes_the_bodys_translation_out_of_the_inertia() {
    let drift = |center: Option<usize>| {
        let mut simulation = Simulation::new(hanging(0.0, 0.2, center), &body_at(0.0));
        let mut worst = 0.0_f32;
        for frame in 0..90 {
            let x = if frame < 30 { 0.0 } else { 0.033 * (frame - 30) as f32 };
            let tail = simulation.step(&body_at(x), DT_S).tails[0];
            worst = worst.max((tail - Vec3::new(x, -0.2, 0.0)).length());
        }
        worst
    };
    assert!(drift(Some(0)) < 1e-5, "the tail rides along rigidly in the body's space");
    assert!(drift(None) > 0.05, "in world space it lags behind and swings");
}

#[test]
fn a_collider_holds_a_driven_tail_at_hit_radius_plus_radius() {
    // The tail is pulled toward the inside of a sphere by its stiffness and pushed back out by the sphere;
    // the length constraint after each push leaves it inside by at most (the step's pull)^2 / 2L = 4.6e-4 m.
    let nodes = [
        RestNode::new(None, Vec3::ZERO, Quat::IDENTITY),
        RestNode::new(Some(0), Vec3::ZERO, Quat::IDENTITY),
        RestNode::new(Some(1), Vec3::new(0.0, -0.3, 0.0), Quat::IDENTITY),
        RestNode::new(None, Vec3::ZERO, Quat::IDENTITY),
    ];
    let centre = Vec3::new(0.03, -0.3, 0.0);
    let data = SpringBoneData {
        colliders: vec![Collider { node: 3, shape: ColliderShape::Sphere { offset: centre, radius: 0.1 } }],
        collider_groups: vec![ColliderGroup { name: None, colliders: vec![0] }],
        springs: vec![Spring {
            name: None,
            joints: vec![Joint { hit_radius: 0.02, ..joint(1, 1.0, 0.5) }, joint(2, 0.0, 0.0)],
            collider_groups: vec![0],
            center: None,
        }],
    };
    let rig = SpringRig::new(&nodes, &data).unwrap();
    assert_eq!(rig.driven_nodes(), [0, 3]);
    let still = |_: usize| Rigid::IDENTITY;
    let mut simulation = Simulation::new(rig, &still);
    let mut last = None;
    for _ in 0..600 {
        last = Some(simulation.step(&still, DT_S).clone());
    }
    let last = last.unwrap();
    assert_eq!(last.contacts[0], 1);
    assert!(((last.tails[0] - centre).length() - 0.12).abs() < 5e-4);
}

fn extension(joint: &str) -> Value {
    from_str(&format!(r#"{{"specVersion":"1.0","springs":[{{"joints":[{joint},{{"node":2}}]}}]}}"#)).unwrap()
}

fn refused(result: Result<SpringBoneData, SpringBoneError>, field: &str, value: &str) {
    let error = result.unwrap_err();
    assert_eq!((error.field.as_str(), error.value.as_str()), (field, value), "{error}");
}

#[test]
fn a_value_out_of_range_is_refused_with_its_field_and_value() {
    refused(
        SpringBoneData::from_extension(&extension(r#"{"node":1,"stiffness":-1}"#)),
        "springs[0].joints[0].stiffness",
        "-1",
    );
    refused(
        SpringBoneData::from_extension(&extension(r#"{"node":1,"dragForce":1.5}"#)),
        "springs[0].joints[0].dragForce",
        "1.5",
    );
    refused(
        SpringBoneData::from_extension(&extension(r#"{"node":1,"hitRadius":-0.01}"#)),
        "springs[0].joints[0].hitRadius",
        "-0.01",
    );
    refused(SpringBoneData::from_extension(&extension(r#"{"node":-3}"#)), "springs[0].joints[0].node", "-3");
    refused(
        SpringBoneData::from_extension(&extension(r#"{"node":1,"gravityDir":[0,1]}"#)),
        "springs[0].joints[0].gravityDir",
        "[0,1]",
    );
    let both = from_str::<Value>(
        r#"{"specVersion":"1.0","colliders":[{"node":0,"shape":{"sphere":{},"capsule":{}}}]}"#,
    )
    .unwrap();
    assert_eq!(SpringBoneData::from_extension(&both).unwrap_err().field, "colliders[0].shape");
    let old = from_str::<Value>(r#"{"specVersion":"0.9"}"#).unwrap();
    refused(SpringBoneData::from_extension(&old), "specVersion", "\"0.9\"");
}

#[test]
fn a_field_left_out_takes_the_schemas_default() {
    let data = SpringBoneData::from_extension(&extension(r#"{"node":1}"#)).unwrap();
    let j = &data.springs[0].joints[0];
    assert_eq!((j.hit_radius, j.stiffness, j.gravity_power, j.drag_force), (0.0, 1.0, 0.0, 0.5));
    assert_eq!(j.gravity_dir, Vec3::NEG_Y);
}

fn tree() -> Vec<RestNode> {
    let at = |parent: Option<usize>| RestNode::new(parent, Vec3::new(0.0, -0.1, 0.0), Quat::IDENTITY);
    vec![at(None), at(Some(0)), at(Some(1)), at(Some(0))]
}

fn refuse_rig(nodes: &[RestNode], data: SpringBoneData, field: &str) {
    let error = SpringRig::new(nodes, &data).err().expect("the rig must be refused");
    assert_eq!(error.field, field, "{error}");
}

#[test]
fn a_rig_that_breaks_the_specification_is_refused() {
    let one = |springs| SpringBoneData { springs, ..Default::default() };
    // a joint that is not a descendant of the one before it
    refuse_rig(
        &tree(),
        one(vec![spring(vec![joint(1, 1.0, 0.5), joint(3, 1.0, 0.5)], None)]),
        "springs[0].joints[1].node",
    );
    // a node in two springs
    refuse_rig(
        &tree(),
        one(vec![
            spring(vec![joint(1, 1.0, 0.5), joint(2, 1.0, 0.5)], None),
            spring(vec![joint(2, 1.0, 0.5)], None),
        ]),
        "springs[1].joints",
    );
    // a centre that is a sibling, not an ancestor
    refuse_rig(
        &tree(),
        one(vec![spring(vec![joint(1, 1.0, 0.5), joint(2, 1.0, 0.5)], Some(3))]),
        "springs[0].center",
    );
    // a joint outside the tree
    refuse_rig(&tree(), one(vec![spring(vec![joint(9, 1.0, 0.5)], None)]), "springs[0].joints[0].node");
    // a collider on a node a spring moves
    let collide = SpringBoneData {
        colliders: vec![Collider {
            node: 2,
            shape: ColliderShape::Sphere { offset: Vec3::ZERO, radius: 0.1 },
        }],
        collider_groups: vec![ColliderGroup { name: None, colliders: vec![0] }],
        springs: vec![Spring {
            name: None,
            joints: vec![joint(1, 1.0, 0.5), joint(2, 1.0, 0.5)],
            collider_groups: vec![0],
            center: None,
        }],
    };
    refuse_rig(&tree(), collide, "colliders[0].node");
    // a scaled chain node
    let mut scaled = tree();
    scaled[2].scale = Vec3::splat(1.5);
    refuse_rig(
        &scaled,
        one(vec![spring(vec![joint(1, 1.0, 0.5), joint(2, 1.0, 0.5)], None)]),
        "nodes[2].scale",
    );
    // a node that is its own parent
    let mut own = tree();
    own[1].parent = Some(1);
    refuse_rig(&own, SpringBoneData::default(), "nodes[1].parent");
}
