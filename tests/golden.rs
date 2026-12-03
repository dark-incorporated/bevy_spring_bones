//! Replays the golden files written by `scripts/write_spring_golden.py` in `Ladvien/golem_mcp`: the reference
//! step in Python (64-bit) against this crate's step (32-bit).
//!
//! # `SPRING_MATCH_TOL_M`, chosen before the first run
//!
//! A step does about 40 floating point operations on values up to 2 m. A 32-bit float rounds with a relative
//! error of at most 2^-24 = 6e-8, so one operation errs by at most 1.2e-7 m at 2 m. The clips are 180 frames
//! (3 s at 60 Hz) long and each frame feeds the next. Added at random, the error after the clip is about
//! sqrt(180 * 40) * 6e-8 * 2 m = 1e-5 m; added in the worst case, 180 * 40 * 6e-8 * 2 m = 9e-4 m. The
//! tolerance is 1e-4 m: ten times the random estimate, below the worst case, and a wrong drag, stiffness or push
//! is millimetres. A head's angle error is its tail's error over the shortest bone in the files (0.1 m), so
//! `SPRING_MATCH_TOL_RAD` is the same number divided by that. The contacts, a count of colliders that pushed a
//! tail, must be equal: a different count is a different branch, not a rounding error.
//!
//! The tolerance was fixed before this file's first run and is never tuned afterwards; each case prints the
//! deviation it measured (`cargo nextest run --no-capture`).

#![allow(clippy::unwrap_used, clippy::expect_used)]

use bevy::gltf::gltf::json::Value;
use bevy::gltf::gltf::json::deserialize::from_str;
use bevy::math::{Quat, Vec3};
use bevy_spring_bones::{RestNode, Rigid, Simulation, SpringBoneData, SpringRig};

/// The most a tail's position may differ from the reference, in metres.
const SPRING_MATCH_TOL_M: f64 = 1.0e-4;
/// The shortest bone in the golden files, in metres.
const SPRING_MATCH_MIN_BONE_M: f64 = 0.1;
/// The most a head's rotation may differ from the reference, in radians.
const SPRING_MATCH_TOL_RAD: f64 = SPRING_MATCH_TOL_M / SPRING_MATCH_MIN_BONE_M;

fn number(v: &Value) -> f64 {
    v.as_f64().unwrap()
}

fn array(v: &Value) -> &Vec<Value> {
    v.as_array().unwrap()
}

fn vec3(v: &Value) -> Vec3 {
    let a = array(v);
    Vec3::new(number(&a[0]) as f32, number(&a[1]) as f32, number(&a[2]) as f32)
}

fn quat(v: &Value) -> Quat {
    let a = array(v);
    Quat::from_xyzw(number(&a[0]) as f32, number(&a[1]) as f32, number(&a[2]) as f32, number(&a[3]) as f32)
}

/// The angle between two rotations, in radians, from the relative rotation's `atan2` (exact near 0).
fn angle_between(a: Quat, b: Quat) -> f64 {
    let wide = |q: Quat| (f64::from(q.x), f64::from(q.y), f64::from(q.z), f64::from(q.w));
    let (ax, ay, az, aw) = wide(a);
    let (bx, by, bz, bw) = wide(b.conjugate());
    let w = aw * bw - ax * bx - ay * by - az * bz;
    let x = aw * bx + ax * bw + ay * bz - az * by;
    let y = aw * by - ax * bz + ay * bw + az * bx;
    let z = aw * bz + ax * by - ay * bx + az * bw;
    2.0 * (x * x + y * y + z * z).sqrt().atan2(w.abs())
}

struct Case {
    nodes: Vec<RestNode>,
    data: SpringBoneData,
    dt_s: f32,
    clip_nodes: Vec<usize>,
    translation: Vec<Vec<Vec3>>,
    rotation: Vec<Vec<Quat>>,
    expected: Value,
    document: Value,
}

fn load(name: &str) -> Case {
    let path = format!("{}/tests/golden/{name}.json", env!("CARGO_MANIFEST_DIR"));
    let document: Value = from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let nodes = array(&document["nodes"])
        .iter()
        .map(|n| {
            RestNode::new(
                n["parent"].as_i64().filter(|&p| p >= 0).map(|p| p as usize),
                vec3(&n["translation"]),
                quat(&n["rotation"]),
            )
        })
        .collect();
    let clip = &document["clip"];
    Case {
        nodes,
        data: SpringBoneData::from_extension(&document["extension"]).unwrap(),
        dt_s: number(&document["dt_s"]) as f32,
        clip_nodes: array(&clip["nodes"]).iter().map(|n| n.as_u64().unwrap() as usize).collect(),
        translation: array(&clip["translation"])
            .iter()
            .map(|f| array(f).iter().map(vec3).collect())
            .collect(),
        rotation: array(&clip["rotation"]).iter().map(|f| array(f).iter().map(quat).collect()).collect(),
        expected: document["expected"].clone(),
        document,
    }
}

fn replay(name: &str) {
    let case = load(name);
    assert_eq!(
        case.document["tolerance"]["tail_m"].as_f64(),
        Some(SPRING_MATCH_TOL_M),
        "the file was written for another tolerance"
    );
    assert_eq!(case.document["tolerance"]["rotation_rad"].as_f64(), Some(SPRING_MATCH_TOL_RAD));
    let rig = SpringRig::new(&case.nodes, &case.data).unwrap();
    assert_eq!(
        rig.driven_nodes(),
        case.clip_nodes.as_slice(),
        "the clip must supply exactly the driven nodes"
    );
    let pose_at = |frame: usize| {
        let (clip_nodes, translation, rotation) =
            (&case.clip_nodes, &case.translation[frame], &case.rotation[frame]);
        move |node: usize| {
            let slot = clip_nodes.iter().position(|&n| n == node).unwrap();
            Rigid { rotation: rotation[slot], translation: translation[slot] }
        }
    };
    let expected_heads = array(&case.expected["heads"]);
    assert_eq!(rig.heads().len(), expected_heads.len());
    for (head, expected) in rig.heads().iter().zip(expected_heads) {
        assert_eq!(
            [head.spring as u64, head.joint as u64],
            [expected[0].as_u64().unwrap(), expected[1].as_u64().unwrap()]
        );
    }
    let mut simulation = Simulation::new(rig, &pose_at(0));
    let (mut worst_tail, mut worst_rotation) = (0.0_f64, 0.0_f64);
    let (tails, rotations, contacts) =
        (&case.expected["tails"], &case.expected["rotations"], &case.expected["contacts"]);
    for frame in 0..case.translation.len() {
        let output = simulation.step(&pose_at(frame), case.dt_s);
        for h in 0..expected_heads.len() {
            let want_tail = vec3(&tails[frame][h]);
            let want_rotation = quat(&rotations[frame][h]);
            let tail_error = f64::from((output.tails[h] - want_tail).length());
            let rotation_error = angle_between(output.rotations[h], want_rotation);
            worst_tail = worst_tail.max(tail_error);
            worst_rotation = worst_rotation.max(rotation_error);
            assert_eq!(
                u64::from(output.contacts[h]),
                contacts[frame][h].as_u64().unwrap(),
                "{name}: frame {frame} head {h}: a different branch"
            );
        }
    }
    println!(
        "{name}: max tail deviation {worst_tail:.3e} m (tolerance {SPRING_MATCH_TOL_M:e}), max rotation deviation {worst_rotation:.3e} rad (tolerance {SPRING_MATCH_TOL_RAD:e})"
    );
    assert!(worst_tail < SPRING_MATCH_TOL_M, "{name}: tails deviate by {worst_tail:e} m");
    assert!(worst_rotation < SPRING_MATCH_TOL_RAD, "{name}: rotations deviate by {worst_rotation:e} rad");
}

#[test]
fn chain_on_swinging_root() {
    replay("chain_on_swinging_root");
}

#[test]
fn capsule_collision() {
    replay("capsule_collision");
}

#[test]
fn gravity_drag_center() {
    replay("gravity_drag_center");
}
