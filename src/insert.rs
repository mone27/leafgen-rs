//! Insert leaves on the QSM
//!
//! The steps are:
//!
//! 1. Assign a leaf area budget to a cylinder, from LADD
//! 2. Sample leaf LOD and LAD
//! 3. Sample petiole length and direction, from cylinder and petiole length distribution
//!

use crate::leaf::{InsertedLeaves, Leaf, LeafShape};

use super::qsm::{PositionedCylinder, QSM};
use parry3d::math::{Pose, Rot3, Vec3};
use rand::RngExt;

const MIN_PETIOLE_LENGTH: f32 = 0.08;
const MAX_PETIOLE_LENGTH: f32 = 0.1;
const TARGET_LEAF_AREA: f32 = 0.014;

fn sample_petiole_simple(cylinder: &PositionedCylinder) -> Vec3 {
    // Sample in cylinder space
    let mut rng = rand::rng();
    let pos_axis = rng.random_range(-cylinder.shape.half_height..=cylinder.shape.half_height);
    let pos_radial =
        rng.random_range(MIN_PETIOLE_LENGTH..cylinder.shape.radius + MAX_PETIOLE_LENGTH);
    let angle = rng.random_range(0.0..std::f32::consts::TAU);
    let pos = Vec3::new(pos_radial * angle.cos(), pos_axis, pos_radial * angle.sin());
    // Transform to world space
    let world_pos = cylinder.pose.transform_point(pos);
    world_pos
}

fn sample_leaf_rotation() -> Rot3 {
    let mut rng = rand::rng();
    let inclination = rng.random_range(0.0..=std::f32::consts::FRAC_PI_2);
    let azimuth = rng.random_range(0.0..std::f32::consts::TAU);
    let d = Vec3::new(
        inclination.sin() * azimuth.cos(),
        inclination.sin() * azimuth.sin(),
        inclination.cos(),
    );
    Rot3::from_rotation_arc(Vec3::Y, d.normalize())
}

fn fill_cylinder(
    cylinder: &PositionedCylinder,
    total_leaf_area: f32,
    qsm: &QSM,
    inserted_leaves: &mut InsertedLeaves,
) -> (f32, i32) {
    let mut inserted_area = 0.0;
    let leaf_scale = inserted_leaves.leaf_shape.scale_for_area(TARGET_LEAF_AREA);
    let mut not_inserted: i32 = 0;
    while inserted_area < total_leaf_area {
        let petiole_pos = sample_petiole_simple(cylinder);
        // Sample leaf LOD and LAD
        let leaf_pose = Pose::from_parts(petiole_pos, sample_leaf_rotation());
        let leaf = Leaf::new(leaf_pose, leaf_scale, inserted_leaves.leaf_shape.hull());
        // Insert leaf
        let intersect_qsm = qsm.intersect(&leaf, &inserted_leaves.leaf_shape);
        if intersect_qsm {
            continue; // Skip this leaf, it intersects with the QSM
        }
        let inserted = inserted_leaves.leaf_insert_or_reject(leaf);
        // There was no collision, increase the inserted area
        if inserted {
            inserted_area += TARGET_LEAF_AREA;
        } 
        else {
            not_inserted += 1;
        }

    }
    (inserted_area, not_inserted)
}

fn allocate_area_cylinders(qsm: &QSM, total_leaf_area: f32) -> Vec<f32> {
    let num_cylinders = qsm.cylinders.len();
    let area_per_cylinder = total_leaf_area / num_cylinders as f32;
    vec![area_per_cylinder; num_cylinders]
}

pub fn fill_qsm(qsm: &QSM, leaf_shape: LeafShape, total_leaf_area: f32) -> InsertedLeaves {
    let leaf_scale = leaf_shape.scale_for_area(TARGET_LEAF_AREA);
    let grid_cell_size = leaf_shape.max_leaf_size() * leaf_scale;
    let mut inserted_leaves = InsertedLeaves::new(grid_cell_size, leaf_shape);

    let cylinder_area = allocate_area_cylinders(qsm, total_leaf_area);
    let insert_metrics = qsm.cylinders.iter().zip(cylinder_area.iter()).map(|(c, a)| fill_cylinder(c, *a, qsm, &mut inserted_leaves));
    let total_rejected = insert_metrics.map(|(_, r)| r).sum::<i32>();
    println!("Inserted {} leaves, Rejected {} leaves due to collisions", inserted_leaves.leaf_count(), total_rejected);
    inserted_leaves
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sampled_petiole_positions_stay_on_the_cylinder() {
        let cylinder = PositionedCylinder {
            pose: Pose::identity(),
            shape: parry3d::shape::Cylinder::new(1.0, 0.2),
        };
        for _ in 0..100 {
            let position = sample_petiole_simple(&cylinder);
            let radial_distance = Vec3::new(position.x, 0.0, position.z).length();

            assert!((-1.0..=1.0).contains(&position.y));
            assert!((MIN_PETIOLE_LENGTH..=0.2 + MAX_PETIOLE_LENGTH).contains(&radial_distance));
        }
    }
}
