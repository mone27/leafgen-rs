//! A module that provides intersection check for a leaf (or actually any shape) against the cylinders in the QSM.
//! It uses BHV for accelerations.

use parry3d::{
    math::{Pose, Vec3, Rot3},
    partitioning::{Bvh, BvhBuildStrategy},
    shape::Cylinder,
    query
};

use serde::Deserialize;
use std::{error::Error, path::Path};

use super::leaf::{Leaf, LeafShape};

#[derive(Deserialize)]
pub struct CylinderRow {
    x: f32,
    y: f32,
    z: f32,
    ax: f32,
    ay: f32,
    az: f32,
    length: f32,
    radius: f32,
}

pub struct PositionedCylinder {
    pose: Pose,
    shape: Cylinder,
}

pub struct QSM {
    pub cylinders: Vec<PositionedCylinder>,
    pub bvh: Bvh,
}

impl QSM {
    pub fn new(cylinders: Vec<PositionedCylinder>) -> Self {
        let aabbs: Vec<_> = cylinders
            .iter()
            .map(|cylinder| cylinder.shape.aabb(&cylinder.pose))
            .collect();
        let bvh = Bvh::from_leaves(BvhBuildStrategy::Ploc, &aabbs);
        QSM { cylinders, bvh }
    }

    pub fn from_cylinder_rows(rows: &[CylinderRow]) -> Self {
        let cylinders = rows
            .iter()
            .map(|row| {
                let axis = Vec3::new(row.ax, row.ay, row.az).normalize();   
                let start = Vec3::new(row.x, row.y, row.z);
                let center = start + axis * (row.length * 0.5);

                PositionedCylinder {
                    pose: Pose::from_parts(center, Rot3::from_rotation_arc(Vec3::Y, axis)),
                    shape: Cylinder::new(row.length * 0.5, row.radius),
                }
            })
            .collect::<Vec<_>>();
        QSM::new(cylinders)
    }

    pub fn from_csv(path: impl AsRef<Path>) -> Result<Self, Box<dyn Error>> {
        let mut reader = csv::Reader::from_path(path)?;

        Ok(QSM::from_cylinder_rows(
            &reader
                .deserialize()
                .collect::<Result<Vec<CylinderRow>, csv::Error>>()?,
        ))
    }

    fn candidate_cylinders(&self, leaf: &Leaf) -> Vec<&PositionedCylinder> {
        self.bvh.intersect_aabb(&leaf.aabb).map(|node_id| {
            &self.cylinders[node_id as usize]
        }).collect::<Vec<&PositionedCylinder>>()
        
    }

    fn leaf_intersects_cylinder(&self, leaf: &Leaf, cylinder: &PositionedCylinder, leaf_shape: &LeafShape) -> bool {
        query::intersection_test(
            &leaf.position,
            &leaf.hull(leaf_shape.hull()),
            &cylinder.pose,
            &cylinder.shape
        ).unwrap().intersecting
    }
    
    pub fn intersect(&self, leaf: Leaf, leaf_shape: &LeafShape) -> bool {
        let candidates = self.candidate_cylinders(&leaf);
        candidates.iter().any(|c| self.leaf_intersects_cylinder(&leaf, c, leaf_shape))
    }
}
