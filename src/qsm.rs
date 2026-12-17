//! A module that provides intersection check for a leaf (or actually any shape) against the cylinders in the QSM.
//! It uses BHV for accelerations.

use csv::Position;
use parry3d::{
    math::{Pose, Rot3, Vec3},
    partitioning::{Bvh, BvhBuildStrategy},
    query,
    shape::Cylinder,
};

use serde::Deserialize;
use std::{
    error::Error,
    fs::File,
    io::{self, BufWriter, Write},
    path::Path,
};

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
    pub pose: Pose,
    pub shape: Cylinder,
}

impl PositionedCylinder {
    pub fn new(x: f32, y: f32, z: f32, ax: f32, ay: f32, az: f32, length: f32, radius: f32) -> Self {
        let axis = Vec3::new(ax, ay, az);
        let axis = if axis == Vec3::ZERO {
            Vec3::Y
        } else {
            axis.normalize()
        };
        let start = Vec3::new(x, y, z);
        let center = start + axis * (length * 0.5);

        PositionedCylinder {
            pose: Pose::from_parts(center, Rot3::from_rotation_arc(Vec3::Y, axis)),
            shape: Cylinder::new(length * 0.5, radius),
        }
    }
}

pub struct QSM {
    pub cylinders: Vec<PositionedCylinder>,
    pub bvh: Bvh,
}

const CYLINDER_MESH_SEGMENTS: usize = 16;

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
                PositionedCylinder::new(
                    row.x, row.y, row.z, row.ax, row.ay, row.az, row.length, row.radius,
                )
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

    /// Write the QSM cylinders as a single Wavefront OBJ mesh.
    pub fn write_obj(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let file = File::create(path)?;
        let mut writer = BufWriter::new(file);
        self.write_obj_to(&mut writer)?;
        writer.flush()
    }

    fn write_obj_to(&self, writer: &mut impl Write) -> io::Result<()> {
        let segments = CYLINDER_MESH_SEGMENTS;
        let mut vertex_offset = 1usize;

        for cylinder in &self.cylinders {
            let half_height = cylinder.shape.half_height;
            let radius = cylinder.shape.radius;

            for y in [-half_height, half_height] {
                for segment in 0..segments {
                    let angle = std::f32::consts::TAU * segment as f32 / segments as f32;
                    let local = Vec3::new(radius * angle.cos(), y, radius * angle.sin());
                    let vertex = cylinder.pose.transform_point(local);
                    writeln!(writer, "v {} {} {}", vertex.x, vertex.y, vertex.z)?;
                }
            }

            let bottom_center = cylinder
                .pose
                .transform_point(Vec3::new(0.0, -half_height, 0.0));
            let top_center = cylinder
                .pose
                .transform_point(Vec3::new(0.0, half_height, 0.0));
            writeln!(
                writer,
                "v {} {} {}",
                bottom_center.x, bottom_center.y, bottom_center.z
            )?;
            writeln!(
                writer,
                "v {} {} {}",
                top_center.x, top_center.y, top_center.z
            )?;

            let bottom_center_index = vertex_offset + 2 * segments;
            let top_center_index = bottom_center_index + 1;
            for segment in 0..segments {
                let next = (segment + 1) % segments;
                let bottom = vertex_offset + segment;
                let bottom_next = vertex_offset + next;
                let top = vertex_offset + segments + segment;
                let top_next = vertex_offset + segments + next;

                writeln!(writer, "f {bottom} {top} {top_next}")?;
                writeln!(writer, "f {bottom} {top_next} {bottom_next}")?;
                writeln!(writer, "f {bottom_center_index} {bottom} {bottom_next}")?;
                writeln!(writer, "f {top_center_index} {top_next} {top}")?;
            }

            vertex_offset += 2 * segments + 2;
        }

        Ok(())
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
    
    pub fn intersect(&self, leaf: &Leaf, leaf_shape: &LeafShape) -> bool {
        let candidates = self.candidate_cylinders(&leaf);
        candidates.iter().any(|c| self.leaf_intersects_cylinder(&leaf, c, leaf_shape))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_each_cylinder_as_a_closed_mesh_at_its_pose() {
        let qsm = QSM::new(vec![PositionedCylinder {
            pose: Pose::from_translation(Vec3::new(2.0, 3.0, 4.0)),
            shape: Cylinder::new(1.0, 0.5),
        }]);
        let mut obj = Vec::new();

        qsm.write_obj_to(&mut obj).unwrap();

        let obj = String::from_utf8(obj).unwrap();
        let vertices = obj.lines().filter(|line| line.starts_with("v ")).count();
        let faces = obj.lines().filter(|line| line.starts_with("f ")).count();
        assert_eq!(vertices, 2 * CYLINDER_MESH_SEGMENTS + 2);
        assert_eq!(faces, 4 * CYLINDER_MESH_SEGMENTS);
        assert!(obj.lines().any(|line| line == "v 2.5 2 4"));
        assert!(obj.lines().any(|line| line == "v 2.5 4 4"));
    }

    #[test]
    fn builds_bvh_for_cylinder_with_zero_axis() {
        let rows = [
            CylinderRow {
                x: 1.0,
                y: 2.0,
                z: 3.0,
                ax: 0.0,
                ay: 0.0,
                az: 0.0,
                length: 1e-6,
                radius: 0.0012,
            },
            CylinderRow {
                x: 2.0,
                y: 2.0,
                z: 3.0,
                ax: 1.0,
                ay: 0.0,
                az: 0.0,
                length: 1.0,
                radius: 0.1,
            },
            CylinderRow {
                x: 3.0,
                y: 2.0,
                z: 3.0,
                ax: 1.0,
                ay: 0.0,
                az: 0.0,
                length: 1.0,
                radius: 0.1,
            },
        ];
        let qsm = QSM::from_cylinder_rows(&rows);

        assert_eq!(qsm.bvh.leaf_count(), 3);
        assert_eq!(
            qsm.cylinders[0].pose.transform_point(Vec3::ZERO),
            Vec3::new(1.0, 2.0 + 0.5e-6, 3.0)
        );
    }
}
