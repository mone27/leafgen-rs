use parry3d::{
    math::{Pose, Rot3, Vec3},
    bounding_volume::Aabb,
    shape::{Cylinder, TriMesh},
    partitioning::{Bvh, BvhBuildStrategy},
};
use serde::Deserialize;
use std::{error::Error, path::Path};


#[derive(Deserialize)]
struct CylinderRow {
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

pub fn load_cylinders(path: impl AsRef<Path>) -> Result<Vec<PositionedCylinder>, Box<dyn Error>> {
    let mut reader = csv::Reader::from_path(path)?;

    let cylinders = reader
        .deserialize::<CylinderRow>()
        .map(|record| {
            let row = record?;
            let axis = Vec3::new(row.ax, row.ay, row.az).normalize();
            let start = Vec3::new(row.x, row.y, row.z);
            let center = start + axis * (row.length * 0.5);

            Ok(PositionedCylinder {
                pose: Pose::from_parts(
                    center,
                    Rot3::from_rotation_arc(Vec3::Y, axis),
                ),
                shape: Cylinder::new(row.length * 0.5, row.radius),
            })
        })
        .collect::<Result<Vec<_>, csv::Error>>()?;

    Ok(cylinders)
}

pub fn build_bvh(cylinders: &[PositionedCylinder]) -> Bvh{
    let aabbs: Vec<Aabb> = cylinders.iter().map(|cylinder| {
        cylinder.shape.aabb(&cylinder.pose)
    }).collect();
    Bvh::from_leaves( BvhBuildStrategy::Ploc, &aabbs)

} 

fn vertex_centroid(mesh: &TriMesh) -> Result<Vec3, &'static str> {
    let vertices = mesh.vertices();
    let count = vertices.len();
    if count == 0 {
        return Err("cannot compute centroid of a mesh with no vertices");
    }
    Ok(vertices.iter().sum::<Vec3>() / count as f32)
}

fn stretch_vertex(vertex: Vec3, center: Vec3, factor: f32) -> Vec3 {
    let direction = (vertex - center).normalize();
    center + direction * factor
}

pub fn expand_leaf(leaf: &mut TriMesh, tolerance: f32){
    let center = vertex_centroid(&leaf).expect("Invalid mesh with no vertices");
    let expanded_vertices = leaf.vertices().iter().map(|&v| stretch_vertex(v, center, tolerance)).collect::<Vec<Vec3>>();
    leaf.set_vertices(&expanded_vertices);
}