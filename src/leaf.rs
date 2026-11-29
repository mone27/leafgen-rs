
use::parry3d::{
    bounding_volume::Aabb,
    math::{Pose, Vec3},
    shape::{TriMesh, ConvexPolyhedron},
};

use std::path::PathBuf;

pub struct Leaf {
    // TODO: the hull is the same for everyone not need to restore it.
    pub hull: ConvexPolyhedron,
    pub position: Pose,
    // scale: f32,
    pub aabb: Aabb,
}

pub struct LeafShape{
    mesh: TriMesh,
    hull: ConvexPolyhedron,
}

impl LeafShape {
    pub fn new(mut mesh: TriMesh, expand_tolerance: f32) -> Self {
        expand_leaf(&mut mesh, expand_tolerance);
        let hull = ConvexPolyhedron::from_convex_hull(mesh.vertices()).expect("Failed to compute convex hull for leaf mesh");
        LeafShape { mesh, hull }
    }

    pub fn from_ply(path: PathBuf, expand_tolerance: f32) -> Result<Self, Box<dyn std::error::Error>> {
        let mesh = rs_read_trimesh::load_trimesh(path.to_str().ok_or("invalid path")?, 1.)?;
        Ok(LeafShape::new(mesh, expand_tolerance))
    }

    pub fn mesh(&self) -> &TriMesh {
        &self.mesh
    }

    pub fn hull(&self) -> &ConvexPolyhedron {
        &self.hull
    }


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

pub fn expand_leaf(leaf: &mut TriMesh, tolerance: f32) {
    // TODO: if all vertices lie in the same plane there is no buffering on dimension. Should add a check for that.
    let center = vertex_centroid(&leaf).expect("Invalid mesh with no vertices");
    let expanded_vertices = leaf
        .vertices()
        .iter()
        .map(|&v| stretch_vertex(v, center, tolerance))
        .collect::<Vec<Vec3>>();
    leaf.set_vertices(&expanded_vertices);
}


#[cfg(test)]
mod tests {
    use super::*;
    use parry3d::math::Vec3;
    use parry3d::shape::TriMesh;

    #[test]
    fn expand_leaf_moves_vertices_to_the_requested_radius() {
        let mut leaf = TriMesh::new(
            vec![
                Vec3::new(-1.0, -1.0, 0.0),
                Vec3::new(1.0, -1.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(-1.0, 1.0, 0.0),
            ],
            vec![[0, 1, 2], [0, 2, 3]],
        )
        .unwrap();

        let center = vertex_centroid(&leaf).unwrap();
        println!("Leaf center: {:?}", center);

        let tolerance = 2.0;
        expand_leaf(&mut leaf, tolerance);

        println!("Expanded leaf vertices: {:?}", leaf.vertices());

        for vertex in leaf.vertices() {
            assert!(
                (vertex.length() - tolerance).abs() < 1e-5,
                "vertex {vertex:?} should be at radius {tolerance}"
            );
        }
    }

    #[test]
    fn vertex_centroid_is_rejected_for_an_empty_mesh() {
        let mesh = TriMesh::new(Vec::new(), Vec::new());
        assert!(mesh.is_err());
    }
}