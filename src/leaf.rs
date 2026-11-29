use ::parry3d::{
    bounding_volume::{Aabb, BoundingVolume},
    math::{Pose, Vec3},
    shape::{ConvexPolyhedron, TriMesh},
};

use parry3d::glamx::i32::IVec3;

use std::collections::HashMap;
use std::path::PathBuf;

pub struct Leaf {
    pub position: Pose,
    scale: f32,
    pub aabb: Aabb,
}

impl Leaf {
    pub fn new(position: Pose, scale: f32, hull: &ConvexPolyhedron) -> Self {
        let scaled_hull = hull.clone().scaled(Vec3::new(scale, scale, scale)).expect("Cannot scale hull");
        let aabb = scaled_hull.aabb(&position);
        Leaf {
            position,
            scale,
            aabb,
        }
    }
    pub fn hull(&self, hull: &ConvexPolyhedron) -> ConvexPolyhedron {
        hull.clone().scaled(Vec3::new(self.scale, self.scale, self.scale)).expect("Cannot scale hull")
    }
}


/// The main acceleration structur for leaves is a grid.
/// We assume that leaves are uniform enough that a simple grid does the acceleration job properly.
/// For now the grid is a hashmap of cells, to support an arbitrary large grid.
/// For simplicity the grid positions are integers.
pub struct InsertedLeaves {
    shape: LeafShape,
    grid: HashMap<IVec3, Vec<Leaf>>,
    grid_cell_size: f32,
}

impl InsertedLeaves {
    pub fn new(cell_size: f32, shape: LeafShape) -> Self {
        InsertedLeaves {
            grid: HashMap::new(),
            grid_cell_size: cell_size,
            shape,
        }
    }

    fn snap_to_grid(&self, position: Vec3) -> IVec3 {
        (position / self.grid_cell_size).floor().as_ivec3()
    }
    fn cells_for_aabb(&self, aabb: &Aabb) -> Vec<IVec3> {
        let min_cell = self.snap_to_grid(aabb.mins);
        let max_cell = self.snap_to_grid(aabb.maxs);

        let cells = (min_cell.x..=max_cell.x)
            .flat_map(|x| {
                (min_cell.y..=max_cell.y)
                    .flat_map(move |y| (min_cell.z..=max_cell.z).map(move |z| IVec3::new(x, y, z)))
            })
            .collect();
        cells
    }

    fn check_cell(&self, cell: &IVec3, leaf: &Leaf) -> bool {
        if let Some(existing_leaves) = self.grid.get(cell) {
            for existing_leaf in existing_leaves {
                // First check if the AABBs intersect for acceleration
                if !existing_leaf.aabb.intersects(&leaf.aabb) {
                    continue; // No intersection, check the next leaf
                }
                let shape_intersect = parry3d::query::intersection_test(
                    &existing_leaf.position,
                    &existing_leaf.hull(&self.shape.hull),
                    &leaf.position,
                    &leaf.hull(&self.shape.hull),
                ).unwrap().intersecting;
                if shape_intersect {
                    return false; // Intersection found, the new leaf cannot be inserted
                }
            }
        }
        true // No intersection found, the new leaf can be inserted
    }

    pub fn leaf_insert_or_reject(&mut self, leaf: Leaf) -> bool {

        let candidate_cells = self.cells_for_aabb(&leaf.aabb);
        let can_insert = candidate_cells.iter().all(|cell| self.check_cell(cell, &leaf));
        if !can_insert {
            return false; // Reject the new leaf
        }

        let grid_cell = self.snap_to_grid(leaf.aabb.center());
        self.grid.entry(grid_cell).or_insert_with(Vec::new).push(leaf);
        true // Successfully inserted the new leaf
    }
}

pub struct LeafShape {
    mesh: TriMesh,
    hull: ConvexPolyhedron,
}

impl LeafShape {
    pub fn new(mut mesh: TriMesh, expand_tolerance: f32) -> Self {
        expand_leaf(&mut mesh, expand_tolerance);
        let hull = ConvexPolyhedron::from_convex_hull(mesh.vertices())
            .expect("Failed to compute convex hull for leaf mesh");
        LeafShape { mesh, hull }
    }

    pub fn from_ply(
        path: PathBuf,
        expand_tolerance: f32,
    ) -> Result<Self, Box<dyn std::error::Error>> {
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
