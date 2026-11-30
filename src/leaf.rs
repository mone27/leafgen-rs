use ::parry3d::{
    bounding_volume::{Aabb, BoundingVolume},
    math::{Pose, Vec3},
    shape::{ConvexPolyhedron, TriMesh},
};

use parry3d::glamx::i32::IVec3;

use std::collections::HashMap;
use std::path::PathBuf;

#[derive(Clone)]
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

/// Efficient store for inserted leaves 
/// 
/// The data structure needs to have two main properties:
/// 
/// - Fast intersection test
/// - Fast insertion of new leaves
/// 
/// Since all leaves are of similar size, we use a fixed size grid as the main acceleration structure. 
/// Each cell of the grid contains a list of leaves that are in that cell.
/// If a leaf intersects multiple cells, it is stored in all of them. 
/// The HashMap enables to have a infinite sparse grid.
/// 
/// Note: the implementation details will probably need to tuned with proper benchmarking.
impl InsertedLeaves {
    pub fn new(cell_size: f32, shape: LeafShape) -> Self {
        InsertedLeaves {
            grid: HashMap::new(),
            grid_cell_size: cell_size,
            shape,
        }
    }

    /// Snap a position to the grid cell coordinates
    fn snap_to_grid(&self, position: Vec3) -> IVec3 {
        (position / self.grid_cell_size).floor().as_ivec3()
    }

    /// Get all the grid cells that a given AABB intersects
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


    /// Check if a new leaf can be inserted into the cell without intersecting existing leaves
    /// 
    /// For performance reasons it first checkes if the AABBs intersect
    /// Only if they do, it checks the actual shape intersection.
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

    /// Insert a new leaf into the grid if it does not intersect existing leaves
    /// 
    /// This is the main api of the data structure. 
    /// 
    /// # Examples
    /// 
    /// ```
    /// use leafgen_rs::leaf::{InsertedLeaves, Leaf, LeafShape};
    /// use parry3d::{
    ///     math::{Pose, Vec3},
    ///     shape::TriMesh,
    /// };
    ///
    /// let mesh = TriMesh::new(
    ///     vec![
    ///         Vec3::new(0.0, 0.0, 0.0),
    ///         Vec3::new(-0.04, 0.02, 0.0),
    ///         Vec3::new(0.0, 0.1, 0.0),
    ///         Vec3::new(0.04, 0.02, 0.0),
    ///     ],
    ///     vec![[0, 1, 2], [0, 2, 3]],
    /// )
    /// .unwrap();
    /// let shape = LeafShape::new(mesh, 0.1);
    /// let leaf = Leaf::new(Pose::identity(), 1.0, shape.hull());
    /// let mut inserted_leaves = InsertedLeaves::new(1.0, shape);
    /// let inserted = inserted_leaves.leaf_insert_or_reject(leaf);
    /// assert!(inserted, "Leaf should be inserted");
    /// ```
    pub fn leaf_insert_or_reject(&mut self, leaf: Leaf) -> bool {
        let touching_cells = self.cells_for_aabb(&leaf.aabb);
        let can_insert = touching_cells.iter().all(|cell| self.check_cell(cell, &leaf));
        if can_insert {
            touching_cells.iter().for_each(|cell| {
                self.grid.entry(*cell).or_insert_with(Vec::new).push(leaf.clone());
            });
            true
        } else {
            false
        }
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

    fn test_leaf_shape() -> LeafShape {
        let mesh = TriMesh::new(
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ],
            vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        )
        .unwrap();
        LeafShape::new(mesh, 1.0)
    }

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

    #[test]
    fn rejects_leaf_that_intersects_an_inserted_leaf() {
        let shape = test_leaf_shape();
        let leaf1 = Leaf::new(Pose::identity(), 1.0, shape.hull());
        let leaf2 = Leaf::new(Pose::identity(), 1.0, shape.hull());
        let mut inserted_leaves = InsertedLeaves::new(2.0, shape);

        assert!(inserted_leaves.leaf_insert_or_reject(leaf1));
        assert!(!inserted_leaves.leaf_insert_or_reject(leaf2));
    }

    #[test]
    fn inserts_leaf_into_every_cell_crossed_by_its_aabb() {
        let shape = test_leaf_shape();
        let leaf = Leaf::new(Pose::identity(), 1.0, shape.hull());
        let mut inserted_leaves = InsertedLeaves::new(1.0, shape);
        let cells = inserted_leaves.cells_for_aabb(&leaf.aabb);

        assert!(cells.len() > 1, "leaf AABB should cross a cell boundary");
        assert!(inserted_leaves.leaf_insert_or_reject(leaf));
        assert!(cells.contains(&IVec3::new(-1, 0, 0)));
        assert!(cells.contains(&IVec3::new(0, 0, 0)));
        for cell in cells {
            assert_eq!(inserted_leaves.grid[&cell].len(), 1);
        }
    }

    #[test]
    fn inserts_non_intersecting_leaves_with_overlapping_aabbs() {
        let shape = test_leaf_shape();
        let leaf1 = Leaf::new(Pose::identity(), 1.0, shape.hull());
        let leaf2 = Leaf::new(
            Pose::from_translation(Vec3::new(0.8, 0.8, 0.8)),
            1.0,
            shape.hull(),
        );
        assert!(leaf1.aabb.intersects(&leaf2.aabb));

        let mut inserted_leaves = InsertedLeaves::new(4.0, shape);
        assert!(inserted_leaves.leaf_insert_or_reject(leaf1));
        assert!(inserted_leaves.leaf_insert_or_reject(leaf2));
    }
}
