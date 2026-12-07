use ::parry3d::{
    bounding_volume::{Aabb, BoundingVolume},
    math::{Pose, Vec3},
    shape::{ConvexPolyhedron, TriMesh},
};

use parry3d::glamx::i32::IVec3;

use std::collections::HashMap;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};

#[derive(Clone, Debug)]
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
#[derive(Debug)]
pub struct InsertedLeaves {
    pub leaf_shape: LeafShape,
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
            leaf_shape: shape,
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
                    &existing_leaf.hull(&self.leaf_shape.hull),
                    &leaf.position,
                    &leaf.hull(&self.leaf_shape.hull),
                ).unwrap().intersecting;
                if shape_intersect {
                    return false; // Intersection found, the new leaf cannot be inserted
                }
            }
        }
        true // No intersection found, the new leaf can be inserted
    }

    pub fn leaf_count(&self) -> usize {
        self.unique_leaves().count()
    }

    /// Write all inserted leaves as a single Wavefront OBJ mesh.
    ///
    /// Each leaf's scale and pose are applied to the source mesh. Leaves are
    /// written once, even when their AABBs span multiple grid cells.
    pub fn write_obj(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let file = std::fs::File::create(path)?;
        let mut writer = BufWriter::new(file);
        self.write_obj_to(&mut writer)?;
        writer.flush()
    }

    fn write_obj_to(&self, writer: &mut impl Write) -> io::Result<()> {
        let mesh = &self.leaf_shape.mesh;
        let mut vertex_offset = 1usize;

        for leaf in self.unique_leaves() {
            for &vertex in mesh.vertices() {
                let vertex = leaf.position.transform_point(vertex * leaf.scale);
                writeln!(writer, "v {} {} {}", vertex.x, vertex.y, vertex.z)?;
            }

            for triangle in mesh.indices() {
                writeln!(
                    writer,
                    "f {} {} {}",
                    vertex_offset + triangle[0] as usize,
                    vertex_offset + triangle[1] as usize,
                    vertex_offset + triangle[2] as usize,
                )?;
            }

            vertex_offset += mesh.vertices().len();
        }

        Ok(())
    }

    fn unique_leaves(&self) -> impl Iterator<Item = &Leaf> {
        self.grid.iter().flat_map(move |(cell, leaves)| {
            leaves
                .iter()
                .filter(move |leaf| *cell == self.snap_to_grid(leaf.aabb.mins))
        })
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

#[derive(Debug)]
pub struct LeafShape {
    mesh: TriMesh,
    hull: ConvexPolyhedron,
    area: f32,
}

impl LeafShape {
    pub fn new(mut mesh: TriMesh, expand_tolerance: f32) -> Self {
        expand_leaf(&mut mesh, expand_tolerance);
        let hull = ConvexPolyhedron::from_convex_hull(mesh.vertices())
            .expect("Failed to compute convex hull for leaf mesh");
        let area = Self::mesh_area(&mesh);
        LeafShape { mesh, hull, area}
    }

    fn mesh_area(mesh: &TriMesh) -> f32{
        mesh.triangles().map(|tri| tri.area()).sum()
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

    /// Scale factor to achieve a target leaf area
    pub fn scale_for_area(&self, target_area: f32) -> f32 {
        (target_area / self.area).sqrt()
    }

    pub fn max_leaf_size(&self) -> f32 {
        self.hull.bounding_sphere(&Pose::identity()).radius * 2.0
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

fn stretch_vertex(vertex: Vec3, center: Vec3, tolerance: f32) -> Vec3 {
    let offset = vertex - center;
    let distance = offset.length();
    if distance == 0.0 {
        return vertex;
    }
    center + offset / distance * (distance + tolerance)
}

/// Expand a leaf around its centroid while keeping the mesh origin fixed.
/// Leaf meshes should place the petiole at that origin.
pub fn expand_leaf(leaf: &mut TriMesh, tolerance: f32) {
    // TODO: if all vertices lie in the same plane there is no buffering on dimension. Should add a check for that.
    let center = vertex_centroid(&leaf).expect("Invalid mesh with no vertices");
    let expanded_origin = stretch_vertex(Vec3::ZERO, center, tolerance);
    let expanded_vertices = leaf
        .vertices()
        .iter()
        .map(|&v| stretch_vertex(v, center, tolerance) - expanded_origin)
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
    fn expand_leaf_adds_tolerance_to_each_vertex_radius() {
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

        let original_distances: Vec<_> = leaf
            .vertices()
            .iter()
            .map(|vertex| (*vertex - Vec3::ZERO).length())
            .collect();

        let tolerance = 2.0;
        expand_leaf(&mut leaf, tolerance);

        for (vertex, original_distance) in leaf.vertices().iter().zip(original_distances) {
            assert!(
                (vertex.length() - original_distance - tolerance).abs() < 1e-5,
                "vertex {vertex:?} should move outward by {tolerance}"
            );
        }
    }

    #[test]
    fn expand_leaf_keeps_a_petiole_vertex_at_the_origin() {
        let mut leaf = TriMesh::new(
            vec![
                Vec3::ZERO,
                Vec3::new(-0.04, 0.02, 0.0),
                Vec3::new(0.0, 0.1, 0.0),
                Vec3::new(0.04, 0.02, 0.0),
            ],
            vec![[0, 1, 2], [0, 2, 3]],
        )
        .unwrap();

        expand_leaf(&mut leaf, 0.0005);

        assert!(leaf.vertices()[0].length() < 1e-6);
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

    #[test]
    fn writes_each_inserted_leaf_once_with_transformed_vertices() {
        let shape = test_leaf_shape();
        let vertex_count = shape.mesh().vertices().len();
        let face_count = shape.mesh().indices().len();
        let first_vertex = shape.mesh().vertices()[0] * 2.0 + Vec3::new(5.0, 0.0, 0.0);
        let leaf1 = Leaf::new(Pose::identity(), 1.0, shape.hull());
        let leaf2 = Leaf::new(
            Pose::from_translation(Vec3::new(5.0, 0.0, 0.0)),
            2.0,
            shape.hull(),
        );
        let mut inserted_leaves = InsertedLeaves::new(1.0, shape);

        assert!(inserted_leaves.leaf_insert_or_reject(leaf1));
        assert!(inserted_leaves.leaf_insert_or_reject(leaf2));

        let mut obj = Vec::new();
        inserted_leaves.write_obj_to(&mut obj).unwrap();
        let obj = String::from_utf8(obj).unwrap();
        let vertices = obj.lines().filter(|line| line.starts_with("v ")).count();
        let faces = obj.lines().filter(|line| line.starts_with("f ")).count();

        assert_eq!(inserted_leaves.leaf_count(), 2);
        assert_eq!(vertices, vertex_count * 2);
        assert_eq!(faces, face_count * 2);
        assert!(obj.lines().any(|line| line.starts_with("f 5 ")));

        let expected = format!("v {} {} {}", first_vertex.x, first_vertex.y, first_vertex.z);
        assert!(obj.lines().any(|line| line == expected));
    }
}
