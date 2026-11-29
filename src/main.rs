use leafgen_rs::{
    leaf::LeafShape,
    qsm::{QSM},
};

use std::path::PathBuf;
use std::error::Error;

fn load_qsm() -> Result<(), Box<dyn Error>> {
    let qsm = QSM::from_csv("cylinders.csv")?;
    println!("Built BVH with {} leaves", qsm.bvh.leaf_count());
    Ok(())
}

fn load_leaf_mesh() -> Result<(), Box<dyn Error>> {
    let leaf_shape = LeafShape::from_ply(PathBuf::from("leaf_shape.ply"), 0.0005)?;
    print!("Loaded leaf mesh with {} vertices and {} triangles", leaf_shape.mesh().vertices().len(), leaf_shape.mesh().indices().len());
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    load_qsm()?;
    load_leaf_mesh()?;
    Ok(())
}