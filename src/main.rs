use leafgen_rs::{
    leaf::LeafShape,
    qsm::{QSM},
};

use leafgen_rs::insert::fill_qsm;
use std::path::PathBuf;
use std::error::Error;

fn load_qsm() -> Result<QSM, Box<dyn Error>> {
    // let qsm = QSM::from_csv("cylinders_509.csv")?;
    let qsm = QSM::from_csv("cylinders.csv")?;
    println!("Built BVH with {} leaves", qsm.bvh.leaf_count());
    Ok(qsm)
}

fn load_leaf_mesh() -> Result<LeafShape, Box<dyn Error>> {
    let leaf_shape = LeafShape::from_ply(PathBuf::from("leaf_shape.ply"), 0.0005)?;
    println!("Loaded leaf mesh with {} vertices and {} triangles", leaf_shape.mesh().vertices().len(), leaf_shape.mesh().indices().len());
    Ok(leaf_shape)
}

fn main() -> Result<(), Box<dyn Error>> {
    let qsm = load_qsm()?;
    // qsm.write_obj("qsm_509.obj")?;
    let leaf_shape = load_leaf_mesh()?;
    let ins_leaves = fill_qsm(&qsm, leaf_shape, 100.0);
    println!("Inserted {} leaves", ins_leaves.leaf_count());
    // ins_leaves.write_obj("generated_leaves_509.obj")?;
    ins_leaves.write_obj("generated_leaves.obj")?;
    Ok(())
}