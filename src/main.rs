use leafgen_rs::{
    load_cylinders,
    expand_leaf,
    build_bvh
};


use rs_read_trimesh::load_trimesh;
use std::path::PathBuf;
use std::error::Error;

fn load_qsm() -> Result<(), Box<dyn Error>> {
    let cylinders = load_cylinders("cylinders.csv")?;
    println!("Loaded {} cylinders", cylinders.len());
    let bvh = build_bvh(&cylinders);
    println!("Built BVH with {} leaves", bvh.leaf_count());
    Ok(())
}

fn load_leaf_mesh() -> Result<(), Box<dyn Error>> {
    let mut leaf = load_trimesh("leaf_shape.ply", 1.)?;
    expand_leaf(&mut leaf, 0.1);
    leaf.to_obj_file(&PathBuf::from("expanded_leaf.obj"))?;
    println!("Loaded leaf mesh {:?}", leaf);
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    load_qsm()?;
    load_leaf_mesh()?;
    Ok(())
}