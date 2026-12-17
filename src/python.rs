//! Python bindings for leafgen-rs
//! Simple interface:
//! - Create QSM from TreeQSM dataframe (either numpy or arrow interface)
//! - Create LeafShape from vertices and indices (using numpy interface)
//! - Insert leaves, the arguments are:
//!    - QSM
//!    - LeafShape
//!    - List of leaf properties (like inclination) that are generated from the python side
//! - Export InsertedLeaves to either a mesh (vertices and indices as numpy) or a list of transformation matrices (numpy array)

use arrow::{array::{Float32Array, RecordBatch}, datatypes::{DataType, Field, Schema, SchemaRef}, row::Row};
use pyo3_arrow::{PyTable};
use pyo3::exceptions::PyValueError;
use crate::qsm::{QSM, PositionedCylinder};

#[pyo3::pymodule]
mod leafgen_rs {
    use super::*;
    use pyo3::prelude::*;
    /// Formats the sum of two numbers as string.
    #[pyclass]
    #[pyo3(name = "QSM")]
    struct PyQSM {
        inner: QSM,
    }
    
    #[pymethods]
    impl PyQSM {
        #[new]
        fn new(qsm: PyTable) -> PyResult<Self> {
            let qsm = qsm_from_pytable(qsm).map_err(|err| PyValueError::new_err(err))?;
            Ok(PyQSM { inner: qsm })
        }
    
    }

    
}

fn get_qsm_schema() -> Schema {
    let names = ["x", "y", "z", "ax", "ay", "az", "length", "radius"];
    Schema::new(
        names
            .map(|name| Field::new(name, DataType::Float32, true))
            .to_vec(),
    )
}

fn validate_qsm_schema(actual: SchemaRef) -> Result<(), String> {
    let expected = get_qsm_schema();

    if actual.as_ref() != expected.as_ref() {
        return Err(format!(
            "unexpected schema:\n{actual}\nexpected:\n{}",
            expected
        ));
    }

    Ok(())
}

fn f32_column<'a>(
    batch: &'a RecordBatch,
    name: &str,
) -> Result<&'a Float32Array, String> {
    let column = batch
        .column_by_name(name)
        .ok_or_else(|| format!("missing column {name}"))?;

    column
        .as_any()
        .downcast_ref::<Float32Array>()
        .ok_or_else(|| format!("column {name} is not Float32"))
}

fn batch_to_cylinders(batch: &RecordBatch, cylinders: &mut Vec<PositionedCylinder>) -> Result<(), String> {
    let x = f32_column(batch, "x")?;
    let y = f32_column(batch, "y")?;
    let z = f32_column(batch, "z")?;
    let ax = f32_column(batch, "ax")?;
    let ay = f32_column(batch, "ay")?;
    let az = f32_column(batch, "az")?;
    let length = f32_column(batch, "length")?;
    let radius = f32_column(batch, "radius")?;  


    cylinders.reserve(batch.num_rows());
    for i in 0..batch.num_rows() {
        let cylinder = PositionedCylinder::new(
            x.value(i),
            y.value(i),
            z.value(i),
            ax.value(i),
            ay.value(i),
            az.value(i),
            length.value(i),
            radius.value(i),
        );
        cylinders.push(cylinder);
    }

    Ok(())   
}

fn qsm_from_pytable(qsm: PyTable) -> Result<QSM, String> {
    let (batches, schema) = qsm.into_inner();
    validate_qsm_schema(schema)?;

    let cylinders = batches
        .iter()
        .try_fold(
            Vec::<PositionedCylinder>::new(),
            |mut acc, batch| -> Result<Vec<PositionedCylinder>, String> {
                batch_to_cylinders(batch, &mut acc)?;
                Ok(acc)
            },
        )?;

    Ok(QSM::new(cylinders))
}
