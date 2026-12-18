
use core::prelude::rust_2021::*;

use crate::mesh::{CutError, Mesh};

const EPS: f32 = 1.0e-5;
const EPS_SQUARED: f32 = EPS * EPS;

/// Validates that every vertex contains finite coordinates.
pub fn validate_finite_vertices(
    mesh: &Mesh,
) -> Result<(), CutError> {
    if mesh.vertex_count > crate::mesh::MAX_VERTICES {
        return Err(CutError::InvalidMesh);
    }

    for i in 0..mesh.vertex_count {
        let p = mesh.vertices[i];

        if !p.x.is_finite()
            || !p.y.is_finite()
            || !p.z.is_finite()
        {
            return Err(CutError::InvalidMesh);
        }
    }

    Ok(())
}

/// Rejects triangles with repeated indices or negligible area.
pub fn validate_non_degenerate(
    mesh: &Mesh,
) -> Result<(), CutError> {
    mesh.validate()?;

    for i in 0..mesh.triangle_count {
        let triangle = mesh.triangles[i];
        let indices = triangle.indices;

        if indices[0] == indices[1]
            || indices[1] == indices[2]
            || indices[2] == indices[0]
        {
            return Err(CutError::DegenerateTriangle);
        }

        let a = mesh.vertices[indices[0] as usize];
        let b = mesh.vertices[indices[1] as usize];
        let c = mesh.vertices[indices[2] as usize];

        let cross = b.sub(a).cross(c.sub(a));
        let area_squared = cross.length_squared();

        if !area_squared.is_finite()
            || area_squared <= EPS_SQUARED * EPS_SQUARED
        {
            return Err(CutError::DegenerateTriangle);
        }
    }

    Ok(())
}

/// Performs basic structural validation of a mesh.
pub fn validate_mesh_integrity(
    mesh: &Mesh,
) -> Result<(), CutError> {
    mesh.validate()?;

    validate_finite_vertices(mesh)?;
    validate_non_degenerate(mesh)?;

    Ok(())
}

/// Validates a mesh intended to represent a closed solid.
pub fn validate_closed_solid(
    mesh: &Mesh,
) -> Result<(), CutError> {
    validate_mesh_integrity(mesh)?;

    mesh.validate_watertight()?;

    Ok(())
}
