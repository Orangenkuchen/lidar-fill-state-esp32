
use core::prelude::rust_2021::*;

use crate::clip::{clip_mesh, ClipSide};
use crate::math::Vec3;
use crate::mesh::{CutError, Mesh};

/// Result of splitting a mesh with an oriented plane.
pub struct SplitResult {
    pub negative: Mesh,
    pub positive: Mesh,
}

impl SplitResult {
    pub const fn new() -> Self {
        Self {
            negative: Mesh::new(),
            positive: Mesh::new(),
        }
    }
}

/// Splits a mesh into negative and positive plane sides.
///
/// Both outputs preserve source triangle winding.
/// Neither output is guaranteed to be watertight.
pub fn split_mesh(
    source: &Mesh,
    plane_point: Vec3,
    plane_normal: Vec3,
    negative: &mut Mesh,
    positive: &mut Mesh,
) -> Result<(), CutError> {
    source.validate()?;

    let normal = plane_normal
        .normalized()
        .ok_or(CutError::InvalidMesh)?;

    // Reject aliasing of the two output objects is a caller
    // responsibility because Rust's mutable references
    // normally prevent it.

    clip_mesh(
        source,
        negative,
        plane_point,
        normal,
        ClipSide::Negative,
    )?;

    clip_mesh(
        source,
        positive,
        plane_point,
        normal,
        ClipSide::Positive,
    )?;

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::Triangle;

    fn make_triangle() -> Mesh {
        let mut mesh = Mesh::new();

        mesh.add_vertex(Vec3::new(-1.0, -1.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(1.0, -1.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(0.0, 1.0, 0.0)).unwrap();

        mesh.add_triangle(Triangle {
            indices: [0, 1, 2],
        }).unwrap();

        mesh
    }

    #[test]
    fn splits_triangle_into_two_sides() {
        let source = make_triangle();

        let mut negative = Mesh::new();
        let mut positive = Mesh::new();

        split_mesh(
            &source,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            &mut negative,
            &mut positive,
        ).unwrap();

        assert_eq!(negative.triangle_count, 1);
        assert_eq!(positive.triangle_count, 1);

        assert!(negative.validate().is_ok());
        assert!(positive.validate().is_ok());
    }

    #[test]
    fn rejects_zero_normal() {
        let source = make_triangle();

        let mut negative = Mesh::new();
        let mut positive = Mesh::new();

        assert_eq!(
            split_mesh(
                &source,
                Vec3::ZERO,
                Vec3::ZERO,
                &mut negative,
                &mut positive,
            ),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn clears_previous_outputs() {
        let source = make_triangle();

        let mut negative = make_triangle();
        let mut positive = make_triangle();

        split_mesh(
            &source,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            &mut negative,
            &mut positive,
        ).unwrap();

        assert_eq!(negative.triangle_count, 1);
        assert_eq!(positive.triangle_count, 1);
    }
}
