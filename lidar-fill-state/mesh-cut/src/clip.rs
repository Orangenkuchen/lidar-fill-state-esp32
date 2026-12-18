
use core::prelude::rust_2021::*;

use crate::math::Vec3;
use crate::mesh::{CutError, Mesh, Triangle};

const EPS: f32 = 1.0e-5;
const MAX_POLYGON_VERTICES: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ClipSide {
    Negative,
    Positive,
}

fn signed_distance(
    point: Vec3,
    plane_point: Vec3,
    plane_normal: Vec3,
) -> f32 {
    plane_normal.dot(point.sub(plane_point))
}

fn inside(distance: f32, side: ClipSide) -> bool {
    match side {
        ClipSide::Negative => distance <= EPS,
        ClipSide::Positive => distance >= -EPS,
    }
}

fn interpolate(
    a: Vec3,
    b: Vec3,
    da: f32,
    db: f32,
) -> Result<Vec3, CutError> {
    let denominator = da - db;

    if denominator.abs() < 1.0e-12 {
        return Err(CutError::InvalidMesh);
    }

    let t = (da / denominator).clamp(0.0, 1.0);

    Ok(a.add(b.sub(a).mul(t)))
}

fn add_unique(
    points: &mut [Vec3; MAX_POLYGON_VERTICES],
    count: &mut usize,
    point: Vec3,
) {
    for i in 0..*count {
        if points[i].distance_squared(point) <= EPS * EPS {
            return;
        }
    }

    if *count < MAX_POLYGON_VERTICES {
        points[*count] = point;
        *count += 1;
    }
}

/// Clips one triangle against a plane.
///
/// The input triangle's winding is preserved.
pub fn clip_triangle(
    triangle: &Triangle,
    source: &Mesh,
    plane_point: Vec3,
    plane_normal: Vec3,
    side: ClipSide,
    output: &mut Mesh,
) -> Result<(), CutError> {
    source.validate()?;

    let normal = plane_normal
        .normalized()
        .ok_or(CutError::InvalidMesh)?;

    let mut polygon = [Vec3::ZERO; MAX_POLYGON_VERTICES];
    let mut count = 0usize;

    let mut vertices = [Vec3::ZERO; 3];
    let mut distances = [0.0f32; 3];

    for i in 0..3 {
        let index = triangle.indices[i] as usize;

        if index >= source.vertex_count {
            return Err(CutError::InvalidMesh);
        }

        vertices[i] = source.vertices[index];

        distances[i] = signed_distance(
            vertices[i],
            plane_point,
            normal,
        );
    }

    for i in 0..3 {
        let j = (i + 1) % 3;

        let a = vertices[i];
        let b = vertices[j];

        let da = distances[i];
        let db = distances[j];

        let a_inside = inside(da, side);
        let b_inside = inside(db, side);

        if a_inside {
            add_unique(&mut polygon, &mut count, a);
        }

        if a_inside != b_inside {
            let intersection = interpolate(a, b, da, db)?;

            add_unique(
                &mut polygon,
                &mut count,
                intersection,
            );
        }
    }

    if count < 3 {
        return Ok(());
    }

    let mut indices = [0u16; MAX_POLYGON_VERTICES];

    for i in 0..count {
        indices[i] = output.add_vertex_welded(polygon[i])?;
    }

    for i in 1..count - 1 {
        output.add_triangle_unique(Triangle {
            indices: [
                indices[0],
                indices[i],
                indices[i + 1],
            ],
        })?;
    }

    Ok(())
}

/// Clips an entire mesh against an oriented plane.
///
/// The output is cleared before processing.
/// Shared vertices are welded using output tolerance.
pub fn clip_mesh(
    source: &Mesh,
    output: &mut Mesh,
    plane_point: Vec3,
    plane_normal: Vec3,
    side: ClipSide,
) -> Result<(), CutError> {
    source.validate()?;

    if !plane_point.x.is_finite()
        || !plane_point.y.is_finite()
        || !plane_point.z.is_finite()
    {
        return Err(CutError::InvalidMesh);
    }

    let normal = plane_normal
        .normalized()
        .ok_or(CutError::InvalidMesh)?;

    output.clear();

    for i in 0..source.triangle_count {
        clip_triangle(
            &source.triangles[i],
            source,
            plane_point,
            normal,
            side,
            output,
        )?;
    }

    output.validate()
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn clips_negative_side() {
        let source = make_triangle();
        let mut output = Mesh::new();

        clip_triangle(
            &source.triangles[0],
            &source,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            ClipSide::Negative,
            &mut output,
        ).unwrap();

        assert_eq!(output.triangle_count, 1);
        assert!(output.validate().is_ok());
    }

    #[test]
    fn clips_positive_side() {
        let source = make_triangle();
        let mut output = Mesh::new();

        clip_triangle(
            &source.triangles[0],
            &source,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            ClipSide::Positive,
            &mut output,
        ).unwrap();

        assert_eq!(output.triangle_count, 1);
        assert!(output.validate().is_ok());
    }

    #[test]
    fn rejects_zero_normal() {
        let source = make_triangle();
        let mut output = Mesh::new();

        assert_eq!(
            clip_triangle(
                &source.triangles[0],
                &source,
                Vec3::ZERO,
                Vec3::ZERO,
                ClipSide::Negative,
                &mut output,
            ),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn preserves_original_winding() {
        let source = make_triangle();
        let mut output = Mesh::new();

        clip_triangle(
            &source.triangles[0],
            &source,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            ClipSide::Negative,
            &mut output,
        ).unwrap();

        let original = source.triangles[0];
        let clipped = output.triangles[0];

        let a = source.vertices[original.indices[0] as usize];
        let b = source.vertices[original.indices[1] as usize];
        let c = source.vertices[original.indices[2] as usize];

        let oa = output.vertices[clipped.indices[0] as usize];
        let ob = output.vertices[clipped.indices[1] as usize];
        let oc = output.vertices[clipped.indices[2] as usize];

        let original_normal = b.sub(a).cross(c.sub(a));
        let clipped_normal = ob.sub(oa).cross(oc.sub(oa));

        assert!(original_normal.dot(clipped_normal) > 0.0);
    }

    #[test]
    fn clips_entire_mesh() {
        let source = make_triangle();
        let mut output = Mesh::new();

        clip_mesh(
            &source,
            &mut output,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            ClipSide::Negative,
        ).unwrap();

        assert_eq!(output.triangle_count, 1);
        assert!(output.validate().is_ok());
    }

    #[test]
    fn clips_entire_mesh_positive_side() {
        let source = make_triangle();
        let mut output = Mesh::new();

        clip_mesh(
            &source,
            &mut output,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            ClipSide::Positive,
        ).unwrap();

        assert_eq!(output.triangle_count, 1);
        assert!(output.validate().is_ok());
    }

    #[test]
    fn rejects_empty_mesh() {
        let source = Mesh::new();
        let mut output = Mesh::new();

        assert_eq!(
            clip_mesh(
                &source,
                &mut output,
                Vec3::ZERO,
                Vec3::new(1.0, 0.0, 0.0),
                ClipSide::Negative,
            ),
            Ok(())
        );

        assert_eq!(output.triangle_count, 0);
    }

    #[test]
    fn clears_previous_output() {
        let source = make_triangle();
        let mut output = make_triangle();

        clip_mesh(
            &source,
            &mut output,
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            ClipSide::Negative,
        ).unwrap();

        assert_eq!(output.triangle_count, 1);
        assert!(output.validate().is_ok());
    }

    #[test]
    fn rejects_invalid_plane_normal() {
        let source = make_triangle();
        let mut output = Mesh::new();

        assert_eq!(
            clip_mesh(
                &source,
                &mut output,
                Vec3::ZERO,
                Vec3::ZERO,
                ClipSide::Negative,
            ),
            Err(CutError::InvalidMesh)
        );
    }
}
