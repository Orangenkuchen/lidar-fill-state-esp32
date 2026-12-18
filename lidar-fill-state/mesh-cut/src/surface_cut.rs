
use core::prelude::rust_2021::*;

use crate::math::Vec3;
use crate::mesh::{CutError, Mesh, Triangle};

const EPS: f32 = 1.0e-5;
const DISTANCE_TIE_EPS2: f32 = 1.0e-10;

/// Result of classifying a point relative to the oriented surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SurfaceSide {
    Negative,
    Positive,
    OnSurface,
}

#[derive(Clone, Copy)]
struct ClosestPoint {
    distance_squared: f32,
    signed_distance: f32,
}

fn valid_point(point: Vec3) -> bool {
    point.x.is_finite()
        && point.y.is_finite()
        && point.z.is_finite()
}

fn triangle_vertices(
    triangle: &Triangle,
    mesh: &Mesh,
) -> [Vec3; 3] {
    [
        mesh.vertices[triangle.indices[0] as usize],
        mesh.vertices[triangle.indices[1] as usize],
        mesh.vertices[triangle.indices[2] as usize],
    ]
}

fn closest_point_on_triangle(
    p: Vec3,
    a: Vec3,
    b: Vec3,
    c: Vec3,
) -> Result<Vec3, CutError> {
    let ab = b.sub(a);
    let ac = c.sub(a);
    let ap = p.sub(a);

    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);

    if d1 <= 0.0 && d2 <= 0.0 {
        return Ok(a);
    }

    let bp = p.sub(b);
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);

    if d3 >= 0.0 && d4 <= d3 {
        return Ok(b);
    }

    let vc = d1 * d4 - d3 * d2;

    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denominator = d1 - d3;

        if denominator.abs() < 1.0e-12 {
            return Err(CutError::DegenerateTriangle);
        }

        return Ok(a.add(ab.mul(d1 / denominator)));
    }

    let cp = p.sub(c);
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);

    if d6 >= 0.0 && d5 <= d6 {
        return Ok(c);
    }

    let vb = d5 * d2 - d1 * d6;

    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denominator = d2 - d6;

        if denominator.abs() < 1.0e-12 {
            return Err(CutError::DegenerateTriangle);
        }

        return Ok(a.add(ac.mul(d2 / denominator)));
    }

    let va = d3 * d6 - d5 * d4;

    if va <= 0.0
        && d4 - d3 >= 0.0
        && d5 - d6 >= 0.0
    {
        let numerator = d4 - d3;
        let denominator = numerator + d5 - d6;

        if denominator.abs() < 1.0e-12 {
            return Err(CutError::DegenerateTriangle);
        }

        return Ok(b.add(c.sub(b).mul(numerator / denominator)));
    }

    let denominator = va + vb + vc;

    if !denominator.is_finite()
        || denominator.abs() < 1.0e-12
    {
        return Err(CutError::DegenerateTriangle);
    }

    let inverse = 1.0 / denominator;

    let v = vb * inverse;
    let w = vc * inverse;

    let result = a.add(ab.mul(v)).add(ac.mul(w));

    if !valid_point(result) {
        return Err(CutError::InvalidMesh);
    }

    Ok(result)
}

fn evaluate_triangle(
    point: Vec3,
    triangle: &Triangle,
    surface: &Mesh,
) -> Result<ClosestPoint, CutError> {
    let vertices = triangle_vertices(triangle, surface);

    let a = vertices[0];
    let b = vertices[1];
    let c = vertices[2];

    let normal = b.sub(a)
        .cross(c.sub(a))
        .normalized()
        .ok_or(CutError::DegenerateTriangle)?;

    let closest = closest_point_on_triangle(
        point,
        a,
        b,
        c,
    )?;

    let difference = point.sub(closest);

    let distance_squared = difference.length_squared();
    let signed_distance = normal.dot(difference);

    if !distance_squared.is_finite()
        || !signed_distance.is_finite()
    {
        return Err(CutError::InvalidMesh);
    }

    Ok(ClosestPoint {
        distance_squared,
        signed_distance,
    })
}

/// Classifies a point against the nearest oriented surface triangle.
///
/// Equidistant triangles with opposing classifications produce
/// KeepPointAmbiguous rather than an arbitrary classification.
pub fn classify_point(
    point: Vec3,
    surface: &Mesh,
) -> Result<SurfaceSide, CutError> {
    if !valid_point(point) {
        return Err(CutError::InvalidMesh);
    }

    surface.validate()?;

    if surface.triangle_count == 0 {
        return Err(CutError::InvalidMesh);
    }

    let mut best_distance = f32::MAX;
    let mut best_signed_distance = 0.0f32;

    let mut found = false;
    let mut ambiguous = false;

    for i in 0..surface.triangle_count {
        let result = evaluate_triangle(
            point,
            &surface.triangles[i],
            surface,
        )?;

        if result.distance_squared
            < best_distance - DISTANCE_TIE_EPS2
        {
            best_distance = result.distance_squared;
            best_signed_distance = result.signed_distance;

            found = true;
            ambiguous = false;
        } else if found
            && (result.distance_squared - best_distance).abs()
                <= DISTANCE_TIE_EPS2
        {
            let old_negative = best_signed_distance < -EPS;
            let old_positive = best_signed_distance > EPS;

            let new_negative = result.signed_distance < -EPS;
            let new_positive = result.signed_distance > EPS;

            if (old_negative && new_positive)
                || (old_positive && new_negative)
            {
                ambiguous = true;
            }
        }
    }

    if !found {
        return Err(CutError::InvalidMesh);
    }

    if ambiguous {
        return Err(CutError::KeepPointAmbiguous);
    }

    if best_distance <= EPS * EPS {
        return Ok(SurfaceSide::OnSurface);
    }

    if best_signed_distance < -EPS {
        Ok(SurfaceSide::Negative)
    } else if best_signed_distance > EPS {
        Ok(SurfaceSide::Positive)
    } else {
        Ok(SurfaceSide::OnSurface)
    }
}

/// Returns true when the point is on the negative-normal side.
pub fn is_negative_side(
    point: Vec3,
    surface: &Mesh,
) -> Result<bool, CutError> {
    match classify_point(point, surface)? {
        SurfaceSide::Negative => Ok(true),
        SurfaceSide::Positive => Ok(false),
        SurfaceSide::OnSurface => Err(CutError::KeepPointAmbiguous),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_plane() -> Mesh {
        let mut mesh = Mesh::new();

        let vertices = [
            Vec3::new(-2.0, -2.0, 0.0),
            Vec3::new(2.0, -2.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(-2.0, 2.0, 0.0),
        ];

        for vertex in vertices {
            mesh.add_vertex(vertex).unwrap();
        }

        mesh.add_triangle(Triangle {
            indices: [0, 1, 2],
        }).unwrap();

        mesh.add_triangle(Triangle {
            indices: [0, 2, 3],
        }).unwrap();

        mesh
    }

    #[test]
    fn classifies_negative_side() {
        let plane = make_plane();

        assert_eq!(
            classify_point(Vec3::new(0.0, 0.0, -1.0), &plane),
            Ok(SurfaceSide::Negative)
        );
    }

    #[test]
    fn classifies_positive_side() {
        let plane = make_plane();

        assert_eq!(
            classify_point(Vec3::new(0.0, 0.0, 1.0), &plane),
            Ok(SurfaceSide::Positive)
        );
    }

    #[test]
    fn classifies_surface_point() {
        let plane = make_plane();

        assert_eq!(
            classify_point(Vec3::ZERO, &plane),
            Ok(SurfaceSide::OnSurface)
        );
    }

    #[test]
    fn classifies_point_near_shared_edge() {
        let plane = make_plane();

        assert_eq!(
            classify_point(
                Vec3::new(0.0, 0.0, -0.5),
                &plane,
            ),
            Ok(SurfaceSide::Negative)
        );
    }

    #[test]
    fn negative_side_helper() {
        let plane = make_plane();

        assert_eq!(
            is_negative_side(
                Vec3::new(0.0, 0.0, -1.0),
                &plane,
            ),
            Ok(true)
        );

        assert_eq!(
            is_negative_side(
                Vec3::new(0.0, 0.0, 1.0),
                &plane,
            ),
            Ok(false)
        );
    }

    #[test]
    fn rejects_empty_surface() {
        let plane = Mesh::new();

        assert_eq!(
            classify_point(Vec3::ZERO, &plane),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_non_finite_query_point() {
        let plane = make_plane();

        assert_eq!(
            classify_point(
                Vec3::new(f32::NAN, 0.0, 0.0),
                &plane,
            ),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_surface_with_invalid_geometry() {
        let mut plane = make_plane();

        plane.vertices[0].x = f32::INFINITY;

        assert_eq!(
            classify_point(Vec3::ZERO, &plane),
            Err(CutError::InvalidMesh)
        );
    }
}
