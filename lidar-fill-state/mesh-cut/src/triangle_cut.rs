
use core::prelude::rust_2021::*;

use crate::math::Vec3;
use crate::mesh::CutError;

const EPS: f32 = 1.0e-5;
const MAX_POLYGON_VERTICES: usize = 5;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct TrianglePiece {
    pub vertices: [Vec3; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TriangleCutResult {
    pub pieces: [TrianglePiece; 3],
    pub piece_count: usize,
    pub cut_points: [Vec3; 2],
}

#[derive(Clone, Copy)]
struct BoundaryPoint {
    point: Vec3,
    parameter: f32,
}

fn same_point(a: Vec3, b: Vec3) -> bool {
    a.distance_squared(b) <= EPS * EPS
}

fn valid_point(p: Vec3) -> bool {
    p.x.is_finite()
        && p.y.is_finite()
        && p.z.is_finite()
}

fn point_on_segment(
    p: Vec3,
    a: Vec3,
    b: Vec3,
) -> bool {
    let ab = b.sub(a);
    let ap = p.sub(a);

    let length_squared = ab.length_squared();

    if length_squared <= EPS * EPS {
        return false;
    }

    let t = ap.dot(ab) / length_squared;

    if t < -EPS || t > 1.0 + EPS {
        return false;
    }

    let closest = a.add(ab.mul(t.clamp(0.0, 1.0)));

    closest.distance_squared(p) <= EPS * EPS
}

/// Finds a point's position along the oriented triangle boundary.
///
/// The perimeter parameter runs from 0 to 3:
/// edge 0, edge 1, then edge 2.
fn boundary_parameter(
    point: Vec3,
    triangle: &[Vec3; 3],
) -> Result<f32, CutError> {
    for i in 0..3 {
        let j = (i + 1) % 3;

        let a = triangle[i];
        let b = triangle[j];

        if !point_on_segment(point, a, b) {
            continue;
        }

        let edge = b.sub(a);
        let denominator = edge.length_squared();

        let t = point.sub(a).dot(edge) / denominator;

        return Ok(i as f32 + t.clamp(0.0, 1.0));
    }

    Err(CutError::InvalidMesh)
}

fn make_piece(
    a: Vec3,
    b: Vec3,
    c: Vec3,
) -> Result<TrianglePiece, CutError> {
    let cross = b.sub(a).cross(c.sub(a));

    if cross.length_squared() <= 1.0e-20 {
        return Err(CutError::DegenerateTriangle);
    }

    Ok(TrianglePiece {
        vertices: [a, b, c],
    })
}

/// Sorts boundary points and removes duplicate positions.
fn build_boundary(
    triangle: &[Vec3; 3],
    cut_a: Vec3,
    cut_b: Vec3,
) -> Result<([BoundaryPoint; MAX_POLYGON_VERTICES], usize), CutError> {
    let mut points = [
        BoundaryPoint {
            point: Vec3::ZERO,
            parameter: 0.0,
        };
        MAX_POLYGON_VERTICES
    ];

    let mut count = 0usize;

    for i in 0..3 {
        points[count] = BoundaryPoint {
            point: triangle[i],
            parameter: i as f32,
        };

        count += 1;
    }

    let parameter_a = boundary_parameter(cut_a, triangle)?;
    let parameter_b = boundary_parameter(cut_b, triangle)?;

    points[count] = BoundaryPoint {
        point: cut_a,
        parameter: parameter_a,
    };
    count += 1;

    points[count] = BoundaryPoint {
        point: cut_b,
        parameter: parameter_b,
    };
    count += 1;

    // Insertion sort.
    for i in 1..count {
        let value = points[i];
        let mut j = i;

        while j > 0
            && points[j - 1].parameter > value.parameter
        {
            points[j] = points[j - 1];
            j -= 1;
        }

        points[j] = value;
    }

    // Remove duplicate geometric positions.
    // Compare against all previously retained points because
    // perimeter parameters 0 and 3 represent the same vertex.
    let mut unique = [points[0]; MAX_POLYGON_VERTICES];
    let mut unique_count = 0usize;

    for i in 0..count {
        let mut duplicate = false;

        for j in 0..unique_count {
            if same_point(points[i].point, unique[j].point) {
                duplicate = true;
                break;
            }
        }

        if !duplicate {
            unique[unique_count] = points[i];
            unique_count += 1;
        }
    }

    Ok((unique, unique_count))
}

/// Builds one polygon path along the triangle boundary.
fn build_path(
    boundary: &[BoundaryPoint; MAX_POLYGON_VERTICES],
    boundary_count: usize,
    start: usize,
    end: usize,
) -> Result<[Vec3; MAX_POLYGON_VERTICES], CutError> {
    let mut polygon = [Vec3::ZERO; MAX_POLYGON_VERTICES];

    let mut count = 0usize;
    let mut current = start;

    loop {
        if count >= MAX_POLYGON_VERTICES {
            return Err(CutError::CapacityExceeded);
        }

        polygon[count] = boundary[current].point;
        count += 1;

        if current == end {
            break;
        }

        current = (current + 1) % boundary_count;
    }

    if count < 3 {
        return Err(CutError::DegenerateTriangle);
    }

    Ok(polygon)
}

/// Triangulates a convex polygon using a winding-preserving fan.
fn triangulate_polygon(
    polygon: &[Vec3; MAX_POLYGON_VERTICES],
    count: usize,
    result: &mut TriangleCutResult,
) -> Result<(), CutError> {
    if count < 3 {
        return Err(CutError::DegenerateTriangle);
    }

    for i in 1..count - 1 {
        if result.piece_count >= result.pieces.len() {
            return Err(CutError::CapacityExceeded);
        }

        let piece = make_piece(
            polygon[0],
            polygon[i],
            polygon[i + 1],
        )?;

        result.pieces[result.piece_count] = piece;
        result.piece_count += 1;
    }

    Ok(())
}

/// Splits a triangle using a segment whose endpoints lie
/// on the triangle boundary.
///
/// Both resulting polygons preserve the original triangle winding.
/// The output contains at most three triangles.
pub fn cut_triangle(
    triangle: [Vec3; 3],
    cut_a: Vec3,
    cut_b: Vec3,
) -> Result<TriangleCutResult, CutError> {
    for point in triangle {
        if !valid_point(point) {
            return Err(CutError::InvalidMesh);
        }
    }

    if !valid_point(cut_a) || !valid_point(cut_b) {
        return Err(CutError::InvalidMesh);
    }

    let normal = triangle[1].sub(triangle[0])
        .cross(triangle[2].sub(triangle[0]));

    if !normal.length_squared().is_finite()
        || normal.length_squared() <= EPS * EPS
    {
        return Err(CutError::DegenerateTriangle);
    }

    if same_point(cut_a, cut_b) {
        return Err(CutError::DegenerateTriangle);
    }

    // Ensure the cut segment lies in the triangle's plane.
    let unit_normal = normal.normalized()
        .ok_or(CutError::DegenerateTriangle)?;

    let distance_a = unit_normal.dot(cut_a.sub(triangle[0]));
    let distance_b = unit_normal.dot(cut_b.sub(triangle[0]));

    if distance_a.abs() > EPS || distance_b.abs() > EPS {
        return Err(CutError::InvalidMesh);
    }

    let (boundary, boundary_count) = build_boundary(
        &triangle,
        cut_a,
        cut_b,
    )?;

    let mut index_a = usize::MAX;
    let mut index_b = usize::MAX;

    for i in 0..boundary_count {
        if same_point(boundary[i].point, cut_a) {
            index_a = i;
        }

        if same_point(boundary[i].point, cut_b) {
            index_b = i;
        }
    }

    if index_a == usize::MAX || index_b == usize::MAX {
        return Err(CutError::InvalidMesh);
    }

    if index_a == index_b {
        return Err(CutError::DegenerateTriangle);
    }

    let mut result = TriangleCutResult {
        pieces: [TrianglePiece::default(); 3],
        piece_count: 0,
        cut_points: [cut_a, cut_b],
    };

    // First polygon follows the boundary from A to B.
    let polygon_a = build_path(
        &boundary,
        boundary_count,
        index_a,
        index_b,
    )?;

    let count_a = {
        let mut count = 0;
        let mut current = index_a;

        loop {
            count += 1;

            if current == index_b {
                break;
            }

            current = (current + 1) % boundary_count;
        }

        count
    };

    triangulate_polygon(
        &polygon_a,
        count_a,
        &mut result,
    )?;

    // Second polygon follows the remaining boundary from B to A.
    let polygon_b = build_path(
        &boundary,
        boundary_count,
        index_b,
        index_a,
    )?;

    let count_b = {
        let mut count = 0;
        let mut current = index_b;

        loop {
            count += 1;

            if current == index_a {
                break;
            }

            current = (current + 1) % boundary_count;
        }

        count
    };

    triangulate_polygon(
        &polygon_b,
        count_b,
        &mut result,
    )?;

    if result.piece_count == 0 || result.piece_count > 3 {
        return Err(CutError::InvalidMesh);
    }

    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn triangle() -> [Vec3; 3] {
        [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ]
    }

    #[test]
    fn splits_triangle_into_three_pieces() {
        let result = cut_triangle(
            triangle(),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ).unwrap();

        assert_eq!(result.piece_count, 3);
    }

    #[test]
    fn preserves_original_winding() {
        let source = triangle();

        let original_normal = source[1].sub(source[0])
            .cross(source[2].sub(source[0]));

        let result = cut_triangle(
            source,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ).unwrap();

        for i in 0..result.piece_count {
            let p = result.pieces[i].vertices;

            let normal = p[1].sub(p[0])
                .cross(p[2].sub(p[0]));

            assert!(normal.dot(original_normal) > 0.0);
        }
    }

    #[test]
    fn supports_vertex_as_cut_endpoint() {
        let result = cut_triangle(
            triangle(),
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
        ).unwrap();

        assert!(result.piece_count >= 1);
        assert!(result.piece_count <= 3);
    }

    #[test]
    fn rejects_identical_cut_points() {
        assert_eq!(
            cut_triangle(
                triangle(),
                Vec3::ZERO,
                Vec3::ZERO,
            ),
            Err(CutError::DegenerateTriangle)
        );
    }

    #[test]
    fn rejects_cut_outside_boundary() {
        assert_eq!(
            cut_triangle(
                triangle(),
                Vec3::new(3.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_non_finite_points() {
        assert_eq!(
            cut_triangle(
                triangle(),
                Vec3::new(f32::NAN, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_degenerate_triangle() {
        let degenerate = [
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
        ];

        assert_eq!(
            cut_triangle(
                degenerate,
                Vec3::new(0.5, 0.0, 0.0),
                Vec3::new(1.5, 0.0, 0.0),
            ),
            Err(CutError::DegenerateTriangle)
        );
    }

    // ADD THE NEW CODE BELOW
    fn triangle_area(vertices: [Vec3; 3]) -> f32 {
        vertices[1]
            .sub(vertices[0])
            .cross(vertices[2].sub(vertices[0]))
            .length_squared()
            .sqrt()
            * 0.5
    }

    #[test]
    fn preserves_total_area() {
        let source = triangle();

        let result = cut_triangle(
            source,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ).unwrap();

        let original_area = triangle_area(source);
        let mut result_area = 0.0;

        for i in 0..result.piece_count {
            result_area += triangle_area(
                result.pieces[i].vertices,
            );
        }

        assert!(
            (original_area - result_area).abs() < 1.0e-5
        );
    }
}
