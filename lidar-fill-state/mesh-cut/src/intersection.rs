
use core::prelude::rust_2021::*;

use crate::math::Vec3;
use crate::mesh::{Mesh, Triangle, CutError};

const EPS: f32 = 1.0e-5;
const EPS2: f32 = EPS * EPS;

#[derive(Clone, Copy, Default, Debug)]
pub struct Segment {
    pub a: Vec3,
    pub b: Vec3,
}

fn validate_triangle_reference(
    triangle: &Triangle,
    mesh: &Mesh,
) -> Result<(), CutError> {
    for index in triangle.indices {
        if index as usize >= mesh.vertex_count {
            return Err(CutError::InvalidMesh);
        }
    }

    Ok(())
}

fn normal(
    triangle: &Triangle,
    mesh: &Mesh,
) -> Result<Vec3, CutError> {
    let a = mesh.vertices[triangle.indices[0] as usize];
    let b = mesh.vertices[triangle.indices[1] as usize];
    let c = mesh.vertices[triangle.indices[2] as usize];

    b.sub(a)
        .cross(c.sub(a))
        .normalized()
        .ok_or(CutError::DegenerateTriangle)
}

fn signed_distance(
    point: Vec3,
    plane_point: Vec3,
    plane_normal: Vec3,
) -> f32 {
    plane_normal.dot(point.sub(plane_point))
}

fn edge_plane_intersection(
    a: Vec3,
    b: Vec3,
    da: f32,
    db: f32,
) -> Option<Vec3> {
    if da.abs() <= EPS {
        return Some(a);
    }

    if db.abs() <= EPS {
        return Some(b);
    }

    if (da < 0.0) == (db < 0.0) {
        return None;
    }

    let denominator = da - db;

    if denominator.abs() < 1.0e-12 {
        return None;
    }

    let t = da / denominator;

    Some(a.add(b.sub(a).mul(t)))
}

fn add_unique(
    points: &mut [Vec3; 6],
    count: &mut usize,
    point: Vec3,
) {
    for i in 0..*count {
        if points[i].distance_squared(point) <= EPS2 {
            return;
        }
    }

    if *count < points.len() {
        points[*count] = point;
        *count += 1;
    }
}

fn point_in_triangle(
    p: Vec3,
    triangle: &Triangle,
    mesh: &Mesh,
) -> bool {
    let a = mesh.vertices[triangle.indices[0] as usize];
    let b = mesh.vertices[triangle.indices[1] as usize];
    let c = mesh.vertices[triangle.indices[2] as usize];

    let v0 = c.sub(a);
    let v1 = b.sub(a);
    let v2 = p.sub(a);

    let d00 = v0.dot(v0);
    let d01 = v0.dot(v1);
    let d02 = v0.dot(v2);
    let d11 = v1.dot(v1);
    let d12 = v1.dot(v2);

    let denominator = d00 * d11 - d01 * d01;

    if denominator.abs() < 1.0e-12 {
        return false;
    }

    let u = (d11 * d02 - d01 * d12) / denominator;
    let v = (d00 * d12 - d01 * d02) / denominator;

    u >= -EPS && v >= -EPS && u + v <= 1.0 + EPS
}

#[derive(Clone, Copy, Default)]
struct Point2 {
    x: f32,
    y: f32,
}

fn project(
    p: Vec3,
    drop_axis: usize,
) -> Point2 {
    match drop_axis {
        0 => Point2 { x: p.y, y: p.z },
        1 => Point2 { x: p.x, y: p.z },
        _ => Point2 { x: p.x, y: p.y },
    }
}

fn project_triangle(
    triangle: &Triangle,
    mesh: &Mesh,
    drop_axis: usize,
) -> [Point2; 3] {
    [
        project(
            mesh.vertices[triangle.indices[0] as usize],
            drop_axis,
        ),
        project(
            mesh.vertices[triangle.indices[1] as usize],
            drop_axis,
        ),
        project(
            mesh.vertices[triangle.indices[2] as usize],
            drop_axis,
        ),
    ]
}

fn separated_on_axis(
    a: &[Point2; 3],
    b: &[Point2; 3],
    edge_a: Point2,
    edge_b: Point2,
) -> bool {
    let axis_x = -(edge_b.y - edge_a.y);
    let axis_y = edge_b.x - edge_a.x;

    let mut min_a = f32::MAX;
    let mut max_a = -f32::MAX;
    let mut min_b = f32::MAX;
    let mut max_b = -f32::MAX;

    for i in 0..3 {
        let pa = a[i].x * axis_x + a[i].y * axis_y;
        let pb = b[i].x * axis_x + b[i].y * axis_y;

        if pa < min_a { min_a = pa; }
        if pa > max_a { max_a = pa; }

        if pb < min_b { min_b = pb; }
        if pb > max_b { max_b = pb; }
    }

    let axis_length = libm::sqrtf(
        axis_x * axis_x + axis_y * axis_y
    );

    let tolerance = EPS * axis_length;

    max_a < min_b - tolerance
        || max_b < min_a - tolerance
}

fn coplanar_triangles_overlap(
    ta: &Triangle,
    ma: &Mesh,
    tb: &Triangle,
    mb: &Mesh,
    normal: Vec3,
) -> bool {
    let ax = normal.x.abs();
    let ay = normal.y.abs();
    let az = normal.z.abs();

    let drop_axis = if ax >= ay && ax >= az {
        0
    } else if ay >= az {
        1
    } else {
        2
    };

    let a = project_triangle(ta, ma, drop_axis);
    let b = project_triangle(tb, mb, drop_axis);

    for i in 0..3 {
        if separated_on_axis(
            &a,
            &b,
            a[i],
            a[(i + 1) % 3],
        ) {
            return false;
        }

        if separated_on_axis(
            &b,
            &a,
            b[i],
            b[(i + 1) % 3],
        ) {
            return false;
        }
    }

    true
}

pub fn intersect_triangles(
    ta: &Triangle,
    ma: &Mesh,
    tb: &Triangle,
    mb: &Mesh,
) -> Result<Option<Segment>, CutError> {
    validate_triangle_reference(ta, ma)?;
    validate_triangle_reference(tb, mb)?;

    let na = normal(ta, ma)?;
    let nb = normal(tb, mb)?;

    let a = [
        ma.vertices[ta.indices[0] as usize],
        ma.vertices[ta.indices[1] as usize],
        ma.vertices[ta.indices[2] as usize],
    ];

    let b = [
        mb.vertices[tb.indices[0] as usize],
        mb.vertices[tb.indices[1] as usize],
        mb.vertices[tb.indices[2] as usize],
    ];

    let cross_normals = na.cross(nb);

    if cross_normals.length_squared() <= EPS2 {
        let distance = signed_distance(a[0], b[0], nb);

        if distance.abs() > EPS {
            return Ok(None);
        }

        if coplanar_triangles_overlap(
            ta,
            ma,
            tb,
            mb,
            na,
        ) {
            return Err(CutError::CoplanarOverlap);
        }

        return Ok(None);
    }

    let mut points = [Vec3::ZERO; 6];
    let mut count = 0usize;

    let mut distances_a = [0.0f32; 3];
    let mut distances_b = [0.0f32; 3];

    for i in 0..3 {
        distances_a[i] = signed_distance(a[i], b[0], nb);
        distances_b[i] = signed_distance(b[i], a[0], na);
    }

    let mut a_positive = true;
    let mut a_negative = true;

    for d in distances_a {
        if d <= EPS {
            a_positive = false;
        }

        if d >= -EPS {
            a_negative = false;
        }
    }

    if a_positive || a_negative {
        return Ok(None);
    }

    let mut b_positive = true;
    let mut b_negative = true;

    for d in distances_b {
        if d <= EPS {
            b_positive = false;
        }

        if d >= -EPS {
            b_negative = false;
        }
    }

    if b_positive || b_negative {
        return Ok(None);
    }

    for i in 0..3 {
        let j = (i + 1) % 3;

        if let Some(p) = edge_plane_intersection(
            a[i],
            a[j],
            distances_a[i],
            distances_a[j],
        ) {
            if point_in_triangle(p, tb, mb) {
                add_unique(&mut points, &mut count, p);
            }
        }
    }

    for i in 0..3 {
        let j = (i + 1) % 3;

        if let Some(p) = edge_plane_intersection(
            b[i],
            b[j],
            distances_b[i],
            distances_b[j],
        ) {
            if point_in_triangle(p, ta, ma) {
                add_unique(&mut points, &mut count, p);
            }
        }
    }

    if count < 2 {
        return Ok(None);
    }

    let mut best_distance = 0.0f32;
    let mut best_a = 0usize;
    let mut best_b = 1usize;

    for i in 0..count {
        for j in (i + 1)..count {
            let distance =
                points[i].distance_squared(points[j]);

            if distance > best_distance {
                best_distance = distance;
                best_a = i;
                best_b = j;
            }
        }
    }

    if best_distance <= EPS2 {
        return Ok(None);
    }

    Ok(Some(Segment {
        a: points[best_a],
        b: points[best_b],
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_triangle(vertices: [Vec3; 3]) -> Mesh {
        let mut mesh = Mesh::new();

        for vertex in vertices {
            mesh.add_vertex(vertex).unwrap();
        }

        mesh.add_triangle(Triangle {
            indices: [0, 1, 2],
        }).unwrap();

        mesh
    }

    
    #[test]
    fn rejects_invalid_triangle_indices() {
        let mesh = make_triangle([
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ]);

        let invalid = Triangle {
            indices: [0, 1, 99],
        };

        assert!(matches!(
            intersect_triangles(
                &invalid,
                &mesh,
                &mesh.triangles[0],
                &mesh,
            ),
            Err(CutError::InvalidMesh)
        ));
    }

    #[test]
    fn intersects_perpendicular_triangles() {
        let a = make_triangle([
            Vec3::new(-1.0, -1.0, 0.0),
            Vec3::new(1.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ]);

        let b = make_triangle([
            Vec3::new(0.0, -0.5, -1.0),
            Vec3::new(0.0, -0.5, 1.0),
            Vec3::new(0.0, 1.0, 0.0),
        ]);

        let result = intersect_triangles(
            &a.triangles[0], &a,
            &b.triangles[0], &b,
        ).unwrap();

        assert!(result.is_some());
    }

    #[test]
    fn parallel_disjoint_triangles() {
        let a = make_triangle([
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ]);

        let b = make_triangle([
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 1.0),
            Vec3::new(0.0, 1.0, 1.0),
        ]);

        assert!(
            intersect_triangles(
                &a.triangles[0], &a,
                &b.triangles[0], &b,
            ).unwrap().is_none()
        );
    }

    #[test]
    fn coplanar_disjoint_triangles() {
        let a = make_triangle([
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ]);

        let b = make_triangle([
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(3.0, 2.0, 0.0),
            Vec3::new(2.0, 3.0, 0.0),
        ]);

        assert!(
            intersect_triangles(
                &a.triangles[0], &a,
                &b.triangles[0], &b,
            ).unwrap().is_none()
        );
    }

    #[test]
    fn coplanar_overlapping_triangles() {
        let a = make_triangle([
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ]);

        let b = make_triangle([
            Vec3::new(0.5, 0.5, 0.0),
            Vec3::new(1.5, 0.5, 0.0),
            Vec3::new(0.5, 1.5, 0.0),
        ]);

        assert!(matches!(
            intersect_triangles(
                &a.triangles[0], &a,
                &b.triangles[0], &b,
            ),
            Err(CutError::CoplanarOverlap)
        ));
    }

    #[test]
    fn coplanar_touching_triangles() {
        let a = make_triangle([
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ]);

        let b = make_triangle([
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ]);

        assert!(matches!(
            intersect_triangles(
                &a.triangles[0], &a,
                &b.triangles[0], &b,
            ),
            Err(CutError::CoplanarOverlap)
        ));
    }

    #[test]
    fn rejects_separated_triangles() {
        let a = make_triangle([
            Vec3::new(-1.0, -1.0, 0.0),
            Vec3::new(1.0, -1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ]);

        let b = make_triangle([
            Vec3::new(10.0, 10.0, -1.0),
            Vec3::new(10.0, 10.0, 1.0),
            Vec3::new(11.0, 10.0, 0.0),
        ]);

        assert!(
            intersect_triangles(
                &a.triangles[0], &a,
                &b.triangles[0], &b,
            ).unwrap().is_none()
        );
    }
}
