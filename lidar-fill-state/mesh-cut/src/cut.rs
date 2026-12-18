
use core::prelude::rust_2021::*;

use crate::math::Vec3;
use crate::mesh::{Mesh, Triangle, CutError};

const CUT_EPSILON: f32 = 1.0e-5;
const CUT_EPSILON_SQUARED: f32 = CUT_EPSILON * CUT_EPSILON;

const MAX_CLIP_VERTICES: usize = 6;

/// A point together with its signed distance from the cutting surface.
#[derive(Clone, Copy, Default)]
struct ClipVertex {
    position: Vec3,
    distance: f32,
}

/// A triangle from the cutting surface.
#[derive(Clone, Copy)]
struct SurfaceTriangle {
    a: Vec3,
    b: Vec3,
    c: Vec3,
    normal: Vec3,
}

/// Calculates the closest point on a triangle.
fn closest_point_on_triangle(
    p: Vec3,
    a: Vec3,
    b: Vec3,
    c: Vec3,
) -> Vec3 {
    let ab = b.sub(a);
    let ac = c.sub(a);
    let ap = p.sub(a);

    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);

    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }

    let bp = p.sub(b);

    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);

    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }

    let vc = d1 * d4 - d3 * d2;

    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a.add(ab.mul(v));
    }

    let cp = p.sub(c);

    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);

    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }

    let vb = d5 * d2 - d1 * d6;

    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a.add(ac.mul(w));
    }

    let va = d3 * d6 - d5 * d4;

    if va <= 0.0 && (d4 - d3) >= 0.0
        && (d5 - d6) >= 0.0
    {
        let w = (d4 - d3)
            / ((d4 - d3) + (d5 - d6));

        return b.add(c.sub(b).mul(w));
    }

    let denominator = 1.0 / (va + vb + vc);

    let v = vb * denominator;
    let w = vc * denominator;

    a.add(ab.mul(v)).add(ac.mul(w))
}

/// Builds a cached representation of the cutting surface.
fn build_surface_triangles(
    surface: &Mesh,
    triangles: &mut [SurfaceTriangle; crate::mesh::MAX_TRIANGLES],
) -> Result<(), CutError> {
    if surface.triangle_count == 0 {
        return Err(CutError::InvalidMesh);
    }

    for i in 0..surface.triangle_count {
        let triangle = surface.triangles[i];

        let a = surface.vertices[triangle.indices[0] as usize];
        let b = surface.vertices[triangle.indices[1] as usize];
        let c = surface.vertices[triangle.indices[2] as usize];

        let normal = b.sub(a)
            .cross(c.sub(a))
            .normalized()
            .ok_or(CutError::DegenerateTriangle)?;

        triangles[i] = SurfaceTriangle {
            a,
            b,
            c,
            normal,
        };
    }

    Ok(())
}

/// Calculates the signed distance from a point to the nearest
/// oriented cutting-surface triangle.
///
/// Negative values are on the negative-normal side.
fn signed_surface_distance(
    point: Vec3,
    surface_triangles: &[SurfaceTriangle; crate::mesh::MAX_TRIANGLES],
    surface_triangle_count: usize,
) -> Result<f32, CutError> {
    let mut best_distance_squared = f32::MAX;
    let mut best_signed_distance = 0.0;
    let mut found = false;

    for i in 0..surface_triangle_count {
        let triangle = surface_triangles[i];

        let closest = closest_point_on_triangle(
            point,
            triangle.a,
            triangle.b,
            triangle.c,
        );

        let difference = point.sub(closest);
        let distance_squared = difference.length_squared();

        if !distance_squared.is_finite() {
            return Err(CutError::InvalidMesh);
        }

        if distance_squared < best_distance_squared {
            best_distance_squared = distance_squared;

            best_signed_distance =
                difference.dot(triangle.normal);

            found = true;
        }
    }

    if !found {
        return Err(CutError::InvalidMesh);
    }

    if !best_signed_distance.is_finite() {
        return Err(CutError::InvalidMesh);
    }

    if best_signed_distance.abs() <= CUT_EPSILON {
        best_signed_distance = 0.0;
    }

    Ok(best_signed_distance)
}

/// Adds a point to a polygon without introducing duplicate vertices.
fn add_polygon_point(
    points: &mut [ClipVertex; MAX_CLIP_VERTICES],
    count: &mut usize,
    point: ClipVertex,
) {
    for i in 0..*count {
        if points[i].position.distance_squared(point.position)
            <= CUT_EPSILON_SQUARED
        {
            return;
        }
    }

    if *count < MAX_CLIP_VERTICES {
        points[*count] = point;
        *count += 1;
    }
}

/// Calculates an intersection between two signed-distance values.
fn interpolate_clip_vertex(
    a: ClipVertex,
    b: ClipVertex,
) -> ClipVertex {
    let denominator = a.distance - b.distance;

    if denominator.abs() < 1.0e-12 {
        return a;
    }

    let mut t = a.distance / denominator;

    if t < 0.0 {
        t = 0.0;
    }

    if t > 1.0 {
        t = 1.0;
    }

    ClipVertex {
        position: a.position.add(
            b.position.sub(a.position).mul(t)
        ),
        distance: 0.0,
    }
}

/// Clips one original solid triangle against the negative side.
///
/// The resulting polygon retains the original triangle winding.
fn clip_triangle_negative(
    triangle: &Triangle,
    solid: &Mesh,
    surface_triangles: &[SurfaceTriangle; crate::mesh::MAX_TRIANGLES],
    surface_triangle_count: usize,
    output: &mut Mesh,
) -> Result<(), CutError> {
    let mut input = [ClipVertex::default(); 3];

    for i in 0..3 {
        let position =
            solid.vertices[triangle.indices[i] as usize];

        let distance = signed_surface_distance(
            position,
            surface_triangles,
            surface_triangle_count,
        )?;

        input[i] = ClipVertex {
            position,
            distance,
        };
    }

    let mut polygon = [ClipVertex::default(); MAX_CLIP_VERTICES];
    let mut polygon_count = 0usize;

    for i in 0..3 {
        let current = input[i];
        let next = input[(i + 1) % 3];

        let current_inside = current.distance <= 0.0;
        let next_inside = next.distance <= 0.0;

        if current_inside && next_inside {
            add_polygon_point(
                &mut polygon,
                &mut polygon_count,
                next,
            );
        } else if current_inside && !next_inside {
            let intersection =
                interpolate_clip_vertex(current, next);

            add_polygon_point(
                &mut polygon,
                &mut polygon_count,
                intersection,
            );
        } else if !current_inside && next_inside {
            let intersection =
                interpolate_clip_vertex(current, next);

            add_polygon_point(
                &mut polygon,
                &mut polygon_count,
                intersection,
            );

            add_polygon_point(
                &mut polygon,
                &mut polygon_count,
                next,
            );
        }
    }

    if polygon_count < 3 {
        return Ok(());
    }

    // Add polygon vertices to the output using welding.
    let mut indices = [0u16; MAX_CLIP_VERTICES];

    for i in 0..polygon_count {
        indices[i] = output.add_vertex_welded(
            polygon[i].position
        )?;
    }

    // Triangulate the clipped polygon using a fan.
    for i in 1..(polygon_count - 1) {
        let a = indices[0];
        let b = indices[i];
        let c = indices[i + 1];

        if a == b || b == c || c == a {
            continue;
        }

        let va = output.vertices[a as usize];
        let vb = output.vertices[b as usize];
        let vc = output.vertices[c as usize];

        let area_normal = vb.sub(va).cross(vc.sub(va));

        if area_normal.length_squared()
            <= CUT_EPSILON_SQUARED
        {
            continue;
        }

        output.add_triangle_unique(Triangle {
            indices: [a, b, c],
        })?;
    }

    Ok(())
}

/// Cuts a solid mesh and retains the negative-normal side.
///
/// # Arguments
///
/// * `solid` - Original watertight solid mesh.
/// * `surface` - Oriented, open cutting-surface mesh.
/// * `output` - Receives the resulting negative-side mesh.
///
/// # Behavior
///
/// - Retains the negative-normal side.
/// - Does not generate a cap.
/// - Preserves original triangle winding.
/// - Welds newly created vertices.
/// - Uses fixed-capacity storage.
/// - Does not allocate heap memory.
///
/// The output boundary along the cutting surface remains open.
pub fn cut_negative_side(
    solid: &Mesh,
    surface: &Mesh,
    output: &mut Mesh,
) -> Result<(), CutError> {
    solid.validate_watertight()?;
    surface.validate()?;

    if surface.triangle_count == 0 {
        return Err(CutError::InvalidMesh);
    }

    output.clear();

    output.set_weld_tolerance(
        solid.weld_tolerance()
    );

    let mut surface_triangles =
        [SurfaceTriangle {
            a: Vec3::ZERO,
            b: Vec3::ZERO,
            c: Vec3::ZERO,
            normal: Vec3::ZERO,
        }; crate::mesh::MAX_TRIANGLES];

    build_surface_triangles(
        surface,
        &mut surface_triangles,
    )?;

    for i in 0..solid.triangle_count {
        clip_triangle_negative(
            &solid.triangles[i],
            solid,
            &surface_triangles,
            surface.triangle_count,
            output,
        )?;
    }

    output.validate()?;

    Ok(())
}
