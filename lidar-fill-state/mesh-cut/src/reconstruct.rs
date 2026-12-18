
use core::prelude::rust_2021::*;

use crate::math::Vec3;
use crate::mesh::{CutError, Mesh, Triangle};

const DEFAULT_EPS: f32 = 1.0e-5;
const DEGENERATE_EPSILON_SQUARED: f32 = 1.0e-20;

fn valid_point(point: Vec3) -> bool {
    point.x.is_finite()
        && point.y.is_finite()
        && point.z.is_finite()
}

fn same_point(
    a: Vec3,
    b: Vec3,
    tolerance_squared: f32,
) -> Result<bool, CutError> {
    let distance = a.distance_squared(b);

    if !distance.is_finite() {
        return Err(CutError::InvalidMesh);
    }

    Ok(distance <= tolerance_squared)
}

fn find_or_add_vertex(
    mesh: &mut Mesh,
    point: Vec3,
    tolerance_squared: f32,
) -> Result<u16, CutError> {
    for i in 0..mesh.vertex_count {
        if same_point(
            mesh.vertices[i],
            point,
            tolerance_squared,
        )? {
            return Ok(i as u16);
        }
    }

    mesh.add_vertex(point)
}

fn triangle_exists(
    mesh: &Mesh,
    a: u16,
    b: u16,
    c: u16,
) -> bool {
    for i in 0..mesh.triangle_count {
        let v = mesh.triangles[i].indices;

        if (v[0] == a && v[1] == b && v[2] == c)
            || (v[0] == b && v[1] == c && v[2] == a)
            || (v[0] == c && v[1] == a && v[2] == b)
            || (v[0] == a && v[1] == c && v[2] == b)
            || (v[0] == c && v[1] == b && v[2] == a)
            || (v[0] == b && v[1] == a && v[2] == c)
        {
            return true;
        }
    }

    false
}

fn add_triangle(
    output: &mut Mesh,
    a: Vec3,
    b: Vec3,
    c: Vec3,
    tolerance_squared: f32,
) -> Result<(), CutError> {
    if !valid_point(a)
        || !valid_point(b)
        || !valid_point(c)
    {
        return Err(CutError::InvalidMesh);
    }

    let cross = b.sub(a).cross(c.sub(a));
    let area_squared = cross.length_squared();

    if !area_squared.is_finite() {
        return Err(CutError::InvalidMesh);
    }

    if area_squared <= DEGENERATE_EPSILON_SQUARED {
        return Ok(());
    }

    let ia = find_or_add_vertex(
        output,
        a,
        tolerance_squared,
    )?;

    let ib = find_or_add_vertex(
        output,
        b,
        tolerance_squared,
    )?;

    let ic = find_or_add_vertex(
        output,
        c,
        tolerance_squared,
    )?;

    if ia == ib || ib == ic || ic == ia {
        return Ok(());
    }

    if triangle_exists(output, ia, ib, ic) {
        return Ok(());
    }

    output.add_triangle(Triangle {
        indices: [ia, ib, ic],
    })
}

/// Reconstructs a mesh using the default welding tolerance.
pub fn reconstruct_mesh(
    source: &Mesh,
    output: &mut Mesh,
) -> Result<(), CutError> {
    reconstruct_mesh_with_tolerance(
        source,
        output,
        DEFAULT_EPS,
    )
}

/// Reconstructs a mesh while welding nearby vertices.
///
/// Duplicate triangles are removed regardless of winding.
/// Original triangle winding is preserved for retained triangles.
pub fn reconstruct_mesh_with_tolerance(
    source: &Mesh,
    output: &mut Mesh,
    tolerance: f32,
) -> Result<(), CutError> {
    if !tolerance.is_finite() || tolerance <= 0.0 {
        return Err(CutError::InvalidMesh);
    }

    let tolerance_squared = tolerance * tolerance;

    if !tolerance_squared.is_finite() {
        return Err(CutError::InvalidMesh);
    }

    source.validate()?;

    let mut reconstructed = Mesh::new();

    reconstructed.set_weld_tolerance(tolerance);

    for i in 0..source.triangle_count {
        let triangle = source.triangles[i];

        let a = source.vertices[triangle.indices[0] as usize];
        let b = source.vertices[triangle.indices[1] as usize];
        let c = source.vertices[triangle.indices[2] as usize];

        add_triangle(
            &mut reconstructed,
            a,
            b,
            c,
            tolerance_squared,
        )?;
    }

    reconstructed.validate()?;

    *output = reconstructed;

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_triangle_mesh() -> Mesh {
        let mut mesh = Mesh::new();

        mesh.add_vertex(Vec3::new(0.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(1.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(0.0, 1.0, 0.0)).unwrap();

        mesh.add_triangle(Triangle {
            indices: [0, 1, 2],
        }).unwrap();

        mesh
    }

    #[test]
    fn reconstructs_triangle() {
        let source = make_triangle_mesh();
        let mut output = Mesh::new();

        reconstruct_mesh(&source, &mut output).unwrap();

        assert_eq!(output.vertex_count, 3);
        assert_eq!(output.triangle_count, 1);
    }

    #[test]
    fn removes_duplicate_triangles() {
        let mut source = make_triangle_mesh();

        source.add_triangle(Triangle {
            indices: [2, 1, 0],
        }).unwrap();

        let mut output = Mesh::new();

        reconstruct_mesh(&source, &mut output).unwrap();

        assert_eq!(output.triangle_count, 1);
    }

    #[test]
    fn preserves_triangle_winding() {
        let source = make_triangle_mesh();
        let mut output = Mesh::new();

        reconstruct_mesh(&source, &mut output).unwrap();

        assert_eq!(
            output.triangles[0].indices,
            [0, 1, 2]
        );
    }

    #[test]
    fn welds_nearby_vertices() {
        let mut source = Mesh::new();

        source.add_vertex(Vec3::new(0.0, 0.0, 0.0)).unwrap();
        source.add_vertex(Vec3::new(1.0, 0.0, 0.0)).unwrap();
        source.add_vertex(Vec3::new(0.0, 1.0, 0.0)).unwrap();

        source.add_triangle(Triangle {
            indices: [0, 1, 2],
        }).unwrap();

        let mut output = Mesh::new();

        reconstruct_mesh_with_tolerance(
            &source,
            &mut output,
            0.01,
        ).unwrap();

        assert_eq!(output.vertex_count, 3);
    }

    #[test]
    fn rejects_invalid_tolerance() {
        let source = make_triangle_mesh();
        let mut output = Mesh::new();

        assert_eq!(
            reconstruct_mesh_with_tolerance(
                &source,
                &mut output,
                f32::NAN,
            ),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_overflowing_tolerance() {
        let source = make_triangle_mesh();
        let mut output = Mesh::new();

        assert_eq!(
            reconstruct_mesh_with_tolerance(
                &source,
                &mut output,
                f32::MAX,
            ),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn preserves_output_on_failure() {
        let source = make_triangle_mesh();
        let mut output = make_triangle_mesh();

        let result = reconstruct_mesh_with_tolerance(
            &source,
            &mut output,
            f32::MAX,
        );

        assert_eq!(result, Err(CutError::InvalidMesh));
        assert_eq!(output.vertex_count, 3);
        assert_eq!(output.triangle_count, 1);
    }

    #[test]
    fn rejects_invalid_source() {
        let mut source = make_triangle_mesh();

        source.vertices[0].x = f32::NAN;

        let mut output = Mesh::new();

        assert_eq!(
            reconstruct_mesh(&source, &mut output),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn reconstructs_empty_mesh() {
        let source = Mesh::new();
        let mut output = make_triangle_mesh();

        reconstruct_mesh(&source, &mut output).unwrap();

        assert_eq!(output.vertex_count, 0);
        assert_eq!(output.triangle_count, 0);
    }
}
