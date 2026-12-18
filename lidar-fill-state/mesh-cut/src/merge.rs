
use core::prelude::rust_2021::*;

use crate::mesh::{CutError, Mesh, Triangle};

/// Append a mesh while welding coincident vertices.
///
/// Triangle winding is preserved.
/// Duplicate triangles are discarded, regardless of winding.
/// Uses the destination mesh's configured weld tolerance.
pub fn merge_mesh(
    destination: &mut Mesh,
    source: &Mesh,
) -> Result<(), CutError> {
    destination.validate()?;
    source.validate()?;

    for i in 0..source.triangle_count {
        let triangle = source.triangles[i];

        let mut indices = [0u16; 3];

        for j in 0..3 {
            let point =
                source.vertices[triangle.indices[j] as usize];

            indices[j] = destination.add_vertex_welded(point)?;
        }

        // Welding may collapse a triangle.
        if indices[0] == indices[1]
            || indices[1] == indices[2]
            || indices[2] == indices[0]
        {
            continue;
        }

        destination.add_triangle_unique(Triangle {
            indices,
        })?;
    }

    destination.validate()
}

/// Merge two meshes into a separate output.
///
/// The output is cleared before merging.
/// The first mesh's weld tolerance is used.
pub fn merge_meshes(
    first: &Mesh,
    second: &Mesh,
    output: &mut Mesh,
) -> Result<(), CutError> {
    first.validate()?;
    second.validate()?;

    output.clear();

    output.set_weld_tolerance(first.weld_tolerance());

    merge_mesh(output, first)?;
    merge_mesh(output, second)?;

    output.validate()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    fn make_triangle(offset: f32) -> Mesh {
        let mut mesh = Mesh::new();

        let points = [
            Vec3::new(offset, 0.0, 0.0),
            Vec3::new(offset + 1.0, 0.0, 0.0),
            Vec3::new(offset, 1.0, 0.0),
        ];

        for point in points {
            mesh.add_vertex(point).unwrap();
        }

        mesh.add_triangle(Triangle {
            indices: [0, 1, 2],
        }).unwrap();

        mesh
    }

    #[test]
    fn merges_separate_meshes() {
        let first = make_triangle(0.0);
        let second = make_triangle(2.0);

        let mut output = Mesh::new();

        merge_meshes(&first, &second, &mut output).unwrap();

        assert_eq!(output.vertex_count, 6);
        assert_eq!(output.triangle_count, 2);
    }

    #[test]
    fn welds_shared_vertices() {
        let first = make_triangle(0.0);
        let second = make_triangle(0.0);

        let mut output = Mesh::new();

        merge_meshes(&first, &second, &mut output).unwrap();

        assert_eq!(output.vertex_count, 3);
        assert_eq!(output.triangle_count, 1);
    }

    #[test]
    fn appends_without_clearing_destination() {
        let first = make_triangle(0.0);
        let second = make_triangle(2.0);

        let mut output = Mesh::new();

        merge_mesh(&mut output, &first).unwrap();
        merge_mesh(&mut output, &second).unwrap();

        assert_eq!(output.vertex_count, 6);
        assert_eq!(output.triangle_count, 2);
    }

    #[test]
    fn handles_empty_source() {
        let mut output = make_triangle(0.0);
        let empty = Mesh::new();

        merge_mesh(&mut output, &empty).unwrap();

        assert_eq!(output.vertex_count, 3);
        assert_eq!(output.triangle_count, 1);
    }

    #[test]
    fn clears_output_before_merging() {
        let first = make_triangle(0.0);
        let second = make_triangle(2.0);

        let mut output = make_triangle(10.0);

        merge_meshes(&first, &second, &mut output).unwrap();

        assert_eq!(output.vertex_count, 6);
        assert_eq!(output.triangle_count, 2);
    }

    #[test]
    fn removes_reversed_duplicate_triangles() {
        let first = make_triangle(0.0);
        let mut second = make_triangle(0.0);

        second.triangles[0].indices = [2, 1, 0];

        let mut output = Mesh::new();

        merge_meshes(&first, &second, &mut output).unwrap();

        assert_eq!(output.triangle_count, 1);
    }

    #[test]
    fn preserves_custom_weld_tolerance() {
        let mut first = make_triangle(0.0);
        let second = make_triangle(0.005);

        first.set_weld_tolerance(0.01);

        let mut output = Mesh::new();

        merge_meshes(&first, &second, &mut output).unwrap();

        assert_eq!(output.vertex_count, 3);
        assert_eq!(output.triangle_count, 1);
        assert_eq!(output.weld_tolerance(), 0.01);
    }
}
