
use mesh_cut::{Mesh, Triangle, CutError, Vec3};

use crate::modules::mesh::LidarMesh;

pub fn lidar_to_cut_mesh(
    source: &LidarMesh,
) -> Result<Mesh, CutError> {
    let mut output = Mesh::new();

    if source.vertex_count > source.positions.len()
        || source.index_count > source.indices.len()
        || source.index_count % 3 != 0
    {
        return Err(CutError::InvalidMesh);
    }

    // Copy vertices.
    for position in &source.positions[..source.vertex_count] {
        output.add_vertex(Vec3::new(
            position[0],
            position[1],
            position[2],
        ))?;
    }

    // Copy triangles.
    for indices in source.indices[..source.index_count].chunks_exact(3) {
        output.add_triangle(Triangle {
            indices: [
                indices[0],
                indices[1],
                indices[2],
            ],
        })?;
    }

    output.validate()?;

    Ok(output)
}
