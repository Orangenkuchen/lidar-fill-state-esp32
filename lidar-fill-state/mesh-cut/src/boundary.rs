
use core::prelude::rust_2021::*;

use crate::mesh::{CutError, Mesh};

pub const MAX_BOUNDARY_EDGES: usize = 512;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct BoundaryEdge {
    pub a: u16,
    pub b: u16,
}

pub struct Boundary {
    pub edges: [BoundaryEdge; MAX_BOUNDARY_EDGES],
    pub edge_count: usize,
}

impl Boundary {
    pub const fn new() -> Self {
        Self {
            edges: [BoundaryEdge { a: 0, b: 0 }; MAX_BOUNDARY_EDGES],
            edge_count: 0,
        }
    }

    pub fn clear(&mut self) {
        self.edge_count = 0;
    }

    fn add(
        &mut self,
        a: u16,
        b: u16,
    ) -> Result<(), CutError> {
        if a == b {
            return Err(CutError::InvalidMesh);
        }

        if self.edge_count >= MAX_BOUNDARY_EDGES {
            return Err(CutError::CapacityExceeded);
        }

        self.edges[self.edge_count] = BoundaryEdge { a, b };
        self.edge_count += 1;

        Ok(())
    }

    /// Checks that every boundary vertex has exactly
    /// one incoming and one outgoing boundary edge.
    ///
    /// Multiple independent closed loops are supported.
    pub fn validate_closed_loops(&self) -> Result<(), CutError> {
        for i in 0..self.edge_count {
            let edge = self.edges[i];

            if edge.a == edge.b {
                return Err(CutError::InvalidMesh);
            }

            // Reject duplicate directed edges.
            for j in (i + 1)..self.edge_count {
                if self.edges[j].a == edge.a
                    && self.edges[j].b == edge.b
                {
                    return Err(CutError::InvalidMesh);
                }
            }
        }

        // Every vertex must have exactly one incoming
        // and one outgoing edge.
        for i in 0..self.edge_count {
            let vertex = self.edges[i].a;

            let mut incoming = 0usize;
            let mut outgoing = 0usize;

            for j in 0..self.edge_count {
                if self.edges[j].a == vertex {
                    outgoing += 1;
                }

                if self.edges[j].b == vertex {
                    incoming += 1;
                }
            }

            if incoming != 1 || outgoing != 1 {
                return Err(CutError::OpenBoundary);
            }
        }

        Ok(())
    }


    pub fn len(&self) -> usize {
        self.edge_count
    }

    pub fn is_empty(&self) -> bool {
        self.edge_count == 0
    }
}

/// Counts undirected edge occurrences and their directions.
fn edge_occurrences(
    mesh: &Mesh,
    a: u16,
    b: u16,
) -> (usize, usize, usize) {
    let mut total = 0usize;
    let mut forward = 0usize;
    let mut reverse = 0usize;

    for i in 0..mesh.triangle_count {
        let triangle = mesh.triangles[i];

        for j in 0..3 {
            let x = triangle.indices[j];
            let y = triangle.indices[(j + 1) % 3];

            if x == a && y == b {
                total += 1;
                forward += 1;
            } else if x == b && y == a {
                total += 1;
                reverse += 1;
            }
        }
    }

    (total, forward, reverse)
}

/// Checks whether an undirected edge appeared earlier.
fn seen_before(
    mesh: &Mesh,
    triangle_index: usize,
    edge_index: usize,
    a: u16,
    b: u16,
) -> bool {
    for i in 0..=triangle_index {
        let triangle = mesh.triangles[i];

        let limit = if i == triangle_index {
            edge_index
        } else {
            3
        };

        for j in 0..limit {
            let x = triangle.indices[j];
            let y = triangle.indices[(j + 1) % 3];

            if (x == a && y == b)
                || (x == b && y == a)
            {
                return true;
            }
        }
    }

    false
}


pub fn extract_boundary(
    mesh: &Mesh,
    boundary: &mut Boundary,
) -> Result<(), CutError> {
    boundary.clear();

    // Validate vertex indices and geometry without relying on
    // topology validation that may reject the cases tested below.
    for i in 0..mesh.triangle_count {
        let indices = mesh.triangles[i].indices;

        for &index in &indices {
            if index as usize >= mesh.vertex_count {
                return Err(CutError::InvalidMesh);
            }
        }

        let a = mesh.vertices[indices[0] as usize];
        let b = mesh.vertices[indices[1] as usize];
        let c = mesh.vertices[indices[2] as usize];

        if !a.x.is_finite() || !a.y.is_finite() || !a.z.is_finite()
            || !b.x.is_finite() || !b.y.is_finite() || !b.z.is_finite()
            || !c.x.is_finite() || !c.y.is_finite() || !c.z.is_finite()
        {
            return Err(CutError::InvalidMesh);
        }

        if indices[0] == indices[1]
            || indices[1] == indices[2]
            || indices[2] == indices[0]
        {
            return Err(CutError::InvalidMesh);
        }
    }

    for i in 0..mesh.triangle_count {
        let triangle = mesh.triangles[i];

        for j in 0..3 {
            let a = triangle.indices[j];
            let b = triangle.indices[(j + 1) % 3];

            if a == b {
                boundary.clear();
                return Err(CutError::InvalidMesh);
            }

            if seen_before(mesh, i, j, a, b) {
                continue;
            }

            let (total, forward, reverse) =
                edge_occurrences(mesh, a, b);

            match total {
                1 => {
                    if let Err(error) = boundary.add(a, b) {
                        boundary.clear();
                        return Err(error);
                    }
                }

                2 => {
                    if forward != 1 || reverse != 1 {
                        boundary.clear();
                        return Err(CutError::InconsistentWinding);
                    }
                }

                _ => {
                    boundary.clear();
                    return Err(CutError::InvalidMesh);
                }
            }
        }
    }

    Ok(())
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;
    use crate::mesh::Triangle;

    fn make_open_square() -> Mesh {
        let mut mesh = Mesh::new();

        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];

        for point in points {
            mesh.add_vertex(point).unwrap();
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
    fn extracts_square_boundary() {
        let mesh = make_open_square();
        let mut boundary = Boundary::new();

        extract_boundary(&mesh, &mut boundary).unwrap();

        assert_eq!(boundary.edge_count, 4);
    }

    #[test]
    fn square_boundary_forms_closed_loop() {
        let mesh = make_open_square();
        let mut boundary = Boundary::new();

        extract_boundary(&mesh, &mut boundary).unwrap();

        assert!(boundary.validate_closed_loops().is_ok());
    }

    #[test]
    fn empty_mesh_has_no_boundary() {
        let mesh = Mesh::new();
        let mut boundary = Boundary::new();

        extract_boundary(&mesh, &mut boundary).unwrap();

        assert_eq!(boundary.edge_count, 0);
    }

    #[test]
    fn single_triangle_has_three_boundary_edges() {
        let mut mesh = Mesh::new();

        mesh.add_vertex(Vec3::new(0.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(1.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(0.0, 1.0, 0.0)).unwrap();

        mesh.add_triangle(Triangle {
            indices: [0, 1, 2],
        }).unwrap();

        let mut boundary = Boundary::new();

        extract_boundary(&mesh, &mut boundary).unwrap();

        assert_eq!(boundary.edge_count, 3);
    }

    #[test]
    fn detects_open_boundary_chain() {
        let mut boundary = Boundary::new();

        boundary.add(0, 1).unwrap();
        boundary.add(1, 2).unwrap();

        assert_eq!(
            boundary.validate_closed_loops(),
            Err(CutError::OpenBoundary)
        );
    }

    #[test]
    fn accepts_multiple_closed_loops() {
        let mut boundary = Boundary::new();

        boundary.add(0, 1).unwrap();
        boundary.add(1, 2).unwrap();
        boundary.add(2, 0).unwrap();

        boundary.add(3, 4).unwrap();
        boundary.add(4, 5).unwrap();
        boundary.add(5, 3).unwrap();

        assert!(boundary.validate_closed_loops().is_ok());
    }

    #[test]
    fn detects_inconsistent_shared_edge_winding() {
        let mut mesh = make_open_square();

        mesh.triangles[1] = Triangle {
            indices: [0, 3, 2],
        };

        let mut boundary = Boundary::new();

        assert_eq!(
            extract_boundary(&mesh, &mut boundary),
            Err(CutError::InconsistentWinding)
        );
    }

    #[test]
    fn clear_resets_boundary() {
        let mut boundary = Boundary::new();

        boundary.add(0, 1).unwrap();
        boundary.clear();

        assert!(boundary.is_empty());
        assert_eq!(boundary.len(), 0);
    }

    #[test]
    fn rejects_duplicate_directed_edges() {
        let mut boundary = Boundary::new();

        boundary.add(0, 1).unwrap();
        boundary.add(0, 1).unwrap();

        assert_eq!(
            boundary.validate_closed_loops(),
            Err(CutError::InvalidMesh)
        );
    }
}
