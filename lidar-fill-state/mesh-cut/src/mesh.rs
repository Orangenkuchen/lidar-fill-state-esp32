
use core::prelude::rust_2021::*;

use crate::math::Vec3;

pub const MAX_VERTICES: usize = 256;
pub const MAX_TRIANGLES: usize = 512;

const DEFAULT_WELD_TOLERANCE: f32 = 1.0e-5;
const DEGENERATE_EPSILON_SQUARED: f32 = 1.0e-12;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Triangle {
    pub indices: [u16; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CutError {
    InvalidMesh,
    DegenerateTriangle,
    InconsistentWinding,
    SelfIntersection,
    CoplanarOverlap,
    OpenBoundary,
    CapacityExceeded,
    KeepPointAmbiguous,
}

pub type Mesh = MeshStorage<MAX_VERTICES, MAX_TRIANGLES>;

pub struct MeshStorage<const V: usize, const T: usize> {
    pub vertices: [Vec3; V],
    pub triangles: [Triangle; T],

    pub vertex_count: usize,
    pub triangle_count: usize,

    weld_tolerance: f32,
}

impl<const V: usize, const T: usize> MeshStorage<V,T> {
    pub const fn new() -> Self {
        Self {
            vertices: [Vec3::ZERO; V],
            triangles: [Triangle {
                indices: [0; 3],
            }; T],

            vertex_count: 0,
            triangle_count: 0,

            weld_tolerance: DEFAULT_WELD_TOLERANCE,
        }
    }

    pub fn clear(&mut self) {
        self.vertex_count = 0;
        self.triangle_count = 0;
    }

    pub fn set_weld_tolerance(
        &mut self,
        tolerance: f32,
    ) {
        if !tolerance.is_finite() || tolerance <= 0.0 {
            return;
        }

        let squared = tolerance * tolerance;

        if !squared.is_finite() || squared <= 0.0 {
            return;
        }

        self.weld_tolerance = tolerance;
    }

    pub fn weld_tolerance(&self) -> f32 {
        self.weld_tolerance
    }

    fn valid_vertex(vertex: Vec3) -> bool {
        vertex.x.is_finite()
            && vertex.y.is_finite()
            && vertex.z.is_finite()
    }

    pub fn add_vertex(
        &mut self,
        vertex: Vec3,
    ) -> Result<u16, CutError> {
        if !Self::valid_vertex(vertex) {
            return Err(CutError::InvalidMesh);
        }

        if self.vertex_count >= V || self.vertex_count > u16::MAX as usize {
            return Err(CutError::CapacityExceeded);
        }

        let index = self.vertex_count as u16;

        self.vertices[self.vertex_count] = vertex;
        self.vertex_count += 1;

        Ok(index)
    }

    /// Adds a vertex or returns an existing vertex within weld tolerance.
    pub fn add_vertex_welded(
        &mut self,
        vertex: Vec3,
    ) -> Result<u16, CutError> {
        if !vertex.x.is_finite()
            || !vertex.y.is_finite()
            || !vertex.z.is_finite()
        {
            return Err(CutError::InvalidMesh);
        }

        let tolerance_squared =
            self.weld_tolerance * self.weld_tolerance;

        if !tolerance_squared.is_finite() {
            return Err(CutError::InvalidMesh);
        }

        for i in 0..self.vertex_count {
            if self.vertices[i].distance_squared(vertex)
                <= tolerance_squared
            {
                return Ok(i as u16);
            }
        }

        self.add_vertex(vertex)
    }

    pub fn add_triangle(
        &mut self,
        triangle: Triangle,
    ) -> Result<(), CutError> {
        self.validate_triangle_indices(&triangle)?;

        if self.triangle_count >= T {
            return Err(CutError::CapacityExceeded);
        }

        self.triangles[self.triangle_count] = triangle;
        self.triangle_count += 1;

        Ok(())
    }

    /// Adds a triangle unless an equivalent triangle already exists.
    ///
    /// Duplicate detection ignores winding.
    pub fn add_triangle_unique(
        &mut self,
        triangle: Triangle,
    ) -> Result<bool, CutError> {
        self.validate_triangle_indices(&triangle)?;

        for i in 0..self.triangle_count {
            if triangles_equivalent(
                self.triangles[i],
                triangle,
            ) {
                return Ok(false);
            }
        }

        self.add_triangle(triangle)?;

        Ok(true)
    }

    fn validate_triangle_indices(
        &self,
        triangle: &Triangle,
    ) -> Result<(), CutError> {
        let a = triangle.indices[0] as usize;
        let b = triangle.indices[1] as usize;
        let c = triangle.indices[2] as usize;

        if a >= self.vertex_count
            || b >= self.vertex_count
            || c >= self.vertex_count
        {
            return Err(CutError::InvalidMesh);
        }

        if a == b || b == c || c == a {
            return Err(CutError::DegenerateTriangle);
        }

        let va = self.vertices[a];
        let vb = self.vertices[b];
        let vc = self.vertices[c];

        if !Self::valid_vertex(va)
            || !Self::valid_vertex(vb)
            || !Self::valid_vertex(vc)
        {
            return Err(CutError::InvalidMesh);
        }

        let normal = vb.sub(va).cross(vc.sub(va));
        let area_squared = normal.length_squared();

        if !area_squared.is_finite() {
            return Err(CutError::InvalidMesh);
        }

        if area_squared <= DEGENERATE_EPSILON_SQUARED {
            return Err(CutError::DegenerateTriangle);
        }

        Ok(())
    }

    pub fn validate(&self) -> Result<(), CutError> {
        if self.vertex_count > V
            || self.triangle_count > T
        {
            return Err(CutError::InvalidMesh);
        }

        if !self.weld_tolerance.is_finite()
            || self.weld_tolerance <= 0.0
            || !(self.weld_tolerance * self.weld_tolerance).is_finite()
        {
            return Err(CutError::InvalidMesh);
        }

        for i in 0..self.vertex_count {
            if !Self::valid_vertex(self.vertices[i]) {
                return Err(CutError::InvalidMesh);
            }
        }

        for i in 0..self.triangle_count {
            self.validate_triangle_indices(
                &self.triangles[i],
            )?;
        }

        Ok(())
    }

    /// Checks that every undirected mesh edge occurs exactly twice,
    /// with opposite directions.
    ///
    /// This validates edge-manifold closure and winding.
    /// It does not independently detect geometric self-intersections.
    pub fn validate_watertight(&self) -> Result<(), CutError> {
        self.validate()?;

        if self.triangle_count == 0 {
            return Err(CutError::OpenBoundary);
        }

        for triangle_index in 0..self.triangle_count {
            let triangle = self.triangles[triangle_index];

            for edge_index in 0..3 {
                let a = triangle.indices[edge_index];
                let b = triangle.indices[(edge_index + 1) % 3];

                let mut forward_count = 0usize;
                let mut reverse_count = 0usize;

                for other_index in 0..self.triangle_count {
                    let other = self.triangles[other_index];

                    for other_edge in 0..3 {
                        let c = other.indices[other_edge];
                        let d = other.indices[(other_edge + 1) % 3];

                        if a == c && b == d {
                            forward_count += 1;
                        }

                        if a == d && b == c {
                            reverse_count += 1;
                        }
                    }
                }

                if forward_count + reverse_count != 2 {
                    return Err(CutError::OpenBoundary);
                }

                if forward_count != 1 || reverse_count != 1 {
                    return Err(CutError::InconsistentWinding);
                }
            }
        }

        Ok(())
    }
}

/// Compares triangle indices irrespective of cyclic ordering or winding.
fn triangles_equivalent(a: Triangle, b: Triangle) -> bool {
    let aa = a.indices;

    let mut matched = [false; 3];

    for i in 0..3 {
        let mut found = false;

        for j in 0..3 {
            if !matched[j] && aa[i] == b.indices[j] {
                matched[j] = true;
                found = true;
                break;
            }
        }

        if !found {
            return false;
        }
    }

    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_tetrahedron() -> Mesh {
        let mut mesh = Mesh::new();

        mesh.add_vertex(Vec3::new(0.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(1.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(0.0, 1.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(0.0, 0.0, 1.0)).unwrap();

        let triangles = [
            [0, 2, 1],
            [0, 1, 3],
            [0, 3, 2],
            [1, 2, 3],
        ];

        for indices in triangles {
            mesh.add_triangle(Triangle { indices }).unwrap();
        }

        mesh
    }

    #[test]
    fn validates_tetrahedron() {
        let mesh = make_tetrahedron();

        assert!(mesh.validate().is_ok());
        assert!(mesh.validate_watertight().is_ok());
    }

    #[test]
    fn detects_open_boundary() {
        let mut mesh = Mesh::new();

        mesh.add_vertex(Vec3::new(0.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(1.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(0.0, 1.0, 0.0)).unwrap();

        mesh.add_triangle(Triangle {
            indices: [0, 1, 2],
        }).unwrap();

        assert_eq!(
            mesh.validate_watertight(),
            Err(CutError::OpenBoundary)
        );
    }

    #[test]
    fn detects_inconsistent_winding() {
        let mut mesh = make_tetrahedron();

        mesh.triangles[1] = Triangle {
            indices: [0, 3, 1],
        };

        assert_eq!(
            mesh.validate_watertight(),
            Err(CutError::InconsistentWinding)
        );
    }

    #[test]
    fn welds_nearby_vertices() {
        let mut mesh = Mesh::new();

        mesh.set_weld_tolerance(0.01);

        let a = mesh.add_vertex_welded(
            Vec3::new(0.0, 0.0, 0.0)
        ).unwrap();

        let b = mesh.add_vertex_welded(
            Vec3::new(0.005, 0.0, 0.0)
        ).unwrap();

        assert_eq!(a, b);
        assert_eq!(mesh.vertex_count, 1);
    }

    #[test]
    fn preserves_separate_vertices() {
        let mut mesh = Mesh::new();

        mesh.set_weld_tolerance(0.01);

        mesh.add_vertex_welded(
            Vec3::new(0.0, 0.0, 0.0)
        ).unwrap();

        mesh.add_vertex_welded(
            Vec3::new(0.02, 0.0, 0.0)
        ).unwrap();

        assert_eq!(mesh.vertex_count, 2);
    }

    #[test]
    fn rejects_duplicate_triangles() {
        let mut mesh = make_tetrahedron();

        let inserted = mesh.add_triangle_unique(Triangle {
            indices: [2, 1, 0],
        }).unwrap();

        assert!(!inserted);
        assert_eq!(mesh.triangle_count, 4);
    }

    #[test]
    fn accepts_unique_triangle() {
        let mut mesh = Mesh::new();

        mesh.add_vertex(Vec3::new(0.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(1.0, 0.0, 0.0)).unwrap();
        mesh.add_vertex(Vec3::new(0.0, 1.0, 0.0)).unwrap();

        assert!(mesh.add_triangle_unique(Triangle {
            indices: [0, 1, 2],
        }).unwrap());

        assert_eq!(mesh.triangle_count, 1);
    }

    #[test]
    fn rejects_invalid_indices() {
        let mut mesh = Mesh::new();

        assert_eq!(
            mesh.add_triangle(Triangle {
                indices: [0, 1, 2],
            }),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn clear_preserves_weld_tolerance() {
        let mut mesh = Mesh::new();

        mesh.set_weld_tolerance(0.001);
        mesh.add_vertex(Vec3::ZERO).unwrap();

        mesh.clear();

        assert_eq!(mesh.vertex_count, 0);
        assert_eq!(mesh.weld_tolerance(), 0.001);
    }

    #[test]
    fn rejects_non_finite_vertices() {
        let mut mesh = Mesh::new();

        assert_eq!(
            mesh.add_vertex(Vec3::new(f32::NAN, 0.0, 0.0)),
            Err(CutError::InvalidMesh)
        );

        assert_eq!(mesh.vertex_count, 0);
    }

    #[test]
    fn rejects_non_finite_welded_vertices() {
        let mut mesh = Mesh::new();

        assert_eq!(
            mesh.add_vertex_welded(
                Vec3::new(0.0, f32::INFINITY, 0.0)
            ),
            Err(CutError::InvalidMesh)
        );

        assert_eq!(mesh.vertex_count, 0);
    }

    #[test]
    fn rejects_non_finite_geometry_during_validation() {
        let mut mesh = make_tetrahedron();

        mesh.vertices[0].x = f32::NAN;

        assert_eq!(
            mesh.validate(),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_invalid_weld_tolerance_overflow() {
        let mut mesh = Mesh::new();

        let original = mesh.weld_tolerance();

        // Overflowing tolerance must not be accepted.
        mesh.set_weld_tolerance(f32::MAX);

        assert_eq!(mesh.weld_tolerance(), original);

        // The mesh must remain valid.
        assert_eq!(mesh.validate(), Ok(()));
    }
}
