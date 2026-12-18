use core::prelude::rust_2021::*;

use crate::math::Vec3;
use crate::mesh::{Mesh, Triangle, CutError};
use crate::intersection::intersect_triangles;
use crate::intersection_graph::IntersectionGraph;
use crate::pipeline::CutConfig;

const EPS: f32 = 1.0e-5;

#[derive(Clone, Copy, Default)]
struct CutSegment {
    a: Vec3,
    b: Vec3,
}

const MAX_SEGMENTS_PER_TRIANGLE: usize = 32;

#[derive(Clone, Copy)]
struct TriangleSegments {
    segments: [CutSegment; MAX_SEGMENTS_PER_TRIANGLE],
    count: usize,
}

impl TriangleSegments {
    fn new() -> Self {
        Self {
            segments: [CutSegment::default(); MAX_SEGMENTS_PER_TRIANGLE],
            count: 0,
        }
    }

    fn add(&mut self, segment: CutSegment) -> Result<(), CutError> {
        if self.count >= MAX_SEGMENTS_PER_TRIANGLE {
            return Err(CutError::CapacityExceeded);
        }

        self.segments[self.count] = segment;
        self.count += 1;

        Ok(())
    }
}

fn triangle_vertices(
    triangle: &Triangle,
    mesh: &Mesh,
) -> Result<[Vec3; 3], CutError> {
    let mut result = [Vec3::ZERO; 3];

    for i in 0..3 {
        let index = triangle.indices[i] as usize;

        if index >= mesh.vertex_count {
            return Err(CutError::InvalidMesh);
        }

        result[i] = mesh.vertices[index];
    }

    Ok(result)
}

fn triangle_normal(
    triangle: &Triangle,
    mesh: &Mesh,
) -> Result<Vec3, CutError> {
    let vertices = triangle_vertices(triangle, mesh)?;

    vertices[1]
        .sub(vertices[0])
        .cross(vertices[2].sub(vertices[0]))
        .normalized()
        .ok_or(CutError::DegenerateTriangle)
}

/// Collects intersection segments belonging to one solid triangle.
fn collect_triangle_segments(
    solid_triangle: &Triangle,
    solid: &Mesh,
    surface: &Mesh,
) -> Result<TriangleSegments, CutError> {
    let mut result = TriangleSegments::new();

    for j in 0..surface.triangle_count {
        let surface_triangle = &surface.triangles[j];

        if let Some(segment) = intersect_triangles(
            solid_triangle,
            solid,
            surface_triangle,
            surface,
        )? {
            result.add(CutSegment {
                a: segment.a,
                b: segment.b,
            })?;
        }
    }

    Ok(result)
}

/// Determines which side of a cutter triangle a point occupies.
///
/// Cutter normals point toward the side that must be discarded.
/// Therefore negative signed distance is retained.
fn keep_point(
    point: Vec3,
    cutter_triangle: &Triangle,
    surface: &Mesh,
) -> Result<bool, CutError> {
    let vertices = triangle_vertices(cutter_triangle, surface)?;

    let normal = vertices[1]
        .sub(vertices[0])
        .cross(vertices[2].sub(vertices[0]))
        .normalized()
        .ok_or(CutError::DegenerateTriangle)?;

    let distance = normal.dot(point.sub(vertices[0]));

    Ok(distance < -EPS)
}

/// Adds a triangle using welded vertices while preserving winding.
fn add_triangle(
    output: &mut Mesh,
    vertices: [Vec3; 3],
) -> Result<(), CutError> {
    let indices = [
        output.add_vertex_welded(vertices[0])?,
        output.add_vertex_welded(vertices[1])?,
        output.add_vertex_welded(vertices[2])?,
    ];

    output.add_triangle_unique(Triangle { indices })?;

    Ok(())
}