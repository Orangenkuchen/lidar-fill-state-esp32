
use core::prelude::rust_2021::*;

use crate::cap::triangulate_caps;
use crate::intersection::intersect_triangles;
use crate::intersection_graph::IntersectionGraph;
use crate::mesh::{CutError, Mesh};

/// Configuration for a mesh cutting operation.
#[derive(Clone, Copy)]
pub struct CutConfig {
    pub reverse_cap: bool,
    pub weld_tolerance: f32,
}

impl CutConfig {
    pub const fn new() -> Self {
        Self {
            reverse_cap: false,
            weld_tolerance: 1.0e-5,
        }
    }

    pub fn validate(&self) -> Result<(), CutError> {
        if !self.weld_tolerance.is_finite()
            || self.weld_tolerance <= 0.0
        {
            return Err(CutError::InvalidMesh);
        }

        let squared = self.weld_tolerance
            * self.weld_tolerance;

        if !squared.is_finite() {
            return Err(CutError::InvalidMesh);
        }

        Ok(())
    }
}

impl Default for CutConfig {
    fn default() -> Self {
        Self::new()
    }
}

/// Results of a completed cutting operation.
#[derive(Clone, Copy, Default, Debug)]
pub struct CutStats {
    pub intersection_nodes: usize,
    pub intersection_edges: usize,
    pub intersection_loops: usize,
    pub output_vertices: usize,
    pub output_triangles: usize,
}

/// Builds an intersection graph between a closed solid
/// and an open cutting surface.
///
/// The cutting surface does not need to be watertight.
pub fn build_intersection_graph(
    solid: &Mesh,
    surface: &Mesh,
    graph: &mut IntersectionGraph,
    config: CutConfig,
) -> Result<(), CutError> {
    graph.clear();

    config.validate()?;

    solid.validate_watertight()?;
    surface.validate()?;

    if surface.triangle_count == 0 {
        return Err(CutError::InvalidMesh);
    }

    graph.set_weld_tolerance(config.weld_tolerance);

    for i in 0..solid.triangle_count {
        let solid_triangle = &solid.triangles[i];

        for j in 0..surface.triangle_count {
            let surface_triangle = &surface.triangles[j];

            if let Some(segment) = intersect_triangles(
                solid_triangle,
                solid,
                surface_triangle,
                surface,
            )? {
                graph.add_segment(segment)?;
            }
        }
    }

    graph.extract_loops()?;

    graph.validate_closed_loops()?;

    Ok(())
}

/// Copies graph nodes into the output mesh
/// without changing their order.
fn copy_graph_vertices(
    graph: &IntersectionGraph,
    output: &mut Mesh,
) -> Result<(), CutError> {
    for i in 0..graph.node_count {
        output.add_vertex(graph.nodes[i])?;
    }

    Ok(())
}

/// Adds caps to an output mesh.
///
/// The output must already contain all graph vertices
/// in exactly the same order as the graph.
pub fn add_intersection_caps(
    graph: &mut IntersectionGraph,
    output: &mut Mesh,
    reverse: bool,
) -> Result<(), CutError> {
    graph.extract_loops()?;

    graph.validate_closed_loops()?;

    triangulate_caps(
        graph,
        output,
        reverse,
    )?;

    Ok(())
}

/// Builds a cap-only mesh from an intersection graph.
pub fn build_cap_mesh(
    graph: &mut IntersectionGraph,
    output: &mut Mesh,
    reverse: bool,
) -> Result<(), CutError> {
    output.clear();

    graph.extract_loops()?;

    graph.validate_closed_loops()?;

    copy_graph_vertices(graph, output)?;

    triangulate_caps(
        graph,
        output,
        reverse,
    )?;

    output.validate()
}

/// Collects statistics about the cutting result.
pub fn collect_cut_stats(
    graph: &IntersectionGraph,
    output: &Mesh,
) -> CutStats {
    CutStats {
        intersection_nodes: graph.node_count,
        intersection_edges: graph.edge_count,
        intersection_loops: graph.loop_count,
        output_vertices: output.vertex_count,
        output_triangles: output.triangle_count,
    }
}

/// Validates the final output as a watertight mesh.
pub fn validate_cut_output(
    output: &Mesh,
) -> Result<(), CutError> {
    output.validate_watertight()
}

#[cfg(test)]
mod tests {
    use crate::Vec3;
    use super::*;

    #[test]
    fn default_config_is_valid() {
        let config = CutConfig::default();

        assert!(config.validate().is_ok());
        assert!(!config.reverse_cap);
    }

    #[test]
    fn rejects_zero_weld_tolerance() {
        let config = CutConfig {
            reverse_cap: false,
            weld_tolerance: 0.0,
        };

        assert_eq!(
            config.validate(),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_negative_weld_tolerance() {
        let config = CutConfig {
            reverse_cap: false,
            weld_tolerance: -0.01,
        };

        assert_eq!(
            config.validate(),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_nan_weld_tolerance() {
        let config = CutConfig {
            reverse_cap: false,
            weld_tolerance: f32::NAN,
        };

        assert_eq!(
            config.validate(),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_infinite_weld_tolerance() {
        let config = CutConfig {
            reverse_cap: false,
            weld_tolerance: f32::INFINITY,
        };

        assert_eq!(
            config.validate(),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_overflowing_weld_tolerance() {
        let config = CutConfig {
            reverse_cap: false,
            weld_tolerance: f32::MAX,
        };

        assert_eq!(
            config.validate(),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn clears_graph_on_invalid_config() {
        let mut graph = IntersectionGraph::new();

        graph.add_segment(
            crate::intersection::Segment {
                a: Vec3::ZERO,
                b: Vec3::new(1.0, 0.0, 0.0),
            }
        ).unwrap();

        let config = CutConfig {
            reverse_cap: false,
            weld_tolerance: 0.0,
        };

        assert_eq!(
            build_intersection_graph(
                &Mesh::new(),
                &Mesh::new(),
                &mut graph,
                config,
            ),
            Err(CutError::InvalidMesh)
        );

        assert_eq!(graph.node_count, 0);
        assert_eq!(graph.edge_count, 0);
    }

    #[test]
    fn collects_empty_stats() {
        let graph = IntersectionGraph::new();
        let output = Mesh::new();

        let stats = collect_cut_stats(&graph, &output);

        assert_eq!(stats.intersection_nodes, 0);
        assert_eq!(stats.intersection_edges, 0);
        assert_eq!(stats.intersection_loops, 0);
        assert_eq!(stats.output_vertices, 0);
        assert_eq!(stats.output_triangles, 0);
    }

    #[test]
    fn builds_empty_cap_mesh_from_empty_graph() {
        let mut graph = IntersectionGraph::new();
        let mut output = Mesh::new();

        assert_eq!(
            build_cap_mesh(&mut graph, &mut output, false),
            Ok(())
        );

        assert_eq!(output.vertex_count, 0);
        assert_eq!(output.triangle_count, 0);
    }
}
