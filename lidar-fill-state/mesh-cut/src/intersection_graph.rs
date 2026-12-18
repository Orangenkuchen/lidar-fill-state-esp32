
use core::prelude::rust_2021::*;

use crate::math::Vec3;
use crate::intersection::Segment;
use crate::mesh::CutError;

// Maximum expected geometry size.
pub const MAX_GRAPH_NODES: usize = 200;
pub const MAX_GRAPH_EDGES: usize = 200;
pub const MAX_GRAPH_LOOPS: usize = 100;

const DEFAULT_WELD_TOLERANCE: f32 = 1.0e-5;

#[derive(Clone, Copy, Default, Debug)]
pub struct GraphEdge {
    pub a: u16,
    pub b: u16,

    // Reserved for intersection provenance.
    // These can be populated when the intersection
    // pipeline is extended.
    pub solid_triangle: u16,
    pub surface_triangle: u16,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct GraphLoop {
    pub start: usize,
    pub count: usize,
}

pub struct IntersectionGraph {
    pub nodes: [Vec3; MAX_GRAPH_NODES],
    pub edges: [GraphEdge; MAX_GRAPH_EDGES],

    pub node_count: usize,
    pub edge_count: usize,

    // All loop nodes share one compact array.
    pub loop_nodes: [u16; MAX_GRAPH_NODES],
    pub loops: [GraphLoop; MAX_GRAPH_LOOPS],
    pub loop_count: usize,

    weld_tolerance: f32,
}

impl IntersectionGraph {
    pub const fn new() -> Self {
        Self {
            nodes: [Vec3::ZERO; MAX_GRAPH_NODES],
            edges: [GraphEdge {
                a: 0,
                b: 0,
                solid_triangle: 0,
                surface_triangle: 0,
            }; MAX_GRAPH_EDGES],

            node_count: 0,
            edge_count: 0,

            loop_nodes: [0; MAX_GRAPH_NODES],
            loops: [GraphLoop {
                start: 0,
                count: 0,
            }; MAX_GRAPH_LOOPS],

            loop_count: 0,

            weld_tolerance: DEFAULT_WELD_TOLERANCE,
        }
    }

    pub fn clear(&mut self) {
        self.node_count = 0;
        self.edge_count = 0;
        self.loop_count = 0;
    }

    pub fn set_weld_tolerance(&mut self, tolerance: f32) {
        if tolerance.is_finite() && tolerance > 0.0 {
            let squared = tolerance * tolerance;

            if squared.is_finite() {
                self.weld_tolerance = tolerance;
            }
        }
    }

    pub fn weld_tolerance(&self) -> f32 {
        self.weld_tolerance
    }

    fn valid_point(point: Vec3) -> bool {
        point.x.is_finite()
            && point.y.is_finite()
            && point.z.is_finite()
    }

    fn find_node(&self, point: Vec3) -> Option<u16> {
        let tolerance_squared =
            self.weld_tolerance * self.weld_tolerance;

        for i in 0..self.node_count {
            if self.nodes[i].distance_squared(point)
                <= tolerance_squared
            {
                return Some(i as u16);
            }
        }

        None
    }

    fn add_node(&mut self, point: Vec3) -> Result<u16, CutError> {
        if self.node_count >= MAX_GRAPH_NODES {
            return Err(CutError::CapacityExceeded);
        }

        let index = self.node_count as u16;

        self.nodes[self.node_count] = point;
        self.node_count += 1;

        Ok(index)
    }

    pub fn add_segment(
        &mut self,
        segment: Segment,
    ) -> Result<(), CutError> {
        if !Self::valid_point(segment.a)
            || !Self::valid_point(segment.b)
        {
            return Err(CutError::InvalidMesh);
        }

        if self.node_count > MAX_GRAPH_NODES
            || self.edge_count > MAX_GRAPH_EDGES
        {
            return Err(CutError::InvalidMesh);
        }

        let tolerance_squared =
            self.weld_tolerance * self.weld_tolerance;

        if !tolerance_squared.is_finite() {
            return Err(CutError::InvalidMesh);
        }

        if segment.a.distance_squared(segment.b)
            <= tolerance_squared
        {
            return Ok(());
        }

        let existing_a = self.find_node(segment.a);
        let existing_b = self.find_node(segment.b);

        let needed =
            existing_a.is_none() as usize
            + existing_b.is_none() as usize;

        if self.node_count + needed > MAX_GRAPH_NODES {
            return Err(CutError::CapacityExceeded);
        }

        let a = existing_a.unwrap_or(
            self.node_count as u16,
        );

        let b = existing_b.unwrap_or(
            (self.node_count
                + existing_a.is_none() as usize) as u16,
        );

        if a == b {
            return Ok(());
        }

        // Ignore duplicate undirected edges.
        for i in 0..self.edge_count {
            let edge = self.edges[i];

            if (edge.a == a && edge.b == b)
                || (edge.a == b && edge.b == a)
            {
                return Ok(());
            }
        }

        if self.edge_count >= MAX_GRAPH_EDGES {
            return Err(CutError::CapacityExceeded);
        }

        if existing_a.is_none() {
            self.add_node(segment.a)?;
        }

        if existing_b.is_none() {
            self.add_node(segment.b)?;
        }

        self.edges[self.edge_count] = GraphEdge {
            a,
            b,
            solid_triangle: 0,
            surface_triangle: 0,
        };

        self.edge_count += 1;

        Ok(())
    }

    pub fn degree(&self, node: u16) -> usize {
        if node as usize >= self.node_count {
            return 0;
        }

        let mut count = 0;

        for i in 0..self.edge_count {
            let edge = self.edges[i];

            if edge.a == node || edge.b == node {
                count += 1;
            }
        }

        count
    }

    pub fn validate_closed_loops(&self) -> Result<(), CutError> {
        if self.node_count > MAX_GRAPH_NODES
            || self.edge_count > MAX_GRAPH_EDGES
            || self.loop_count > MAX_GRAPH_LOOPS
        {
            return Err(CutError::InvalidMesh);
        }

        if !self.weld_tolerance.is_finite()
            || self.weld_tolerance <= 0.0
            || !(self.weld_tolerance * self.weld_tolerance).is_finite()
        {
            return Err(CutError::InvalidMesh);
        }

        for i in 0..self.node_count {
            if !Self::valid_point(self.nodes[i]) {
                return Err(CutError::InvalidMesh);
            }
        }

        for i in 0..self.edge_count {
            let edge = self.edges[i];

            if edge.a as usize >= self.node_count
                || edge.b as usize >= self.node_count
                || edge.a == edge.b
            {
                return Err(CutError::InvalidMesh);
            }
        }

        for i in 0..self.node_count {
            if self.degree(i as u16) != 2 {
                return Err(CutError::OpenBoundary);
            }
        }

        Ok(())
    }

    pub fn extract_loops(&mut self) -> Result<(), CutError> {
        self.loop_count = 0;

        self.validate_closed_loops()?;

        let mut visited = [false; MAX_GRAPH_EDGES];
        let mut loop_node_count = 0usize;

        for start_edge in 0..self.edge_count {
            if visited[start_edge] {
                continue;
            }

            if self.loop_count >= MAX_GRAPH_LOOPS {
                return Err(CutError::CapacityExceeded);
            }

            let start_node = self.edges[start_edge].a;

            let mut current_node = start_node;
            let mut previous_edge = usize::MAX;

            let loop_start = loop_node_count;

            loop {
                if loop_node_count >= MAX_GRAPH_NODES {
                    return Err(CutError::CapacityExceeded);
                }

                self.loop_nodes[loop_node_count] = current_node;
                loop_node_count += 1;

                let mut next_edge = usize::MAX;

                for edge_index in 0..self.edge_count {
                    if edge_index == previous_edge
                        || visited[edge_index]
                    {
                        continue;
                    }

                    let edge = self.edges[edge_index];

                    if edge.a == current_node
                        || edge.b == current_node
                    {
                        next_edge = edge_index;
                        break;
                    }
                }

                if next_edge == usize::MAX {
                    return Err(CutError::OpenBoundary);
                }

                visited[next_edge] = true;

                let edge = self.edges[next_edge];

                let next_node = if edge.a == current_node {
                    edge.b
                } else {
                    edge.a
                };

                previous_edge = next_edge;
                current_node = next_node;

                if current_node == start_node {
                    break;
                }
            }

            let count = loop_node_count - loop_start;

            if count < 3 {
                return Err(CutError::OpenBoundary);
            }

            self.loops[self.loop_count] = GraphLoop {
                start: loop_start,
                count,
            };

            self.loop_count += 1;
        }

        for i in 0..self.edge_count {
            if !visited[i] {
                self.loop_count = 0;
                return Err(CutError::OpenBoundary);
            }
        }

        Ok(())
    }

    pub fn connected_component_count(&self) -> usize {
        if self.node_count > MAX_GRAPH_NODES
            || self.edge_count > MAX_GRAPH_EDGES
        {
            return 0;
        }

        let mut visited = [false; MAX_GRAPH_NODES];
        let mut count = 0;

        let mut queue = [0u16; MAX_GRAPH_NODES];

        for start in 0..self.node_count {
            if visited[start] {
                continue;
            }

            count += 1;

            let mut head = 0;
            let mut tail = 0;

            queue[tail] = start as u16;
            tail += 1;
            visited[start] = true;

            while head < tail {
                let node = queue[head];
                head += 1;

                for i in 0..self.edge_count {
                    let edge = self.edges[i];

                    let neighbor = if edge.a == node {
                        Some(edge.b)
                    } else if edge.b == node {
                        Some(edge.a)
                    } else {
                        None
                    };

                    if let Some(neighbor) = neighbor {
                        let index = neighbor as usize;

                        if index < self.node_count
                            && !visited[index]
                        {
                            visited[index] = true;

                            if tail >= MAX_GRAPH_NODES {
                                return 0;
                            }

                            queue[tail] = neighbor;
                            tail += 1;
                        }
                    }
                }
            }
        }

        count
    }

    /// Returns a slice-like range for a loop.
    ///
    /// Access nodes using:
    /// graph.loop_nodes[range.start + i]
    pub fn loop_range(&self, index: usize) -> Option<GraphLoop> {
        if index >= self.loop_count {
            return None;
        }

        Some(self.loops[index])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn add_square(graph: &mut IntersectionGraph, z: f32) {
        let points = [
            Vec3::new(0.0, 0.0, z),
            Vec3::new(1.0, 0.0, z),
            Vec3::new(1.0, 1.0, z),
            Vec3::new(0.0, 1.0, z),
        ];

        for i in 0..4 {
            graph.add_segment(Segment {
                a: points[i],
                b: points[(i + 1) % 4],
            }).unwrap();
        }
    }

    #[test]
    fn creates_closed_loop() {
        let mut graph = IntersectionGraph::new();

        add_square(&mut graph, 0.0);

        assert!(graph.validate_closed_loops().is_ok());
        assert!(graph.extract_loops().is_ok());

        assert_eq!(graph.loop_count, 1);
        assert_eq!(graph.loops[0].count, 4);

        let loop_data = graph.loops[0];

        assert_eq!(
            graph.loop_nodes[loop_data.start],
            graph.edges[0].a
        );
    }

    #[test]
    fn detects_open_boundary() {
        let mut graph = IntersectionGraph::new();

        graph.add_segment(Segment {
            a: Vec3::ZERO,
            b: Vec3::new(1.0, 0.0, 0.0),
        }).unwrap();

        assert_eq!(
            graph.validate_closed_loops(),
            Err(CutError::OpenBoundary)
        );
    }

    #[test]
    fn ignores_duplicate_edges() {
        let mut graph = IntersectionGraph::new();

        let a = Vec3::new(0.0, 0.0, 0.0);
        let b = Vec3::new(1.0, 0.0, 0.0);

        graph.add_segment(Segment { a, b }).unwrap();
        graph.add_segment(Segment { a: b, b: a }).unwrap();

        assert_eq!(graph.node_count, 2);
        assert_eq!(graph.edge_count, 1);
    }

    #[test]
    fn extracts_multiple_loops() {
        let mut graph = IntersectionGraph::new();

        add_square(&mut graph, 0.0);
        add_square(&mut graph, 2.0);

        graph.extract_loops().unwrap();

        assert_eq!(graph.loop_count, 2);
        assert_eq!(graph.loops[0].count, 4);
        assert_eq!(graph.loops[1].count, 4);
    }

    #[test]
    fn counts_connected_components() {
        let mut graph = IntersectionGraph::new();

        add_square(&mut graph, 0.0);
        add_square(&mut graph, 2.0);

        assert_eq!(graph.connected_component_count(), 2);
    }

    #[test]
    fn supports_custom_weld_tolerance() {
        let mut graph = IntersectionGraph::new();

        graph.set_weld_tolerance(0.01);

        graph.add_segment(Segment {
            a: Vec3::new(0.0, 0.0, 0.0),
            b: Vec3::new(1.0, 0.0, 0.0),
        }).unwrap();

        graph.add_segment(Segment {
            a: Vec3::new(0.005, 0.0, 0.0),
            b: Vec3::new(1.0, 1.0, 0.0),
        }).unwrap();

        assert_eq!(graph.node_count, 3);
    }

    #[test]
    fn rejects_non_finite_segment() {
        let mut graph = IntersectionGraph::new();

        assert_eq!(
            graph.add_segment(Segment {
                a: Vec3::new(f32::NAN, 0.0, 0.0),
                b: Vec3::new(1.0, 0.0, 0.0),
            }),
            Err(CutError::InvalidMesh)
        );

        assert_eq!(graph.node_count, 0);
        assert_eq!(graph.edge_count, 0);
    }

    #[test]
    fn ignores_zero_length_segment() {
        let mut graph = IntersectionGraph::new();

        graph.add_segment(Segment {
            a: Vec3::ZERO,
            b: Vec3::ZERO,
        }).unwrap();

        assert_eq!(graph.node_count, 0);
        assert_eq!(graph.edge_count, 0);
    }

    #[test]
    fn repeated_loop_extraction_is_safe() {
        let mut graph = IntersectionGraph::new();

        add_square(&mut graph, 0.0);

        graph.extract_loops().unwrap();
        graph.extract_loops().unwrap();

        assert_eq!(graph.loop_count, 1);
        assert_eq!(graph.loops[0].count, 4);
    }

    #[test]
    fn rejects_self_edge() {
        let mut graph = IntersectionGraph::new();

        graph.node_count = 1;
        graph.nodes[0] = Vec3::ZERO;
        graph.edge_count = 1;

        graph.edges[0] = GraphEdge {
            a: 0,
            b: 0,
            solid_triangle: 0,
            surface_triangle: 0,
        };

        assert_eq!(
            graph.validate_closed_loops(),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn rejects_invalid_edge_index() {
        let mut graph = IntersectionGraph::new();

        graph.node_count = 1;
        graph.nodes[0] = Vec3::ZERO;
        graph.edge_count = 1;

        graph.edges[0] = GraphEdge {
            a: 0,
            b: 5,
            solid_triangle: 0,
            surface_triangle: 0,
        };

        assert_eq!(
            graph.validate_closed_loops(),
            Err(CutError::InvalidMesh)
        );
    }

    #[test]
    fn compact_loop_storage_has_correct_offsets() {
        let mut graph = IntersectionGraph::new();

        add_square(&mut graph, 0.0);
        add_square(&mut graph, 2.0);

        graph.extract_loops().unwrap();

        let first = graph.loops[0];
        let second = graph.loops[1];

        assert_eq!(first.start, 0);
        assert_eq!(first.count, 4);

        assert_eq!(second.start, 4);
        assert_eq!(second.count, 4);
    }

    #[test]
    fn loop_range_rejects_invalid_index() {
        let graph = IntersectionGraph::new();

        assert!(graph.loop_range(0).is_none());
    }

    #[test]
    fn clear_resets_graph_counts() {
        let mut graph = IntersectionGraph::new();

        add_square(&mut graph, 0.0);
        graph.extract_loops().unwrap();

        graph.clear();

        assert_eq!(graph.node_count, 0);
        assert_eq!(graph.edge_count, 0);
        assert_eq!(graph.loop_count, 0);
    }

    #[test]
    fn rejects_graph_capacity_overflow() {
        let mut graph = IntersectionGraph::new();

        for i in 0..MAX_GRAPH_NODES {
            graph.nodes[i] = Vec3::new(i as f32, 0.0, 0.0);
        }

        graph.node_count = MAX_GRAPH_NODES;

        assert_eq!(
            graph.add_segment(Segment {
                a: Vec3::new(500.0, 0.0, 0.0),
                b: Vec3::new(501.0, 0.0, 0.0),
            }),
            Err(CutError::CapacityExceeded)
        );
    }

    #[test]
    fn clear_preserves_weld_tolerance() {
        let mut graph = IntersectionGraph::new();

        graph.set_weld_tolerance(0.001);
        add_square(&mut graph, 0.0);

        graph.clear();

        assert_eq!(graph.weld_tolerance(), 0.001);
        assert_eq!(graph.node_count, 0);
    }
}
