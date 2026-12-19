
use core::prelude::rust_2021::*;

use crate::intersection_graph::{GraphLoop, IntersectionGraph};
use crate::math::Vec3;
use crate::mesh::{CutError, Mesh, Triangle};

const EPS: f32 = 1.0e-5;
const MAX_CAP_VERTICES: usize = 512;

#[derive(Clone, Copy, Default)]
struct Point2 {
    x: f32,
    y: f32,
}

fn project(point: Vec3, axis: usize) -> Point2 {
    match axis {
        0 => Point2 { x: point.y, y: point.z },
        1 => Point2 { x: point.x, y: point.z },
        _ => Point2 { x: point.x, y: point.y },
    }
}

fn cross2(a: Point2, b: Point2, c: Point2) -> f32 {
    (b.x - a.x) * (c.y - a.y)
        - (b.y - a.y) * (c.x - a.x)
}

fn signed_area(points: &[Point2], count: usize) -> f32 {
    let mut area = 0.0;

    for i in 0..count {
        let a = points[i];
        let b = points[(i + 1) % count];

        area += a.x * b.y - b.x * a.y;
    }

    area * 0.5
}

fn point_in_triangle(
    p: Point2,
    a: Point2,
    b: Point2,
    c: Point2,
) -> bool {
    let ab = cross2(a, b, p);
    let bc = cross2(b, c, p);
    let ca = cross2(c, a, p);

    (ab >= -EPS && bc >= -EPS && ca >= -EPS)
        || (ab <= EPS && bc <= EPS && ca <= EPS)
}

fn add_cap_triangle(
    mesh: &mut Mesh,
    a: u16,
    b: u16,
    c: u16,
) -> Result<(), CutError> {
    if a == b || b == c || c == a {
        return Ok(());
    }

    mesh.add_triangle(Triangle {
        indices: [a, b, c],
    })
}

fn triangulate_loop(
    graph: &IntersectionGraph,
    loop_data: &GraphLoop,
    output: &mut Mesh,
    reverse: bool,
) -> Result<(), CutError> {
    let count = loop_data.count;

    if count < 3 || count > MAX_CAP_VERTICES {
        return Err(CutError::InvalidMesh);
    }

    let first_index = graph.loop_nodes[loop_data.start] as usize;

    if first_index >= graph.node_count {
        return Err(CutError::InvalidMesh);
    }

    let first = graph.nodes[first_index];

    let mut min = first;
    let mut max = first;

    for i in 1..count {
        let node = graph.loop_nodes[loop_data.start + i] as usize;

        if node >= graph.node_count {
            return Err(CutError::InvalidMesh);
        }

        let p = graph.nodes[node];

        min.x = min.x.min(p.x);
        min.y = min.y.min(p.y);
        min.z = min.z.min(p.z);

        max.x = max.x.max(p.x);
        max.y = max.y.max(p.y);
        max.z = max.z.max(p.z);
    }

    let extent = max.sub(min);

    // Drop the axis with the smallest extent.
    // This preserves the largest projected area.
    let axis = if extent.x <= extent.y && extent.x <= extent.z {
        0
    } else if extent.y <= extent.z {
        1
    } else {
        2
    };

    let mut points = [Point2::default(); MAX_CAP_VERTICES];
    let mut indices = [0u16; MAX_CAP_VERTICES];

    for i in 0..count {
        let node = graph.loop_nodes[loop_data.start + i] as usize;

        points[i] = project(graph.nodes[node], axis);
        indices[i] = graph.loop_nodes[loop_data.start + i];
    }

    let area = signed_area(&points, count);

    if area.abs() <= EPS {
        return Err(CutError::DegenerateTriangle);
    }

    let ccw = area > 0.0;

    let mut remaining = count;
    let mut guard = 0;

    while remaining > 3 {
        let mut ear_found = false;

        for i in 0..remaining {
            let previous = if i == 0 {
                remaining - 1
            } else {
                i - 1
            };

            let next = (i + 1) % remaining;

            let a = points[previous];
            let b = points[i];
            let c = points[next];

            let convexity = cross2(a, b, c);

            if (ccw && convexity <= EPS)
                || (!ccw && convexity >= -EPS)
            {
                continue;
            }

            let mut contains_point = false;

            for j in 0..remaining {
                if j == previous || j == i || j == next {
                    continue;
                }

                if point_in_triangle(points[j], a, b, c) {
                    contains_point = true;
                    break;
                }
            }

            if contains_point {
                continue;
            }

            if reverse {
                add_cap_triangle(
                    output,
                    indices[next],
                    indices[i],
                    indices[previous],
                )?;
            } else {
                add_cap_triangle(
                    output,
                    indices[previous],
                    indices[i],
                    indices[next],
                )?;
            }

            for j in i..remaining - 1 {
                points[j] = points[j + 1];
                indices[j] = indices[j + 1];
            }

            remaining -= 1;
            ear_found = true;
            break;
        }

        guard += 1;

        if !ear_found || guard > count * count {
            return Err(CutError::InvalidMesh);
        }
    }

    if reverse {
        add_cap_triangle(
            output,
            indices[2],
            indices[1],
            indices[0],
        )?;
    } else {
        add_cap_triangle(
            output,
            indices[0],
            indices[1],
            indices[2],
        )?;
    }

    Ok(())
}

/// Triangulates all extracted intersection loops.
///
/// The output mesh must already contain graph vertices
/// in exactly the same order as the graph nodes.
pub fn triangulate_caps(
    graph: &IntersectionGraph,
    output: &mut Mesh,
    reverse: bool,
) -> Result<(), CutError> {
    graph.validate_closed_loops()?;

    for i in 0..graph.loop_count {
        triangulate_loop(
            graph,
            &graph.loops[i],
            output,
            reverse,
        )?;
    }

    output.validate()
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::intersection::Segment;
    use crate::intersection_graph::IntersectionGraph;

    fn make_square_graph() -> IntersectionGraph {
        let mut graph = IntersectionGraph::new();

        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];

        for i in 0..4 {
            graph.add_segment(Segment {
                a: points[i],
                b: points[(i + 1) % 4],
            }).unwrap();
        }

        graph.extract_loops().unwrap();

        graph
    }

    fn make_output(graph: &IntersectionGraph) -> Mesh {
        let mut mesh = Mesh::new();

        for i in 0..graph.node_count {
            mesh.add_vertex(graph.nodes[i]).unwrap();
        }

        mesh
    }

    #[test]
    fn triangulates_square_cap() {
        let graph = make_square_graph();
        let mut output = make_output(&graph);

        triangulate_caps(&graph, &mut output, false).unwrap();

        assert_eq!(output.triangle_count, 2);
        assert!(output.validate().is_ok());
    }

    #[test]
    fn triangulates_reversed_cap() {
        let graph = make_square_graph();
        let mut output = make_output(&graph);

        triangulate_caps(&graph, &mut output, true).unwrap();

        assert_eq!(output.triangle_count, 2);
        assert!(output.validate().is_ok());
    }

    #[test]
    fn rejects_open_graph() {
        let mut graph = IntersectionGraph::new();

        graph.add_segment(Segment {
            a: Vec3::ZERO,
            b: Vec3::new(1.0, 0.0, 0.0),
        }).unwrap();

        let mut output = Mesh::new();

        assert_eq!(
            triangulate_caps(&graph, &mut output, false),
            Err(CutError::OpenBoundary)
        );
    }

    #[test]
    fn triangulates_vertical_square() {
        let mut graph = IntersectionGraph::new();

        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 2.0),
            Vec3::new(0.0, 0.0, 2.0),
        ];

        for i in 0..4 {
            graph.add_segment(Segment {
                a: points[i],
                b: points[(i + 1) % 4],
            }).unwrap();
        }

        graph.extract_loops().unwrap();

        let mut output = make_output(&graph);

        triangulate_caps(&graph, &mut output, false).unwrap();

        assert_eq!(output.triangle_count, 2);
    }
}
