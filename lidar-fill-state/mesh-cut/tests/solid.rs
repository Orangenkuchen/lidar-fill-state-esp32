use mesh_cut::*;
fn cube() -> Mesh {
    let mut m = Mesh::new();
    for z in [-1., 1.] {
        for (x, y) in [(-1., -1.), (1., -1.), (1., 1.), (-1., 1.)] {
            m.add_vertex(Vec3::new(x, y, z)).unwrap();
        }
    }
    for indices in [
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ] {
        m.add_triangle(Triangle { indices }).unwrap();
    }
    m
}
fn strip(path: &[(f32, f32)]) -> Mesh {
    let mut m = Mesh::new();
    for &(x, z) in path {
        for y in [-2., 2.] {
            m.add_vertex(Vec3::new(x, y, z)).unwrap();
        }
        let i = m.vertex_count as u16;
        if i >= 4 {
            quad(&mut m, i - 4, i - 2, i - 1, i - 3);
        }
    }
    m
}
fn quad(m: &mut Mesh, a: u16, b: u16, c: u16, d: u16) {
    for indices in [[a, b, c], [a, c, d]] {
        m.add_triangle(Triangle { indices }).unwrap();
    }
}
fn flip(m: &mut Mesh) {
    for t in &mut m.triangles[..m.triangle_count] {
        t.indices.swap(1, 2);
    }
}
fn check(m: &Mesh, s: &Mesh, expected: f32) -> CutMesh {
    let mut o = CutMesh::new();
    cut_with_workspace(m, s, &mut o, &mut Workspace::new()).unwrap();
    if expected == 0. {
        assert_eq!((o.vertex_count, o.triangle_count), (0, 0));
        return o;
    }
    o.validate_watertight().unwrap();
    let mut vol = 0f64;
    for t in &o.triangles[..o.triangle_count] {
        let [a, b, c] = t.indices.map(|i| o.vertices[i as usize]);
        vol += a.dot(b.cross(c)) as f64 / 6.;
    }
    assert!(
        (vol - expected as f64).abs() < 2e-4,
        "volume {vol}, expected {expected}"
    );
    o
}
#[test]
fn planes() {
    let mut m = cube();
    for z in [-2., -0.8, 0., 0.33, 2.] {
        let mut s = strip(&[(-2., z), (2., z)]);
        let v = (4.0 * (1. + z)).clamp(0., 8.);
        check(&m, &s, v);
        flip(&mut s);
        check(&m, &s, 8. - v);
        flip(&mut m);
    }
}
#[test]
fn crease() {
    let s = strip(&[(-2., -1.), (0., 0.5), (2., -1.)]);
    let o = check(&cube(), &s, 4.5);
    assert!(o.vertices[..o.vertex_count].iter().any(|v| v.z == 0.5));
}
#[test]
fn hairpin() {
    let mut s = strip(&[(-2., -0.5), (2., -0.5), (2., 0.5), (-2., 0.5)]);
    let o = check(&cube(), &s, 4.);
    assert!(o.vertices[..o.vertex_count]
        .iter()
        .all(|v| v.z.abs() >= 0.49999));
    flip(&mut s);
    let o = check(&cube(), &s, 4.);
    assert!(o.vertices[..o.vertex_count]
        .iter()
        .all(|v| v.z.abs() <= 0.50001));
}
#[test]
fn three_passes() {
    let s = strip(&[
        (-2., -0.7),
        (2., -0.7),
        (2., 0.1),
        (-2., 0.1),
        (-2., 0.6),
        (2., 0.6),
    ]);
    check(&cube(), &s, 3.2);
}
#[test]
fn grid_200() {
    let mut s = Mesh::new();
    for j in 0..12 {
        for i in 0..16 {
            let k = s
                .add_vertex(Vec3::new(
                    (i as f32 - 7.5) * 0.16,
                    (j as f32 - 5.5) * 0.21,
                    0.125,
                ))
                .unwrap();
            if i > 0 && j > 0 {
                quad(&mut s, k - 17, k - 16, k, k - 1);
            }
        }
    }
    let o = check(&cube(), &s, 4.5);
    println!(
        "output {} vertices {} triangles",
        o.vertex_count, o.triangle_count
    );
}
#[test]
fn failures() {
    let mut s = strip(&[(-2., 0.), (0., 0.)]);
    let mut o = cube();
    assert!(cut_negative_side(&cube(), &s, &mut o).is_err());
    assert_eq!(o.triangle_count, 0);
    s.triangles[0].indices.swap(0, 1);
    assert_eq!(
        cut_negative_side(&cube(), &s, &mut o),
        Err(CutError::InconsistentWinding)
    );
    let mut tiny = mesh::MeshStorage::<8, 12>::new();
    assert_eq!(
        cut_negative_side(&cube(), &strip(&[(-2., 0.), (2., 0.)]), &mut tiny),
        Err(CutError::CapacityExceeded)
    );
    assert_eq!(tiny.vertex_count, 0);
}
#[test]
fn tilted_sweep() {
    for i in 0..100 {
        let a = i as f32 * 0.008;
        let b = 0.9 - a;
        let mut s = strip(&[(-2., 0.), (2., 0.)]);
        for p in &mut s.vertices[..4] {
            p.z = a * p.x + b * p.y;
        }
        check(&cube(), &s, 4.);
    }
}
#[test]
fn diagonal_through_edges() {
    check(&cube(), &strip(&[(-2., -2.), (2., 2.)]), 4.);
}
#[test]
fn hole_in_one_face() {
    let mut s = Mesh::new();
    for (x, y, z) in [
        (0.5, -0.5, 0.),
        (0.25, -0.75, 2.),
        (0.75, -0.75, 2.),
        (0.75, -0.25, 2.),
        (0.25, -0.25, 2.),
    ] {
        s.add_vertex(Vec3::new(x, y, z)).unwrap();
    }
    for indices in [[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 1]] {
        s.add_triangle(Triangle { indices }).unwrap();
    }
    check(&cube(), &s, 8. - 0.25 * 0.25 / 3.);
    flip(&mut s);
    check(&cube(), &s, 0.25 * 0.25 / 3.);
}
#[test]
fn corrugated_200() {
    let mut s = Mesh::new();
    for j in 0..12 {
        for i in 0..16 {
            let z = ((i * 19 + j * 7 + i * j * 3) % 23) as f32 * 0.05 - 0.55;
            let k = s
                .add_vertex(Vec3::new(
                    (i as f32 - 7.5) * 0.16,
                    (j as f32 - 5.5) * 0.21,
                    z,
                ))
                .unwrap();
            if i > 0 && j > 0 {
                quad(&mut s, k - 17, k - 16, k, k - 1);
            }
        }
    }
    let mut o = CutMesh::new();
    let mut vol = 0f64;
    for _ in 0..2 {
        cut_negative_side(&cube(), &s, &mut o).unwrap();
        o.validate_watertight().unwrap();
        for t in &o.triangles[..o.triangle_count] {
            let [a, b, c] = t.indices.map(|i| o.vertices[i as usize]);
            vol += a.dot(b.cross(c)) as f64 / 6.;
        }
        flip(&mut s);
    }
    assert!((vol - 8.).abs() < 1e-4);
}
#[test]
fn dense_contour_200() {
    let mut m = Mesh::new();
    let n = 195u16;
    for i in 0..n {
        let angle = std::f32::consts::TAU * i as f32 / n as f32;
        m.add_vertex(Vec3::new(angle.cos(), angle.sin(), 0.))
            .unwrap();
    }
    m.add_vertex(Vec3::new(0., 0., 1.)).unwrap();
    m.add_vertex(Vec3::new(0., 0., -1.)).unwrap();
    for i in 0..n {
        let j = (i + 1) % n;
        for indices in [[i, j, n], [j, i, n + 1]] {
            m.add_triangle(Triangle { indices }).unwrap();
        }
    }
    let mut s = Mesh::new();
    for (x, y) in [(-4., -3.), (4., -3.), (0., 4.)] {
        s.add_vertex(Vec3::new(x, y, 0.2)).unwrap();
    }
    s.add_triangle(Triangle { indices: [0, 1, 2] }).unwrap();
    let area = n as f32 * 0.5 * (std::f32::consts::TAU / n as f32).sin();
    check(&m, &s, area * (2. - 0.8f32.powi(3)) / 3.);
}
#[test]
fn return_fold_inside_solid() {
    // The cutter turns back twice inside the cube, leaving a rectangular slot.
    let mut s = strip(&[(-2., -0.5), (0.4, -0.5), (0.4, 0.5), (-2., 0.5)]);
    check(&cube(), &s, 5.2);
    flip(&mut s);
    check(&cube(), &s, 2.8);
}
#[test]
fn coplanar_overlap_is_explicit() {
    let mut o = CutMesh::new();
    assert_eq!(
        cut_negative_side(&cube(), &strip(&[(-2., 1.), (2., 1.)]), &mut o),
        Err(CutError::CoplanarOverlap)
    );
    assert_eq!((o.vertex_count, o.triangle_count), (0, 0));
}
