//! Closed, oriented surface cut. See README for the input contract.
use crate::{
    classify_point,
    mesh::MeshStorage,
    surface_clip::{inside, vertices, Face},
    CutError, Mesh, SurfaceSide, Triangle, Vec3,
};
use CutError::*;

const LIMIT: usize = 1536;
const KEEP: usize = LIMIT;
const DROP: usize = LIMIT + 1;
/// Stages both sides of the subdivided solid and the interior cutter patches.
pub type CutMesh = MeshStorage<640, LIMIT>;

/// Reusable scratch space. Put this and the three meshes in static storage.
pub struct Workspace {
    face: Face,
    parent: [u16; LIMIT + 2],
}
impl Workspace {
    pub const fn new() -> Self {
        Self {
            face: Face::new(),
            parent: [0; LIMIT + 2],
        }
    }
    fn root(&mut self, mut x: usize) -> usize {
        while self.parent[x] as usize != x {
            self.parent[x] = self.parent[self.parent[x] as usize];
            x = self.parent[x] as usize;
        }
        x
    }
    fn join(&mut self, x: usize, y: usize) -> Result<(), CutError> {
        let a = self.root(x);
        let b = self.root(y);
        if a != b {
            if a.min(b) >= LIMIT {
                return Err(InconsistentWinding);
            }
            self.parent[a.min(b)] = a.max(b) as u16;
        }
        Ok(())
    }
}

fn edges(t: Triangle) -> [(u16, u16); 3] {
    let [a, b, c] = t.indices;
    [(a, b), (b, c), (c, a)]
}
fn check_surface(m: &Mesh) -> Result<(), CutError> {
    m.validate()?;
    if m.triangle_count == 0 {
        return Err(InvalidMesh);
    }
    let ts = &m.triangles[..m.triangle_count];
    for &t in ts {
        for (a, b) in edges(t) {
            let mut found = false;
            for &q in ts {
                if edges(q).contains(&(a, b)) {
                    if found {
                        return Err(InconsistentWinding);
                    }
                    found = true;
                }
            }
        }
    }
    Ok(())
}
fn center([a, b, c]: [Vec3; 3]) -> Vec3 {
    a.add(b).add(c).mul(1. / 3.)
}
fn append<const V: usize, const T: usize>(
    out: &mut MeshStorage<V, T>,
    [a, b, c]: [Vec3; 3],
) -> Result<(), CutError> {
    let indices = [
        out.add_vertex_welded(a)?,
        out.add_vertex_welded(b)?,
        out.add_vertex_welded(c)?,
    ];
    out.add_triangle(Triangle { indices })
}

/// Convenience entry point using stack scratch. Prefer the explicit workspace on MCUs.
pub fn cut_negative_side<const V: usize, const T: usize>(
    solid: &Mesh,
    surface: &Mesh,
    out: &mut MeshStorage<V, T>,
) -> Result<(), CutError> {
    cut_with_workspace(solid, surface, out, &mut Workspace::new())
}

/// Retain the negative side of an oriented cutter. Clears out on error.
/// A successful empty result has zero vertices and triangles.
pub fn cut_with_workspace<const V: usize, const T: usize>(
    solid: &Mesh,
    surface: &Mesh,
    out: &mut MeshStorage<V, T>,
    work: &mut Workspace,
) -> Result<(), CutError> {
    out.clear();
    let result = run(solid, surface, out, work);
    if result.is_err() {
        out.clear()
    }
    result
}
fn run<const V: usize, const T: usize>(
    solid: &Mesh,
    surface: &Mesh,
    out: &mut MeshStorage<V, T>,
    work: &mut Workspace,
) -> Result<(), CutError> {
    solid.validate_watertight()?;
    check_surface(surface)?;
    out.set_weld_tolerance(1e-5);
    let origin = solid.vertices[0];
    let mut volume = 0.;
    for &t in &solid.triangles[..solid.triangle_count] {
        let [a, b, c] = vertices(solid, t).map(|p| p.sub(origin));
        volume += a.dot(b.cross(c)) as f64;
    }
    if !volume.is_finite() || volume == 0. {
        return Err(InvalidMesh);
    }
    for &t in &solid.triangles[..solid.triangle_count] {
        work.face.split(solid, t, surface, false, |mut p| {
            if volume < 0. {
                p.swap(1, 2)
            }
            append(out, p)
        })?;
    }
    let split = out.triangle_count;
    if split > LIMIT {
        return Err(CapacityExceeded);
    }
    out.validate_watertight()?;
    for &t in &surface.triangles[..surface.triangle_count] {
        work.face.split(surface, t, solid, true, |p| {
            if inside(solid, center(p))? {
                append(out, p)?;
            }
            Ok(())
        })?;
    }
    if out.vertex_count > LIMIT {
        return Err(CapacityExceeded);
    }
    for (i, p) in work.parent.iter_mut().enumerate() {
        *p = i as u16;
    }
    let ts = &out.triangles[..split];
    let caps = &out.triangles[split..out.triangle_count];
    // A cap boundary runs opposite the retained solid edge. Join adjacent
    // solid fragments everywhere else, independent of distance to other folds.
    for (i, &t) in ts.iter().enumerate() {
        for (a, b) in edges(t) {
            if a > b {
                continue;
            }
            let j = ts
                .iter()
                .position(|&q| edges(q).contains(&(b, a)))
                .ok_or(OpenBoundary)?;
            let mut balance = 0i32;
            for &q in caps {
                let e = edges(q);
                balance += e.contains(&(a, b)) as i32 - e.contains(&(b, a)) as i32;
            }
            match balance {
                0 => work.join(i, j)?,
                1 => {
                    work.join(i, DROP)?;
                    work.join(j, KEEP)?;
                }
                -1 => {
                    work.join(i, KEEP)?;
                    work.join(j, DROP)?;
                }
                _ => return Err(InconsistentWinding),
            }
        }
    }
    // A shell without a seam has no topological seed. Use its nearest
    // oriented feature at one representative point, once for the whole shell.
    for (i, &t) in ts.iter().enumerate() {
        if work.root(i) < LIMIT {
            let p = center(t.indices.map(|id| out.vertices[id as usize]));
            let side = match classify_point(p, surface)? {
                SurfaceSide::Negative => KEEP,
                SurfaceSide::Positive => DROP,
                SurfaceSide::OnSurface => return Err(KeepPointAmbiguous),
            };
            work.join(i, side)?;
        }
    }
    let mut n = 0;
    for i in 0..out.triangle_count {
        if i >= split || work.root(i) == KEEP {
            out.triangles[n] = out.triangles[i];
            n += 1;
        }
    }
    out.triangle_count = n;
    // Reuse the component table as a vertex remap.
    let map = &mut work.parent[..out.vertex_count];
    map.fill(u16::MAX);
    for t in &out.triangles[..n] {
        for i in t.indices {
            map[i as usize] = 0;
        }
    }
    out.vertex_count = 0;
    for (i, v) in map.iter_mut().enumerate() {
        if *v == 0 {
            *v = out.vertex_count as u16;
            out.vertices[out.vertex_count] = out.vertices[i];
            out.vertex_count += 1;
        }
    }
    for t in &mut out.triangles[..n] {
        t.indices = t.indices.map(|i| map[i as usize]);
    }
    if n != 0 {
        out.validate_watertight()?;
    }
    Ok(())
}
