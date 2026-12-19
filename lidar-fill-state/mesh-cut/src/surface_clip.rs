//! Constrained triangulation of one source face at a time.
use crate::{intersect_triangles, CutError, Mesh, Triangle, Vec3};
use CutError::*;

const N: usize = 256;
const EPS: f32 = 1e-5;

pub(crate) fn vertices(m: &Mesh, t: Triangle) -> [Vec3; 3] {
    t.indices.map(|i| m.vertices[i as usize])
}

pub(crate) struct Face {
    p: [Vec3; N],
    len: usize,
    edges: [[u8; 2]; 3 * N],
    count: usize,

    axis: usize,
    sign: f64,
}

impl Face {
    pub const fn new() -> Self {
        Self {
            p: [Vec3::ZERO; N],
            len: 0,
            edges: [[0; 2]; 3 * N],
            count: 0,

            axis: 0,
            sign: 1.,
        }
    }
    fn insert(&mut self, p: Vec3) -> Result<usize, CutError> {
        if let Some(i) = self.p[..self.len]
            .iter()
            .position(|q| q.distance_squared(p) <= EPS * EPS)
        {
            return Ok(i);
        }
        if self.len == N {
            return Err(CapacityExceeded);
        }
        self.p[self.len] = p;

        self.len += 1;
        Ok(self.len - 1)
    }
    fn xy(&self, i: usize) -> (f64, f64) {
        let p = self.p[i];
        let (x, y) = match self.axis {
            0 => (p.y, p.z),
            1 => (p.z, p.x),
            _ => (p.x, p.y),
        };
        (x as f64, y as f64)
    }
    fn turn(&self, a: usize, b: usize, c: usize) -> f64 {
        let (x, y) = self.xy(a);
        let (u, v) = self.xy(b);
        let (r, s) = self.xy(c);
        self.sign * ((u - x) * (s - y) - (v - y) * (r - x))
    }
    fn connect(&mut self, a: usize, b: usize, required: bool) -> Result<(), CutError> {
        if a == b
            || self.edges[..self.count].iter().any(|&[i, j]| {
                (i as usize == a && j as usize == b) || (i as usize == b && j as usize == a)
            })
        {
            return Ok(());
        }
        let ab = self.p[b].sub(self.p[a]);
        let l = ab.length_squared();
        // A long diagonal must not skip over a boundary or seam vertex.
        for k in 0..self.len {
            if k == a || k == b {
                continue;
            }
            let ak = self.p[k].sub(self.p[a]);
            let t = ak.dot(ab);
            if t > 0. && t < l && ak.cross(ab).length_squared() <= EPS * EPS * l {
                return if required {
                    Err(KeepPointAmbiguous)
                } else {
                    Ok(())
                };
            }
        }
        for &[i, j] in &self.edges[..self.count] {
            let (i, j) = (i as usize, j as usize);
            if a == i || a == j || b == i || b == j {
                continue;
            }
            if self.turn(a, b, i) * self.turn(a, b, j) < 0.
                && self.turn(i, j, a) * self.turn(i, j, b) < 0.
            {
                return if required {
                    Err(SelfIntersection)
                } else {
                    Ok(())
                };
            }
        }
        if self.count == self.edges.len() {
            return Err(CapacityExceeded);
        }
        self.edges[self.count] = [a as u8, b as u8];
        self.count += 1;

        Ok(())
    }

    pub fn split(
        &mut self,
        m: &Mesh,
        t: Triangle,
        other: &Mesh,
        cap: bool,
        mut emit: impl FnMut([Vec3; 3]) -> Result<(), CutError>,
    ) -> Result<(), CutError> {
        let tri = vertices(m, t);
        self.len = 0;
        self.count = 0;
        for v in tri {
            self.insert(v)?;
        }
        if self.len != 3 {
            return Err(DegenerateTriangle);
        }
        let n = tri[1].sub(tri[0]).cross(tri[2].sub(tri[0]));
        self.axis = if n.x.abs() >= n.y.abs().max(n.z.abs()) {
            0
        } else if n.y.abs() >= n.z.abs() {
            1
        } else {
            2
        };
        self.sign = 1.;
        if self.turn(0, 1, 2) < 0. {
            self.sign = -1.;
        }
        for q in &other.triangles[..other.triangle_count] {
            let points = vertices(other, *q);
            if separated(tri, points) {
                continue;
            }
            // Same operand order in both passes gives identical seam coordinates.
            let seg = if cap {
                intersect_triangles(q, other, &t, m)
            } else {
                intersect_triangles(&t, m, q, other)
            }?;
            if let Some(s) = seg {
                let a = self.insert(s.a)?;
                let b = self.insert(s.b)?;
                self.connect(a, b, true)?;
            }
        }
        if self.len == 3 {
            return emit(tri);
        }
        // Complete the planar graph greedily. This also handles a closed contour
        // inside one triangle and several disconnected cuts on the same face.
        for a in 0..self.len {
            for b in a + 1..self.len {
                self.connect(a, b, false)?;
            }
        }
        let area = self.turn(0, 1, 2);
        let mut sum = 0.;
        // A sparse edge list keeps the scratch size linear in vertex count.
        // Visit each triangle only at its lowest numbered corner.
        let edges = &self.edges[..self.count];
        for a in 0..self.len {
            let mut adjacent = [false; N];
            for &[i, j] in edges {
                if i as usize == a {
                    adjacent[j as usize] = true
                }
                if j as usize == a {
                    adjacent[i as usize] = true
                }
            }
            for b in a + 1..self.len {
                if !adjacent[b] {
                    continue;
                }
                let mut best = None;
                // The first common neighbor CCW from ab bounds its left face.
                for &[i, j] in edges {
                    let c = if i as usize == b {
                        j as usize
                    } else if j as usize == b {
                        i as usize
                    } else {
                        continue;
                    };
                    if adjacent[c]
                        && self.turn(a, b, c) > 0.
                        && best.map_or(true, |d| self.turn(a, c, d) > 0.)
                    {
                        best = Some(c);
                    }
                }
                if let Some(c) = best {
                    if c > a {
                        sum += self.turn(a, b, c);
                        emit([self.p[a], self.p[b], self.p[c]])?;
                    }
                }
            }
        }
        if (area - sum).abs() > area * 1e-4 {
            return Err(KeepPointAmbiguous);
        }
        Ok(())
    }
}
fn separated(a: [Vec3; 3], b: [Vec3; 3]) -> bool {
    for axis in 0..3 {
        let coord = |p: Vec3| match axis {
            0 => p.x,
            1 => p.y,
            _ => p.z,
        };
        let [x, y, z] = a.map(coord);
        let [u, v, w] = b.map(coord);
        if x.max(y).max(z) + EPS < u.min(v).min(w) || u.max(v).max(w) + EPS < x.min(y).min(z) {
            return true;
        }
    }
    false
}

// Ray parity only on the closed solid. Retry rays that graze an edge.
pub(crate) fn inside(m: &Mesh, p: Vec3) -> Result<bool, CutError> {
    'ray: for i in 0..9 {
        let f = i as f32;
        let d = Vec3::new(1., 0.371 + 0.317 * f, -0.619 + 0.091 * f * f);
        let mut odd = false;
        for &t in &m.triangles[..m.triangle_count] {
            let [a, b, c] = vertices(m, t);
            let e = b.sub(a);
            let g = c.sub(a);
            let h = d.cross(g);
            let det = e.dot(h);
            let s = p.sub(a);
            if det.abs() <= 1e-7 * libm::sqrtf(e.cross(g).length_squared()) {
                let n = e.cross(g);
                if n.dot(s).abs() <= EPS * libm::sqrtf(n.length_squared()) {
                    continue 'ray;
                }
                continue;
            }
            let u = s.dot(h) / det;
            if u < -EPS || u > 1. + EPS {
                continue;
            }
            let q = s.cross(e);
            let v = d.dot(q) / det;
            if v < -EPS || u + v > 1. + EPS {
                continue;
            }
            let distance = g.dot(q) / det;
            if distance < 0. {
                continue;
            }
            if u < EPS || v < EPS || u + v > 1. - EPS {
                continue 'ray;
            }
            odd = !odd;
        }
        return Ok(odd);
    }
    Err(KeepPointAmbiguous)
}
