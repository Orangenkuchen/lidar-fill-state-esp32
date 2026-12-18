use core::prelude::rust_2021::*;

#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    pub fn dot(self, b: Self) -> f32 {
        self.x * b.x + self.y * b.y + self.z * b.z
    }

    pub fn cross(self, b: Self) -> Self {
        Self {
            x: self.y * b.z - self.z * b.y,
            y: self.z * b.x - self.x * b.z,
            z: self.x * b.y - self.y * b.x,
        }
    }

    pub fn add(self, b: Self) -> Self {
        Self::new(
            self.x + b.x,
            self.y + b.y,
            self.z + b.z,
        )
    }

    pub fn sub(self, b: Self) -> Self {
        Self::new(
            self.x - b.x,
            self.y - b.y,
            self.z - b.z,
        )
    }

    pub fn mul(self, s: f32) -> Self {
        Self::new(
            self.x * s,
            self.y * s,
            self.z * s,
        )
    }

    pub fn length_squared(self) -> f32 {
        self.dot(self)
    }

    pub fn distance_squared(self, b: Self) -> f32 {
        self.sub(b).length_squared()
    }

    pub fn normalized(self) -> Option<Self> {
        let len_sq = self.length_squared();

        if len_sq < 1.0e-12 {
            return None;
        }

        let inv_len = 1.0 / libm::sqrtf(len_sq);

        Some(self.mul(inv_len))
    }
}
