use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Default)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    pub fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }

    pub fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }

    pub fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }

    pub fn lerp(self, other: Self, t: f64) -> Self {
        Self::new(
            self.x + (other.x - self.x) * t,
            self.y + (other.y - self.y) * t,
            self.z + (other.z - self.z) * t,
        )
    }

    pub fn norm_xy(self) -> f64 {
        (self.x * self.x + self.y * self.y).sqrt()
    }

    pub fn rotate_z(self, deg: f64) -> Self {
        let rad = deg * PI / 180.0;
        let c = rad.cos();
        let s = rad.sin();
        Self::new(self.x * c - self.y * s, self.x * s + self.y * c, self.z)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Pose6D {
    pub pos: Vec3,
    pub rot: Vec3, // roll/pitch/yaw degrees
}

impl Pose6D {
    pub fn new(px: f64, py: f64, pz: f64, rx: f64, ry: f64, rz: f64) -> Self {
        Self {
            pos: Vec3::new(px, py, pz),
            rot: Vec3::new(rx, ry, rz),
        }
    }
}
