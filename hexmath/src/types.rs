//! Core types for hexapod robotics
//!
//! Provides fundamental mathematical types used throughout the hexmath crate.

use std::ops::{Add, Mul, Sub};

/// 3D vector for positions and directions
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0, z: 0.0 };
    pub const UP: Self = Self { x: 0.0, y: 0.0, z: 1.0 };
    pub const DOWN: Self = Self { x: 0.0, y: 0.0, z: -1.0 };
    pub const FORWARD: Self = Self { x: 1.0, y: 0.0, z: 0.0 };

    #[inline]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    #[inline]
    pub fn scale(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }

    #[inline]
    pub fn length(self) -> f32 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    #[inline]
    pub fn length_xy(self) -> f32 {
        (self.x * self.x + self.y * self.y).sqrt()
    }

    #[inline]
    pub fn normalize(self) -> Self {
        let len = self.length();
        if len > 1e-6 {
            self.scale(1.0 / len)
        } else {
            Self::ZERO
        }
    }

    #[inline]
    pub fn dot(self, other: Self) -> f32 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    #[inline]
    pub fn cross(self, other: Self) -> Self {
        Self::new(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )
    }

    #[inline]
    pub fn lerp(self, other: Self, t: f32) -> Self {
        Self::new(
            self.x + (other.x - self.x) * t,
            self.y + (other.y - self.y) * t,
            self.z + (other.z - self.z) * t,
        )
    }

    /// Rotate around Z axis by given angle in degrees
    pub fn rotate_z(self, deg: f32) -> Self {
        let rad = deg.to_radians();
        let c = rad.cos();
        let s = rad.sin();
        Self::new(self.x * c - self.y * s, self.x * s + self.y * c, self.z)
    }

    /// Rotate around Y axis by given angle in degrees
    pub fn rotate_y(self, deg: f32) -> Self {
        let rad = deg.to_radians();
        let c = rad.cos();
        let s = rad.sin();
        Self::new(self.x * c + self.z * s, self.y, -self.x * s + self.z * c)
    }

    /// Rotate around X axis by given angle in degrees
    pub fn rotate_x(self, deg: f32) -> Self {
        let rad = deg.to_radians();
        let c = rad.cos();
        let s = rad.sin();
        Self::new(self.x, self.y * c - self.z * s, self.y * s + self.z * c)
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }
}

impl Mul<f32> for Vec3 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        self.scale(s)
    }
}

impl From<glam::Vec3> for Vec3 {
    fn from(v: glam::Vec3) -> Self {
        Self::new(v.x, v.y, v.z)
    }
}

impl From<Vec3> for glam::Vec3 {
    fn from(v: Vec3) -> Self {
        glam::Vec3::new(v.x, v.y, v.z)
    }
}

/// 6DOF pose (position + rotation)
#[derive(Clone, Copy, Debug, Default)]
pub struct Pose {
    /// Position in 3D space (mm)
    pub position: Vec3,
    /// Rotation as roll/pitch/yaw in degrees
    pub rotation: Vec3,
}

impl Pose {
    pub const IDENTITY: Self = Self {
        position: Vec3::ZERO,
        rotation: Vec3::ZERO,
    };

    pub fn new(px: f32, py: f32, pz: f32, roll: f32, pitch: f32, yaw: f32) -> Self {
        Self {
            position: Vec3::new(px, py, pz),
            rotation: Vec3::new(roll, pitch, yaw),
        }
    }

    pub fn from_position(pos: Vec3) -> Self {
        Self {
            position: pos,
            rotation: Vec3::ZERO,
        }
    }

    pub fn from_xyz(x: f32, y: f32, z: f32) -> Self {
        Self::from_position(Vec3::new(x, y, z))
    }

    /// Transform a point from body frame to world frame
    pub fn transform_point(&self, point: Vec3) -> Vec3 {
        // Apply rotation (roll, pitch, yaw) then translation
        let rotated = point
            .rotate_x(self.rotation.x)
            .rotate_y(self.rotation.y)
            .rotate_z(self.rotation.z);
        rotated + self.position
    }

    /// Transform a point from world frame to body frame
    pub fn inverse_transform_point(&self, point: Vec3) -> Vec3 {
        // Subtract translation then apply inverse rotation
        let translated = point - self.position;
        translated
            .rotate_z(-self.rotation.z)
            .rotate_y(-self.rotation.y)
            .rotate_x(-self.rotation.x)
    }
}

/// Joint angles for a single leg (in degrees)
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointAngles {
    /// Coxa (hip) rotation around vertical axis
    pub coxa: f32,
    /// Femur (thigh) rotation around horizontal axis
    pub femur: f32,
    /// Tibia (shin) rotation around horizontal axis  
    pub tibia: f32,
}

impl JointAngles {
    pub const ZERO: Self = Self {
        coxa: 0.0,
        femur: 0.0,
        tibia: 0.0,
    };

    pub fn new(coxa: f32, femur: f32, tibia: f32) -> Self {
        Self { coxa, femur, tibia }
    }

    /// Convert angles to radians
    pub fn to_radians(self) -> Self {
        Self {
            coxa: self.coxa.to_radians(),
            femur: self.femur.to_radians(),
            tibia: self.tibia.to_radians(),
        }
    }

    /// Clamp angles to given ranges
    pub fn clamp(self, min: Self, max: Self) -> Self {
        Self {
            coxa: self.coxa.clamp(min.coxa, max.coxa),
            femur: self.femur.clamp(min.femur, max.femur),
            tibia: self.tibia.clamp(min.tibia, max.tibia),
        }
    }

    /// Linear interpolation between two angle sets
    pub fn lerp(self, other: Self, t: f32) -> Self {
        Self {
            coxa: self.coxa + (other.coxa - self.coxa) * t,
            femur: self.femur + (other.femur - self.femur) * t,
            tibia: self.tibia + (other.tibia - self.tibia) * t,
        }
    }
}

/// Leg identifier
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LegId {
    LeftFront = 0,
    LeftMiddle = 1,
    LeftBack = 2,
    RightFront = 3,
    RightMiddle = 4,
    RightBack = 5,
}

impl LegId {
    pub const ALL: [LegId; 6] = [
        LegId::LeftFront,
        LegId::LeftMiddle,
        LegId::LeftBack,
        LegId::RightFront,
        LegId::RightMiddle,
        LegId::RightBack,
    ];

    pub const LEFT_LEGS: [LegId; 3] = [LegId::LeftFront, LegId::LeftMiddle, LegId::LeftBack];
    pub const RIGHT_LEGS: [LegId; 3] = [LegId::RightFront, LegId::RightMiddle, LegId::RightBack];

    /// Tripod A: Left Front, Right Middle, Left Back
    pub const TRIPOD_A: [LegId; 3] = [LegId::LeftFront, LegId::RightMiddle, LegId::LeftBack];
    /// Tripod B: Right Front, Left Middle, Right Back
    pub const TRIPOD_B: [LegId; 3] = [LegId::RightFront, LegId::LeftMiddle, LegId::RightBack];

    #[inline]
    pub fn index(self) -> usize {
        self as usize
    }

    #[inline]
    pub fn is_left(self) -> bool {
        matches!(self, LegId::LeftFront | LegId::LeftMiddle | LegId::LeftBack)
    }

    #[inline]
    pub fn is_right(self) -> bool {
        !self.is_left()
    }

    #[inline]
    pub fn is_front(self) -> bool {
        matches!(self, LegId::LeftFront | LegId::RightFront)
    }

    #[inline]
    pub fn is_middle(self) -> bool {
        matches!(self, LegId::LeftMiddle | LegId::RightMiddle)
    }

    #[inline]
    pub fn is_back(self) -> bool {
        matches!(self, LegId::LeftBack | LegId::RightBack)
    }

    /// Get the opposite leg (left <-> right)
    pub fn opposite(self) -> Self {
        match self {
            LegId::LeftFront => LegId::RightFront,
            LegId::LeftMiddle => LegId::RightMiddle,
            LegId::LeftBack => LegId::RightBack,
            LegId::RightFront => LegId::LeftFront,
            LegId::RightMiddle => LegId::LeftMiddle,
            LegId::RightBack => LegId::LeftBack,
        }
    }
}

impl From<usize> for LegId {
    fn from(i: usize) -> Self {
        match i % 6 {
            0 => LegId::LeftFront,
            1 => LegId::LeftMiddle,
            2 => LegId::LeftBack,
            3 => LegId::RightFront,
            4 => LegId::RightMiddle,
            _ => LegId::RightBack,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_vec3_operations() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        let b = Vec3::new(4.0, 5.0, 6.0);
        
        assert_eq!(a + b, Vec3::new(5.0, 7.0, 9.0));
        assert_eq!(a - b, Vec3::new(-3.0, -3.0, -3.0));
        assert_eq!(a * 2.0, Vec3::new(2.0, 4.0, 6.0));
    }

    #[test]
    fn test_leg_id_properties() {
        assert!(LegId::LeftFront.is_left());
        assert!(LegId::RightFront.is_right());
        assert!(LegId::LeftFront.is_front());
        assert!(LegId::LeftMiddle.is_middle());
        assert!(LegId::LeftBack.is_back());
    }
}
