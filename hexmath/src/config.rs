//! Configuration types for hexapod robots
//!
//! Provides configurable parameters for leg geometry, body dimensions, and gait settings.

use crate::types::{LegId, Vec3};

/// Leg segment lengths and servo offsets
#[derive(Clone, Copy, Debug)]
pub struct LegGeometry {
    /// Coxa (hip) segment length in mm
    pub coxa_length: f32,
    /// Femur (thigh) segment length in mm
    pub femur_length: f32,
    /// Tibia (shin) segment length in mm
    pub tibia_length: f32,
    /// Servo offset angle for coxa joint (degrees)
    pub coxa_offset: f32,
    /// Servo offset angle for femur joint (degrees)
    pub femur_offset: f32,
    /// Servo offset angle for tibia joint (degrees)
    pub tibia_offset: f32,
}

impl Default for LegGeometry {
    fn default() -> Self {
        Self {
            coxa_length: 45.0,
            femur_length: 60.0,
            tibia_length: 105.0,
            coxa_offset: 0.0,
            femur_offset: 0.0,
            tibia_offset: 0.0,
        }
    }
}

impl LegGeometry {
    /// Total leg reach when fully extended
    pub fn max_reach(&self) -> f32 {
        self.coxa_length + self.femur_length + self.tibia_length
    }

    /// Comfortable working reach (about 60% of max)
    pub fn working_reach(&self) -> f32 {
        self.coxa_length + self.femur_length * 0.6 + self.tibia_length * 0.4
    }
}

/// Body dimensions and leg attachment points
#[derive(Clone, Copy, Debug)]
pub struct BodyConfig {
    /// Body length along Y axis (mm)
    pub length: f32,
    /// Body width along X axis (mm)
    pub width: f32,
    /// Body height/thickness (mm)
    pub height: f32,
}

impl Default for BodyConfig {
    fn default() -> Self {
        Self {
            length: 140.0,
            width: 100.0,
            height: 16.0,
        }
    }
}

/// Leg mounting configuration
#[derive(Clone, Copy, Debug)]
pub struct LegMount {
    /// Position of leg attachment relative to body center (mm)
    pub position: Vec3,
    /// Angle the coxa servo is mounted at relative to body (degrees)
    /// 0 = pointing straight out, positive = rotated forward
    pub mount_angle: f32,
}

impl Default for LegMount {
    fn default() -> Self {
        Self {
            position: Vec3::ZERO,
            mount_angle: 0.0,
        }
    }
}

/// Complete hexapod configuration
#[derive(Clone, Debug)]
pub struct HexapodConfig {
    /// Body dimensions
    pub body: BodyConfig,
    /// Default leg geometry (can be overridden per-leg)
    pub leg_geometry: LegGeometry,
    /// Leg mounting positions and angles
    pub leg_mounts: [LegMount; 6],
    /// Default standing height (distance from body to ground, mm)
    pub standing_height: f32,
}

impl Default for HexapodConfig {
    fn default() -> Self {
        Self::standard()
    }
}

impl HexapodConfig {
    /// Standard hexapod configuration
    pub fn standard() -> Self {
        let body = BodyConfig::default();
        
        // Corner offsets for front/back legs
        let corner_x = 50.0;
        let corner_y = 70.0;
        // Middle legs are further out on X axis
        let middle_x = 80.0;

        Self {
            body,
            leg_geometry: LegGeometry::default(),
            leg_mounts: [
                // Left Front
                LegMount {
                    position: Vec3::new(-corner_x, corner_y, 10.0),
                    mount_angle: -45.0,
                },
                // Left Middle
                LegMount {
                    position: Vec3::new(-middle_x, 0.0, 10.0),
                    mount_angle: 0.0,
                },
                // Left Back
                LegMount {
                    position: Vec3::new(-corner_x, -corner_y, 10.0),
                    mount_angle: 45.0,
                },
                // Right Front
                LegMount {
                    position: Vec3::new(corner_x, corner_y, 10.0),
                    mount_angle: 45.0,
                },
                // Right Middle
                LegMount {
                    position: Vec3::new(middle_x, 0.0, 10.0),
                    mount_angle: 0.0,
                },
                // Right Back
                LegMount {
                    position: Vec3::new(corner_x, -corner_y, 10.0),
                    mount_angle: -45.0,
                },
            ],
            standing_height: 70.0,
        }
    }

    /// Get leg mount for a specific leg
    pub fn get_mount(&self, leg: LegId) -> &LegMount {
        &self.leg_mounts[leg.index()]
    }

    /// Calculate default foot position for a leg in body frame
    pub fn default_foot_position(&self, leg: LegId) -> Vec3 {
        let mount = self.get_mount(leg);
        let reach = self.leg_geometry.working_reach();
        
        // Foot extends outward from mount point at mount angle
        let angle_rad = mount.mount_angle.to_radians();
        let base_yaw = if leg.is_left() { std::f32::consts::PI } else { 0.0 };
        let total_angle = base_yaw + angle_rad;
        
        Vec3::new(
            mount.position.x + reach * total_angle.cos(),
            mount.position.y + reach * total_angle.sin(),
            mount.position.z - self.standing_height,
        )
    }
}

/// Gait configuration parameters
#[derive(Clone, Copy, Debug)]
pub struct GaitConfig {
    /// Step length (how far each foot moves per step, mm)
    pub step_length: f32,
    /// Step height (how high foot lifts during swing, mm)
    pub step_height: f32,
    /// Gait cycle speed multiplier
    pub speed: f32,
    /// Body sway amplitude (mm)
    pub body_sway: f32,
    /// Body pitch during movement (degrees)
    pub body_pitch: f32,
}

impl Default for GaitConfig {
    fn default() -> Self {
        Self {
            step_length: 60.0,
            step_height: 30.0,
            speed: 1.0,
            body_sway: 0.0,
            body_pitch: 0.0,
        }
    }
}

impl GaitConfig {
    /// Fast walking configuration
    pub fn fast() -> Self {
        Self {
            step_length: 80.0,
            step_height: 40.0,
            speed: 2.0,
            ..Default::default()
        }
    }

    /// Slow, stable walking configuration
    pub fn slow() -> Self {
        Self {
            step_length: 40.0,
            step_height: 20.0,
            speed: 0.5,
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_default_config() {
        let config = HexapodConfig::default();
        assert_eq!(config.leg_mounts.len(), 6);
        assert!(config.leg_geometry.max_reach() > 0.0);
    }
}
