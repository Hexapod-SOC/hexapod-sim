//! Leg representation and state management
//!
//! Defines the Leg struct that combines geometry, mounting, and current state.

use crate::config::{LegGeometry, LegMount};
use crate::fk;
use crate::ik;
use crate::types::{JointAngles, LegId, Vec3};

/// State of a single leg
#[derive(Clone, Copy, Debug)]
pub struct LegState {
    /// Current joint angles (degrees)
    pub angles: JointAngles,
    /// Target joint angles (degrees)
    pub target_angles: JointAngles,
    /// Current foot position target (body frame, mm)
    pub foot_target: Vec3,
    /// Whether the leg is in swing phase (true) or stance phase (false)
    pub in_swing: bool,
}

impl Default for LegState {
    fn default() -> Self {
        Self {
            angles: JointAngles::ZERO,
            target_angles: JointAngles::ZERO,
            foot_target: Vec3::ZERO,
            in_swing: false,
        }
    }
}

/// A complete leg with geometry, mounting, and state
#[derive(Clone, Debug)]
pub struct Leg {
    /// Leg identifier
    pub id: LegId,
    /// Leg segment geometry
    pub geometry: LegGeometry,
    /// Mounting configuration
    pub mount: LegMount,
    /// Current state
    pub state: LegState,
}

impl Leg {
    /// Create a new leg with given configuration
    pub fn new(id: LegId, geometry: LegGeometry, mount: LegMount) -> Self {
        Self {
            id,
            geometry,
            mount,
            state: LegState::default(),
        }
    }

    /// Set foot target position and compute IK
    pub fn set_foot_target(&mut self, foot_position: Vec3) {
        self.state.foot_target = foot_position;
        
        // Compute foot position relative to leg mount
        let relative_foot = foot_position - self.mount.position;
        
        // Solve IK
        self.state.target_angles = ik::solve_leg_ik(
            self.id,
            &self.geometry,
            self.mount.mount_angle,
            relative_foot,
        );
    }

    /// Set joint angles directly
    pub fn set_angles(&mut self, angles: JointAngles) {
        self.state.target_angles = angles;
    }

    /// Update current angles toward target (with optional smoothing)
    pub fn update(&mut self, lerp_factor: f32) {
        if lerp_factor >= 1.0 {
            self.state.angles = self.state.target_angles;
        } else {
            self.state.angles = self.state.angles.lerp(self.state.target_angles, lerp_factor);
        }
    }

    /// Snap current angles to target immediately
    pub fn snap_to_target(&mut self) {
        self.state.angles = self.state.target_angles;
    }

    /// Get FK joint positions in body frame
    pub fn get_joints_body_frame(&self) -> fk::LegJoints {
        fk::forward_kinematics_body_frame(
            &self.geometry,
            self.state.angles,
            self.mount.position,
            self.mount.mount_angle,
            self.id.is_left(),
        )
    }

    /// Get FK joint positions for Bevy rendering
    #[cfg(feature = "bevy")]
    pub fn get_joints_bevy(&self, scale: f32) -> [bevy::prelude::Vec3; 4] {
        fk::fk_for_bevy(
            &self.geometry,
            self.state.angles,
            self.mount.position,
            self.mount.mount_angle,
            self.id.is_left(),
            scale,
        )
    }

    /// Get FK joint positions for rendering (non-bevy)
    pub fn get_joints_rendering(&self, scale: f32) -> [Vec3; 4] {
        fk::fk_for_rendering(
            &self.geometry,
            self.state.angles,
            self.mount.position,
            self.mount.mount_angle,
            self.id.is_left(),
            scale,
        )
    }

    /// Check if current foot target is reachable
    pub fn is_target_reachable(&self) -> bool {
        let relative_foot = self.state.foot_target - self.mount.position;
        ik::is_reachable(&self.geometry, relative_foot)
    }

    /// Get default standing foot position
    pub fn default_foot_position(&self, standing_height: f32) -> Vec3 {
        let reach = self.geometry.working_reach();
        
        // Direction the leg extends (accounting for mount angle)
        // Mount angle is relative to perpendicular-to-body direction
        // Left legs extend toward -X, right legs toward +X
        // Positive mount angle rotates the leg forward (toward +Y)
        let base_angle = if self.id.is_left() { 
            std::f32::consts::PI  // 180 degrees (points toward -X)
        } else { 
            0.0  // 0 degrees (points toward +X)
        };
        
        // Apply mount angle (convert to radians)
        let angle = base_angle + self.mount.mount_angle.to_radians();
        
        Vec3::new(
            self.mount.position.x + reach * angle.cos(),
            self.mount.position.y + reach * angle.sin(),
            self.mount.position.z - standing_height,
        )
    }
}

/// Array of all six legs
pub type LegArray = [Leg; 6];

/// Create a standard leg array from configuration
pub fn create_legs(geometry: LegGeometry, mounts: [LegMount; 6]) -> LegArray {
    [
        Leg::new(LegId::LeftFront, geometry, mounts[0]),
        Leg::new(LegId::LeftMiddle, geometry, mounts[1]),
        Leg::new(LegId::LeftBack, geometry, mounts[2]),
        Leg::new(LegId::RightFront, geometry, mounts[3]),
        Leg::new(LegId::RightMiddle, geometry, mounts[4]),
        Leg::new(LegId::RightBack, geometry, mounts[5]),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::HexapodConfig;

    #[test]
    fn test_leg_creation() {
        let config = HexapodConfig::default();
        let legs = create_legs(config.leg_geometry, config.leg_mounts);
        
        assert_eq!(legs.len(), 6);
        assert!(legs[0].id.is_left());
        assert!(legs[3].id.is_right());
    }
}
