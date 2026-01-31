//! Main Hexapod robot representation
//!
//! Provides a high-level interface for controlling a hexapod robot.

use crate::config::{GaitConfig, HexapodConfig};
use crate::gait::{GaitController, GaitType};
use crate::leg::{create_legs, Leg, LegArray};
use crate::types::{JointAngles, LegId, Pose, Vec3};

/// Complete hexapod robot state and control
#[derive(Clone, Debug)]
pub struct Hexapod {
    /// Robot configuration
    pub config: HexapodConfig,
    /// All six legs
    pub legs: LegArray,
    /// Body pose (position and rotation)
    pub body_pose: Pose,
    /// Gait controller
    pub gait: GaitController,
}

impl Default for Hexapod {
    fn default() -> Self {
        Self::new(HexapodConfig::default())
    }
}

impl Hexapod {
    /// Create a new hexapod with given configuration
    pub fn new(config: HexapodConfig) -> Self {
        let legs = create_legs(config.leg_geometry, config.leg_mounts);
        
        Self {
            config,
            legs,
            body_pose: Pose::IDENTITY,
            gait: GaitController::default(),
        }
    }

    /// Create with custom gait configuration
    pub fn with_gait(mut self, gait_config: GaitConfig) -> Self {
        self.gait.config = gait_config;
        self
    }

    /// Create with specific gait type
    pub fn with_gait_type(mut self, gait_type: GaitType) -> Self {
        self.gait.set_gait_type(gait_type);
        self
    }

    // =========================================================================
    // Leg Access
    // =========================================================================

    /// Get a reference to a specific leg
    pub fn leg(&self, id: LegId) -> &Leg {
        &self.legs[id.index()]
    }

    /// Get a mutable reference to a specific leg
    pub fn leg_mut(&mut self, id: LegId) -> &mut Leg {
        &mut self.legs[id.index()]
    }

    /// Iterate over all legs
    pub fn legs_iter(&self) -> impl Iterator<Item = &Leg> {
        self.legs.iter()
    }

    /// Iterate over all legs mutably
    pub fn legs_iter_mut(&mut self) -> impl Iterator<Item = &mut Leg> {
        self.legs.iter_mut()
    }

    // =========================================================================
    // Movement Control
    // =========================================================================

    /// Set walking velocity (body frame, normalized)
    ///
    /// - x: forward/backward (-1 to 1)
    /// - y: left/right strafe (-1 to 1)
    pub fn set_velocity(&mut self, forward: f32, strafe: f32) {
        self.gait.set_velocity(Vec3::new(forward, strafe, 0.0));
    }

    /// Set turn rate (-1 to 1, positive = turn right)
    pub fn set_turn(&mut self, turn: f32) {
        self.gait.set_turn(turn);
    }

    /// Stop all movement
    pub fn stop(&mut self) {
        self.gait.set_velocity(Vec3::ZERO);
        self.gait.set_turn(0.0);
    }

    /// Check if currently walking
    pub fn is_walking(&self) -> bool {
        self.gait.state.active
    }

    // =========================================================================
    // Body Control
    // =========================================================================

    /// Set body position offset
    pub fn set_body_position(&mut self, position: Vec3) {
        self.body_pose.position = position;
    }

    /// Set body rotation (roll, pitch, yaw in degrees)
    pub fn set_body_rotation(&mut self, roll: f32, pitch: f32, yaw: f32) {
        self.body_pose.rotation = Vec3::new(roll, pitch, yaw);
    }

    /// Get current body pose
    pub fn body_pose(&self) -> &Pose {
        &self.body_pose
    }

    // =========================================================================
    // Update Loop
    // =========================================================================

    /// Update the hexapod state
    ///
    /// Call this every frame with the time delta.
    pub fn update(&mut self, dt: f32) {
        // Update gait controller
        self.gait.update(dt);
        
        // Update leg targets based on gait
        for leg in &mut self.legs {
            let default_pos = leg.default_foot_position(self.config.standing_height);
            let target = self.gait.get_foot_target(leg.id, default_pos);
            
            // Apply body pose transformation
            let transformed_target = self.body_pose.inverse_transform_point(target);
            leg.set_foot_target(transformed_target);
            
            // Update leg state
            leg.state.in_swing = !self.gait.is_leg_in_stance(leg.id);
        }
        
        // Snap angles to target (no smoothing - legs should track targets exactly)
        for leg in &mut self.legs {
            leg.snap_to_target();
        }
    }

    /// Update without gait (manual control mode)
    pub fn update_manual(&mut self, lerp_factor: f32) {
        for leg in &mut self.legs {
            leg.update(lerp_factor);
        }
    }

    // =========================================================================
    // Direct Leg Control
    // =========================================================================

    /// Set foot target for a specific leg
    pub fn set_foot_position(&mut self, leg_id: LegId, position: Vec3) {
        self.leg_mut(leg_id).set_foot_target(position);
    }

    /// Set joint angles for a specific leg
    pub fn set_leg_angles(&mut self, leg_id: LegId, angles: JointAngles) {
        self.leg_mut(leg_id).set_angles(angles);
    }

    /// Get all joint angles for servo output
    pub fn get_all_angles(&self) -> [JointAngles; 6] {
        [
            self.legs[0].state.angles,
            self.legs[1].state.angles,
            self.legs[2].state.angles,
            self.legs[3].state.angles,
            self.legs[4].state.angles,
            self.legs[5].state.angles,
        ]
    }

    /// Set all legs to standing position
    pub fn stand(&mut self) {
        for leg in &mut self.legs {
            let pos = leg.default_foot_position(self.config.standing_height);
            leg.set_foot_target(pos);
            leg.snap_to_target();
        }
    }

    // =========================================================================
    // Gait Control
    // =========================================================================

    /// Set gait type
    pub fn set_gait(&mut self, gait_type: GaitType) {
        self.gait.set_gait_type(gait_type);
    }

    /// Set gait speed multiplier
    pub fn set_gait_speed(&mut self, speed: f32) {
        self.gait.config.speed = speed;
    }

    /// Set step parameters
    pub fn set_step_params(&mut self, length: f32, height: f32) {
        self.gait.config.step_length = length;
        self.gait.config.step_height = height;
    }
}

/// Builder for creating hexapods with custom configuration
pub struct HexapodBuilder {
    config: HexapodConfig,
    gait_config: GaitConfig,
    gait_type: GaitType,
}

impl Default for HexapodBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl HexapodBuilder {
    pub fn new() -> Self {
        Self {
            config: HexapodConfig::default(),
            gait_config: GaitConfig::default(),
            gait_type: GaitType::Tripod,
        }
    }

    pub fn config(mut self, config: HexapodConfig) -> Self {
        self.config = config;
        self
    }

    pub fn gait_config(mut self, config: GaitConfig) -> Self {
        self.gait_config = config;
        self
    }

    pub fn gait_type(mut self, gait_type: GaitType) -> Self {
        self.gait_type = gait_type;
        self
    }

    pub fn standing_height(mut self, height: f32) -> Self {
        self.config.standing_height = height;
        self
    }

    pub fn step_length(mut self, length: f32) -> Self {
        self.gait_config.step_length = length;
        self
    }

    pub fn step_height(mut self, height: f32) -> Self {
        self.gait_config.step_height = height;
        self
    }

    pub fn speed(mut self, speed: f32) -> Self {
        self.gait_config.speed = speed;
        self
    }

    pub fn build(self) -> Hexapod {
        Hexapod::new(self.config)
            .with_gait(self.gait_config)
            .with_gait_type(self.gait_type)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_hexapod_creation() {
        let hexapod = Hexapod::default();
        assert_eq!(hexapod.legs.len(), 6);
    }

    #[test]
    fn test_builder() {
        let hexapod = HexapodBuilder::new()
            .standing_height(80.0)
            .step_length(50.0)
            .gait_type(GaitType::Wave)
            .build();
        
        assert_eq!(hexapod.config.standing_height, 80.0);
        assert_eq!(hexapod.gait.config.step_length, 50.0);
        assert_eq!(hexapod.gait.state.gait_type, GaitType::Wave);
    }

    #[test]
    fn test_movement() {
        let mut hexapod = Hexapod::default();
        hexapod.stand();
        
        hexapod.set_velocity(1.0, 0.0);
        assert!(hexapod.is_walking());
        
        hexapod.stop();
        assert!(!hexapod.is_walking());
    }
}