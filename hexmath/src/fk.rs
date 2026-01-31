//! Forward Kinematics for hexapod legs
//!
//! Computes joint positions given joint angles.

use crate::config::LegGeometry;
use crate::types::{JointAngles, Vec3};

/// Joint positions along a leg (in leg-local frame)
#[derive(Clone, Copy, Debug, Default)]
pub struct LegJoints {
    /// Coxa joint (leg attachment point)
    pub coxa: Vec3,
    /// Femur joint (knee)
    pub femur: Vec3,
    /// Tibia joint (ankle)  
    pub tibia: Vec3,
    /// Foot tip
    pub foot: Vec3,
}

impl LegJoints {
    /// Get all joint positions as an array
    pub fn as_array(&self) -> [Vec3; 4] {
        [self.coxa, self.femur, self.tibia, self.foot]
    }
}

/// Compute forward kinematics for a leg
///
/// Given joint angles, compute the positions of all joints in the leg's local frame.
///
/// # Coordinate Frame
/// - X: forward (away from body)
/// - Y: left
/// - Z: up
pub fn forward_kinematics(geometry: &LegGeometry, angles: JointAngles) -> LegJoints {
    let coxa_rad = angles.coxa.to_radians();
    let femur_rad = angles.femur.to_radians();
    let tibia_rad = angles.tibia.to_radians();
    
    // Coxa joint is at origin
    let coxa = Vec3::ZERO;
    
    // Direction the leg extends (in horizontal plane)
    let forward = Vec3::new(coxa_rad.cos(), coxa_rad.sin(), 0.0);
    
    // Femur joint: end of coxa segment
    let femur = coxa + forward * geometry.coxa_length;
    
    // Femur rotates in the vertical plane containing the leg
    // femur_rad is angle from horizontal (positive = up)
    let femur_pitch = femur_rad;
    let femur_dir = Vec3::new(
        forward.x * femur_pitch.cos(),
        forward.y * femur_pitch.cos(),
        femur_pitch.sin(),
    );
    
    // Tibia joint: end of femur segment
    let tibia = femur + femur_dir * geometry.femur_length;
    
    // Tibia angle is relative to femur
    // In our convention, tibia_rad is the knee angle (180 = straight)
    let _total_pitch = femur_rad - (std::f32::consts::PI - tibia_rad.to_radians());
    let _tibia_pitch = femur_pitch - (std::f32::consts::PI - tibia_rad.to_radians());
    
    // Actually, let's use a simpler approach: tibia extends from femur end
    // The knee angle determines how much the tibia bends relative to femur
    let knee_bend = std::f32::consts::PI - tibia_rad.to_radians();
    let tibia_pitch = femur_pitch - knee_bend;
    let tibia_dir = Vec3::new(
        forward.x * tibia_pitch.cos(),
        forward.y * tibia_pitch.cos(),
        tibia_pitch.sin(),
    );
    
    // Foot: end of tibia segment
    let foot = tibia + tibia_dir * geometry.tibia_length;
    
    LegJoints {
        coxa,
        femur,
        tibia,
        foot,
    }
}

/// Compute FK with mount position offset
///
/// Returns joint positions in body frame, accounting for where the leg
/// is mounted on the body.
pub fn forward_kinematics_body_frame(
    geometry: &LegGeometry,
    angles: JointAngles,
    mount_position: Vec3,
    mount_angle: f32,
    _is_left: bool,
) -> LegJoints {
    let local_joints = forward_kinematics(geometry, angles);
    
    // Transform from local to body frame
    let transform_point = |local: Vec3| -> Vec3 {
        // Rotate by mount angle, then translate
        let rotated = local.rotate_z(mount_angle);
        rotated + mount_position
    };
    
    LegJoints {
        coxa: mount_position,
        femur: transform_point(local_joints.femur),
        tibia: transform_point(local_joints.tibia),
        foot: transform_point(local_joints.foot),
    }
}

/// Compute joint positions for visualization in Bevy
///
/// Bevy uses Y-up coordinate system, so we need to transform.
/// This function returns positions ready for Bevy rendering.
#[cfg(feature = "bevy")]
pub fn fk_for_bevy(
    geometry: &LegGeometry,
    angles: JointAngles,
    mount_position: Vec3,
    mount_angle: f32,
    is_left: bool,
    scale: f32,
) -> [bevy::prelude::Vec3; 4] {
    // Base yaw: left legs point in -X direction (PI), right legs point in +X direction (0)
    let base_yaw = if is_left { std::f32::consts::PI } else { 0.0 };
    let mount_yaw = mount_angle.to_radians();
    let coxa_yaw = base_yaw + mount_yaw + angles.coxa.to_radians();
    
    let femur_pitch = angles.femur.to_radians();
    let tibia_pitch = -angles.tibia.to_radians();
    
    // Scale and transform mount position to Bevy coordinates (Y-up)
    let anchor = bevy::prelude::Vec3::new(
        mount_position.x * scale,
        mount_position.z * scale,  // Z becomes Y
        mount_position.y * scale,  // Y becomes Z
    );
    
    let coxa_len = geometry.coxa_length * scale;
    let femur_len = geometry.femur_length * scale;
    let tibia_len = geometry.tibia_length * scale;
    
    let forward = bevy::prelude::Vec3::new(coxa_yaw.cos(), 0.0, coxa_yaw.sin());
    let up = bevy::prelude::Vec3::Y;
    
    let coxa_end = anchor + forward * coxa_len;
    let femur_dir = forward * femur_pitch.cos() + up * femur_pitch.sin();
    let femur_end = coxa_end + femur_dir * femur_len;
    
    let tibia_total_pitch = femur_pitch + tibia_pitch;
    let tibia_dir = forward * tibia_total_pitch.cos() + up * tibia_total_pitch.sin();
    let tibia_end = femur_end + tibia_dir * tibia_len;
    
    [anchor, coxa_end, femur_end, tibia_end]
}

/// Non-bevy version that returns our Vec3 type
pub fn fk_for_rendering(
    geometry: &LegGeometry,
    angles: JointAngles,
    mount_position: Vec3,
    mount_angle: f32,
    is_left: bool,
    scale: f32,
) -> [Vec3; 4] {
    // Base yaw: left legs point in -X direction (PI), right legs point in +X direction (0)
    let base_yaw = if is_left { std::f32::consts::PI } else { 0.0 };
    let mount_yaw = mount_angle.to_radians();
    let coxa_yaw = base_yaw + mount_yaw + angles.coxa.to_radians();
    
    let femur_pitch = angles.femur.to_radians();
    let tibia_pitch = -angles.tibia.to_radians();
    
    // Scale and transform mount position (Y-up coordinate system)
    let anchor = Vec3::new(
        mount_position.x * scale,
        mount_position.z * scale,  // Z becomes Y
        mount_position.y * scale,  // Y becomes Z
    );
    
    let coxa_len = geometry.coxa_length * scale;
    let femur_len = geometry.femur_length * scale;
    let tibia_len = geometry.tibia_length * scale;
    
    let forward = Vec3::new(coxa_yaw.cos(), 0.0, coxa_yaw.sin());
    let _up = Vec3::new(0.0, 1.0, 0.0);
    
    let coxa_end = anchor + forward * coxa_len;
    let femur_dir = Vec3::new(
        forward.x * femur_pitch.cos(),
        femur_pitch.sin(),
        forward.z * femur_pitch.cos(),
    );
    let femur_end = coxa_end + femur_dir * femur_len;
    
    let tibia_total_pitch = femur_pitch + tibia_pitch;
    let tibia_dir = Vec3::new(
        forward.x * tibia_total_pitch.cos(),
        tibia_total_pitch.sin(),
        forward.z * tibia_total_pitch.cos(),
    );
    let tibia_end = femur_end + tibia_dir * tibia_len;
    
    [anchor, coxa_end, femur_end, tibia_end]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_fk_straight_leg() {
        let geometry = LegGeometry::default();
        // Angles for a straight-out leg
        let angles = JointAngles::new(0.0, 0.0, 180.0);
        
        let joints = forward_kinematics(&geometry, angles);
        
        // Foot should be roughly at coxa + femur + tibia length in X direction
        let expected_x = geometry.coxa_length + geometry.femur_length + geometry.tibia_length;
        assert!((joints.foot.x - expected_x).abs() < 1.0);
        assert!(joints.foot.y.abs() < 1.0);
    }
}
