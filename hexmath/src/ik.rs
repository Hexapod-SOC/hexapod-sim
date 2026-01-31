//! Inverse Kinematics solver for hexapod legs
//!
//! Computes joint angles required to place the foot at a target position.

use crate::config::LegGeometry;
use crate::types::{JointAngles, LegId, Vec3};

/// Clamp a value to a range
#[inline]
fn clamp(v: f32, lo: f32, hi: f32) -> f32 {
    v.max(lo).min(hi)
}

/// IK solver configuration
#[derive(Clone, Copy, Debug)]
pub struct IKConfig {
    /// Leg geometry parameters
    pub geometry: LegGeometry,
    /// Mount angle of the leg (degrees)
    pub mount_angle: f32,
    /// Whether this is a left-side leg
    pub is_left: bool,
}

impl IKConfig {
    pub fn new(geometry: LegGeometry, mount_angle: f32, is_left: bool) -> Self {
        Self {
            geometry,
            mount_angle,
            is_left,
        }
    }
}

/// Solve inverse kinematics for a leg
///
/// Takes a foot position in the leg's local coordinate frame and returns
/// the joint angles needed to reach that position.
///
/// # Coordinate Frame
/// - X: forward (away from body center)
/// - Y: left (perpendicular to X in horizontal plane)
/// - Z: up (vertical)
///
/// # Arguments
/// - `geometry`: Leg segment lengths and servo offsets
/// - `foot`: Target foot position in leg-local frame (mm)
///
/// # Returns
/// Joint angles in degrees
pub fn solve_ik(geometry: &LegGeometry, foot: Vec3) -> JointAngles {
    // Coxa angle: rotation in horizontal plane (XY plane)
    let coxa_angle = foot.y.atan2(foot.x).to_degrees();
    
    // Horizontal distance from coxa joint to foot
    let horizontal = foot.length_xy() - geometry.coxa_length;
    
    // Vertical distance (negative Z is down)
    let vertical = foot.z;
    
    // Distance from femur joint to foot
    let dist = (horizontal * horizontal + vertical * vertical).sqrt();
    
    let l1 = geometry.femur_length;
    let l2 = geometry.tibia_length;
    
    // Law of cosines for knee angle
    let cos_knee = clamp(
        (l1 * l1 + l2 * l2 - dist * dist) / (2.0 * l1 * l2),
        -1.0,
        1.0,
    );
    let knee = (std::f32::consts::PI - cos_knee.acos()).to_degrees();
    
    // Law of cosines for shoulder angle
    let cos_shoulder = clamp(
        (l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist.max(1e-6)),
        -1.0,
        1.0,
    );
    let shoulder = (vertical.atan2(horizontal) + cos_shoulder.acos()).to_degrees();
    
    JointAngles {
        coxa: coxa_angle + geometry.coxa_offset,
        femur: shoulder + geometry.femur_offset,
        tibia: knee + geometry.tibia_offset,
    }
}

/// Solve IK with leg-specific adjustments
///
/// Handles mount angle rotation automatically.
/// The leg-local frame has X pointing outward from the body (perpendicular).
pub fn solve_ik_for_leg(config: &IKConfig, foot_body_frame: Vec3) -> JointAngles {
    // For left legs, we need to flip the X coordinate since they extend toward -X
    // while the IK solver expects X pointing outward
    let foot_adjusted = if config.is_left {
        Vec3::new(-foot_body_frame.x, foot_body_frame.y, foot_body_frame.z)
    } else {
        foot_body_frame
    };
    
    // Transform foot position from body frame to leg-local frame
    // Rotate by negative mount angle to get into servo space
    let foot_local = foot_adjusted.rotate_z(-config.mount_angle);
    
    // Solve IK in local frame
    solve_ik(&config.geometry, foot_local)
}

/// Solve IK for a specific leg with full configuration
///
/// This is the main entry point for IK solving in the hexapod context.
pub fn solve_leg_ik(
    leg_id: LegId,
    geometry: &LegGeometry,
    mount_angle: f32,
    foot_position: Vec3,
) -> JointAngles {
    let config = IKConfig::new(*geometry, mount_angle, leg_id.is_left());
    solve_ik_for_leg(&config, foot_position)
}

/// Check if a foot position is reachable
pub fn is_reachable(geometry: &LegGeometry, foot: Vec3) -> bool {
    let horizontal = foot.length_xy() - geometry.coxa_length;
    let vertical = foot.z;
    let dist = (horizontal * horizontal + vertical * vertical).sqrt();
    
    let max_reach = geometry.femur_length + geometry.tibia_length;
    let min_reach = (geometry.femur_length - geometry.tibia_length).abs();
    
    dist >= min_reach && dist <= max_reach
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_basic_ik() {
        let geometry = LegGeometry::default();
        
        // Test a position directly in front of the leg
        let foot = Vec3::new(geometry.working_reach(), 0.0, -50.0);
        let angles = solve_ik(&geometry, foot);
        
        // Coxa should be roughly 0 for straight-ahead position
        assert!(angles.coxa.abs() < 10.0);
        // Femur and tibia should have positive angles
        assert!(angles.femur > 0.0);
        assert!(angles.tibia > 0.0);
    }

    #[test]
    fn test_reachability() {
        let geometry = LegGeometry::default();
        
        // Position too far should not be reachable
        let far = Vec3::new(geometry.max_reach() + 50.0, 0.0, 0.0);
        assert!(!is_reachable(&geometry, far));
        
        // Working reach should be reachable
        let ok = Vec3::new(geometry.working_reach(), 0.0, -50.0);
        assert!(is_reachable(&geometry, ok));
    }
}
