//! Gait patterns and walking algorithms
//!
//! Provides various gait patterns for hexapod locomotion.

use crate::config::GaitConfig;
use crate::types::{LegId, Vec3};
use std::f32::consts::PI;

/// Gait pattern type
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum GaitType {
    /// Tripod gait: 3 legs move at a time (fastest)
    #[default]
    Tripod,
    /// Wave gait: 1 leg moves at a time (most stable)
    Wave,
    /// Ripple gait: 2 legs move at a time (balanced)
    Ripple,
}

/// State of a gait cycle
#[derive(Clone, Copy, Debug, Default)]
pub struct GaitState {
    /// Current phase (0.0 to 1.0)
    pub phase: f32,
    /// Current gait type
    pub gait_type: GaitType,
    /// Whether we're actively walking
    pub active: bool,
}

impl GaitState {
    pub fn new(gait_type: GaitType) -> Self {
        Self {
            phase: 0.0,
            gait_type,
            active: false,
        }
    }

    /// Advance the gait phase
    pub fn advance(&mut self, dt: f32, speed: f32) {
        if self.active {
            self.phase = (self.phase + dt * speed) % 1.0;
        }
    }

    /// Start walking
    pub fn start(&mut self) {
        self.active = true;
    }

    /// Stop walking (phase will remain where it is)
    pub fn stop(&mut self) {
        self.active = false;
    }

    /// Reset to initial state
    pub fn reset(&mut self) {
        self.phase = 0.0;
        self.active = false;
    }
}

/// Get the phase offset for a specific leg in a gait pattern
pub fn leg_phase_offset(leg: LegId, gait_type: GaitType) -> f32 {
    match gait_type {
        GaitType::Tripod => {
            // Tripod A (LF, RM, LB) at phase 0
            // Tripod B (RF, LM, RB) at phase 0.5
            match leg {
                LegId::LeftFront | LegId::RightMiddle | LegId::LeftBack => 0.0,
                LegId::RightFront | LegId::LeftMiddle | LegId::RightBack => 0.5,
            }
        }
        GaitType::Wave => {
            // Each leg moves in sequence: LF, LM, LB, RF, RM, RB
            match leg {
                LegId::LeftFront => 0.0,
                LegId::LeftMiddle => 1.0 / 6.0,
                LegId::LeftBack => 2.0 / 6.0,
                LegId::RightFront => 3.0 / 6.0,
                LegId::RightMiddle => 4.0 / 6.0,
                LegId::RightBack => 5.0 / 6.0,
            }
        }
        GaitType::Ripple => {
            // Two legs move at a time in a ripple pattern
            match leg {
                LegId::LeftFront | LegId::RightMiddle => 0.0,
                LegId::RightFront | LegId::LeftBack => 1.0 / 3.0,
                LegId::LeftMiddle | LegId::RightBack => 2.0 / 3.0,
            }
        }
    }
}

/// Get the duty cycle (fraction of time leg is on ground) for a gait
pub fn duty_cycle(gait_type: GaitType) -> f32 {
    match gait_type {
        GaitType::Tripod => 0.5,   // 50% on ground
        GaitType::Wave => 5.0 / 6.0,  // ~83% on ground
        GaitType::Ripple => 2.0 / 3.0, // ~67% on ground
    }
}

/// Leg motion state during gait
#[derive(Clone, Copy, Debug)]
pub struct LegMotion {
    /// Whether the leg is in swing phase (lifted)
    pub in_swing: bool,
    /// Progress through current phase (0.0 to 1.0)
    pub phase_progress: f32,
    /// Stride position (-1 to 1, where 0 is neutral)
    pub stride_position: f32,
    /// Lift height multiplier (0.0 on ground, 1.0 at max height)
    pub lift_height: f32,
}

/// Compute leg motion for given gait state
pub fn compute_leg_motion(leg: LegId, gait_state: &GaitState) -> LegMotion {
    let offset = leg_phase_offset(leg, gait_state.gait_type);
    let duty = duty_cycle(gait_state.gait_type);
    let swing_duration = 1.0 - duty;
    
    // Calculate leg's current phase (0 to 1)
    let leg_phase = (gait_state.phase + offset) % 1.0;
    
    // Determine if in swing or stance
    let in_swing = leg_phase < swing_duration;
    
    if in_swing {
        // Swing phase: leg is moving forward through the air
        let swing_progress = leg_phase / swing_duration;
        
        // Stride goes from back (-1) to front (1) during swing
        let stride_position = -1.0 + 2.0 * swing_progress;
        
        // Lift follows a sine curve (smooth up and down)
        let lift_height = (swing_progress * PI).sin();
        
        LegMotion {
            in_swing: true,
            phase_progress: swing_progress,
            stride_position,
            lift_height,
        }
    } else {
        // Stance phase: leg is on ground, moving backward relative to body
        let stance_progress = (leg_phase - swing_duration) / duty;
        
        // Stride goes from front (1) to back (-1) during stance
        let stride_position = 1.0 - 2.0 * stance_progress;
        
        LegMotion {
            in_swing: false,
            phase_progress: stance_progress,
            stride_position,
            lift_height: 0.0,
        }
    }
}

/// Compute foot target position for a walking leg
///
/// # Arguments
/// - `leg_id`: Which leg
/// - `default_pos`: Neutral standing position
/// - `gait_state`: Current gait cycle state
/// - `config`: Gait configuration
/// - `velocity`: Movement direction and speed (body frame, x=forward, y=strafe)
/// - `turn_rate`: Turning rate (positive = turn right)
pub fn compute_foot_target(
    leg_id: LegId,
    default_pos: Vec3,
    gait_state: &GaitState,
    config: &GaitConfig,
    velocity: Vec3,
    turn_rate: f32,
) -> Vec3 {
    let motion = compute_leg_motion(leg_id, gait_state);
    
    // Calculate stride direction based on velocity and turn
    // Turn contribution: left legs move backward when turning right, right legs move forward
    let turn_contribution = if leg_id.is_left() { turn_rate } else { -turn_rate };
    
    // In body frame: Y is forward (along body length), X is sideways
    // velocity.x = forward input, velocity.y = strafe input
    let stride_y = (velocity.x + turn_contribution * 0.5) * motion.stride_position * config.step_length;
    let stride_x = velocity.y * motion.stride_position * config.step_length;
    
    // Height offset during swing
    let height_offset = motion.lift_height * config.step_height;
    
    Vec3::new(
        default_pos.x + stride_x,
        default_pos.y + stride_y,
        default_pos.z + height_offset,
    )
}

/// Controller for managing walking gait
#[derive(Clone, Debug)]
pub struct GaitController {
    /// Current gait state
    pub state: GaitState,
    /// Gait configuration
    pub config: GaitConfig,
    /// Current movement command (normalized, body frame)
    pub velocity: Vec3,
    /// Current turn rate (positive = right)
    pub turn_rate: f32,
    /// Body movement speed in mm/s at full input (used to sync gait with movement)
    pub body_speed_mm_per_sec: f32,
}

impl Default for GaitController {
    fn default() -> Self {
        Self {
            state: GaitState::default(),
            config: GaitConfig::default(),
            velocity: Vec3::ZERO,
            turn_rate: 0.0,
            body_speed_mm_per_sec: 500.0, // 0.5 m/s default
        }
    }
}

impl GaitController {
    pub fn new(gait_type: GaitType, config: GaitConfig) -> Self {
        Self {
            state: GaitState::new(gait_type),
            config,
            velocity: Vec3::ZERO,
            turn_rate: 0.0,
            body_speed_mm_per_sec: 500.0,
        }
    }

    /// Set body movement speed for gait synchronization
    pub fn set_body_speed(&mut self, speed_mm_per_sec: f32) {
        self.body_speed_mm_per_sec = speed_mm_per_sec;
    }

    /// Set movement command
    pub fn set_velocity(&mut self, velocity: Vec3) {
        self.velocity = velocity;
        
        // Auto-start/stop walking based on input
        if velocity.length() > 0.01 || self.turn_rate.abs() > 0.01 {
            self.state.start();
        } else if velocity.length() < 0.001 && self.turn_rate.abs() < 0.001 {
            self.state.stop();
        }
    }

    /// Set turn rate
    pub fn set_turn(&mut self, rate: f32) {
        self.turn_rate = rate;
        
        // Auto-start/stop
        if self.velocity.length() > 0.01 || rate.abs() > 0.01 {
            self.state.start();
        } else if self.velocity.length() < 0.001 && rate.abs() < 0.001 {
            self.state.stop();
        }
    }

    /// Update gait state
    pub fn update(&mut self, dt: f32) {
        // Calculate input magnitude from velocity
        let input_magnitude = (self.velocity.x.powi(2) + self.velocity.y.powi(2)).sqrt()
            .max(self.turn_rate.abs())
            .min(1.0);
        
        // Only update if there's movement
        if input_magnitude > 0.01 {
            // Simple approach: cycle speed is directly proportional to body speed
            // At body_speed mm/s, we want to complete cycles such that feet don't slip
            // 
            // Per full cycle: foot is in stance for (duty) fraction of time
            // During stance, foot travels step_length * 2 (from +1 to -1 stride)
            // Body must travel same distance during that stance time
            //
            // If cycle_time = T, stance_time = duty * T
            // Body travels: body_speed * duty * T = step_length * 2
            // So: T = (step_length * 2) / (body_speed * duty)
            // cycle_speed = 1/T = (body_speed * duty) / (step_length * 2)
            //
            // But velocity also scales the stride, so effective foot travel = step_length * 2 * |velocity|
            // And actual body speed = base_speed * |velocity|
            // These cancel out, so cycle_speed formula stays the same but we use base_speed
            
            let duty = duty_cycle(self.state.gait_type);
            let foot_travel_per_cycle = self.config.step_length * 2.0;
            
            // body_speed_mm_per_sec is the BASE speed (at full input)
            // cycle_speed gives cycles per second at full input
            let base_cycle_speed = (self.body_speed_mm_per_sec * duty) / foot_travel_per_cycle;
            
            // Scale by input magnitude for actual cycle speed
            let cycle_speed = base_cycle_speed * input_magnitude;
            
            self.state.advance(dt, cycle_speed);
        }
    }

    /// Get foot target for a leg
    pub fn get_foot_target(&self, leg_id: LegId, default_pos: Vec3) -> Vec3 {
        compute_foot_target(
            leg_id,
            default_pos,
            &self.state,
            &self.config,
            self.velocity,
            self.turn_rate,
        )
    }

    /// Get leg motion state
    pub fn get_leg_motion(&self, leg_id: LegId) -> LegMotion {
        compute_leg_motion(leg_id, &self.state)
    }

    /// Check if a leg is in stance (on ground)
    pub fn is_leg_in_stance(&self, leg_id: LegId) -> bool {
        !self.get_leg_motion(leg_id).in_swing
    }

    /// Change gait type
    pub fn set_gait_type(&mut self, gait_type: GaitType) {
        self.state.gait_type = gait_type;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_tripod_phases() {
        // Tripod A legs should have 0 offset, Tripod B should have 0.5
        assert_eq!(leg_phase_offset(LegId::LeftFront, GaitType::Tripod), 0.0);
        assert_eq!(leg_phase_offset(LegId::RightMiddle, GaitType::Tripod), 0.0);
        assert_eq!(leg_phase_offset(LegId::LeftBack, GaitType::Tripod), 0.0);
        assert_eq!(leg_phase_offset(LegId::RightFront, GaitType::Tripod), 0.5);
        assert_eq!(leg_phase_offset(LegId::LeftMiddle, GaitType::Tripod), 0.5);
        assert_eq!(leg_phase_offset(LegId::RightBack, GaitType::Tripod), 0.5);
    }

    #[test]
    fn test_leg_motion_cycle() {
        let state = GaitState {
            phase: 0.0,
            gait_type: GaitType::Tripod,
            active: true,
        };
        
        // At phase 0, tripod A legs should be starting swing
        let motion_lf = compute_leg_motion(LegId::LeftFront, &state);
        assert!(motion_lf.in_swing);
        
        // Tripod B legs should be in stance at phase 0
        let motion_rf = compute_leg_motion(LegId::RightFront, &state);
        assert!(!motion_rf.in_swing);
    }
}
