//! Gait system for hexapod locomotion
//! 
//! Supports multiple gait types:
//! - Tripod: Classic 3+3 alternating gait (fastest, most stable when all legs work)
//! - Tetrapod: 2+4 gait for when one leg is disabled (2 legs move, 4 balance)
//! - Wave: Sequential single leg movement (slowest, most stable)

use bevy::prelude::*;
use hexmath::hexapod::LegId;
use std::collections::HashSet;

/// Different gait patterns available
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum GaitType {
    /// Classic tripod gait: 3 legs move while 3 support
    /// Groups: [LF, RM, LB] and [RF, LM, RB]
    #[default]
    Tripod,
    
    /// Tetrapod/Quad gait: 2 legs move while 4 support
    /// Used when a leg is disabled - provides more stability
    /// Groups cycle through pairs while rest balance
    Tetrapod,
    
    /// Wave gait: Single leg moves at a time
    /// Slowest but most stable, good for rough terrain
    Wave,

    /// Ripple gait: legs move in sequence, but with more overlap than wave
    /// 2-3 legs in swing at once, smoother than wave, slower than tripod
    Ripple,
}

impl GaitType {
    pub fn name(&self) -> &'static str {
        match self {
            GaitType::Tripod => "Tripod",
            GaitType::Tetrapod => "Tetrapod",
            GaitType::Wave => "Wave",
            GaitType::Ripple => "Ripple",
        }
    }
    
    /// Get number of phases in the gait cycle
    pub fn phase_count(&self) -> usize {
        match self {
            GaitType::Tripod => 2,
            GaitType::Tetrapod => 3,
            GaitType::Wave => 6,
            GaitType::Ripple => 6,
        }
    }
    
    /// Cycle to next gait type
    pub fn next(&self) -> GaitType {
        match self {
            GaitType::Tripod => GaitType::Tetrapod,
            GaitType::Tetrapod => GaitType::Wave,
            GaitType::Wave => GaitType::Ripple,
            GaitType::Ripple => GaitType::Tripod,
        }
    }
}

/// Configuration for gait parameters
#[derive(Resource, Clone, Debug)]
pub struct GaitConfig {
    /// Current gait type
    pub gait_type: GaitType,
    
    /// Step length in mm (how far each step travels)
    pub step_length: f32,
    
    /// Step height in mm (how high legs lift during swing)
    pub step_height: f32,
    
    /// Gait cycle speed multiplier
    pub speed: f32,
    
    /// Base body height relative to ground (negative = below leg mounts)
    pub base_height: f32,
    
    /// Set of disabled legs (won't be animated)
    pub disabled_legs: HashSet<LegId>,
    
    /// Duty factor: portion of cycle leg is on ground (0.5 = 50% stance, 50% swing)
    pub duty_factor: f32,

    /// Multiplier for how much stance legs push the body
    pub body_push_gain: f32,
}

impl Default for GaitConfig {
    fn default() -> Self {
        Self {
            gait_type: GaitType::Tripod,
            step_length: 70.0, // Increased stride length
            step_height: 50.0,
            speed: 1.5,
            base_height: -70.0,
            disabled_legs: HashSet::new(),
            duty_factor: 0.5,
            body_push_gain: 2.5,
        }
    }
}

impl GaitConfig {
    /// Check if a leg is enabled
    pub fn is_leg_enabled(&self, leg: LegId) -> bool {
        !self.disabled_legs.contains(&leg)
    }
    
    /// Toggle a leg's enabled state
    pub fn toggle_leg(&mut self, leg: LegId) {
        if self.disabled_legs.contains(&leg) {
            self.disabled_legs.remove(&leg);
        } else {
            self.disabled_legs.insert(leg);
        }
        
        // Auto-switch to tetrapod if a leg is disabled
        if !self.disabled_legs.is_empty() && self.gait_type == GaitType::Tripod {
            self.gait_type = GaitType::Tetrapod;
        }
    }
    
    /// Disable a specific leg
    pub fn disable_leg(&mut self, leg: LegId) {
        self.disabled_legs.insert(leg);
        // Auto-switch to appropriate gait
        if self.gait_type == GaitType::Tripod {
            self.gait_type = GaitType::Tetrapod;
        }
    }
    
    /// Enable a specific leg
    pub fn enable_leg(&mut self, leg: LegId) {
        self.disabled_legs.remove(&leg);
    }
    
    /// Get count of enabled legs
    pub fn enabled_leg_count(&self) -> usize {
        6 - self.disabled_legs.len()
    }
}

/// Represents a leg's state in the gait cycle
#[derive(Clone, Copy, Debug)]
pub struct LegGaitState {
    /// Phase offset for this leg (0.0 to 1.0)
    pub phase_offset: f32,
    /// Whether leg is currently in swing phase
    pub is_swing: bool,
    /// Current swing progress (0.0 to 1.0, only valid if is_swing)
    pub swing_progress: f32,
}

/// Get the phase offset for each leg based on gait type
pub fn get_leg_phase_offsets(gait_type: GaitType, disabled_legs: &HashSet<LegId>) -> [(LegId, f32); 6] {
    match gait_type {
        GaitType::Tripod => {
            // Classic tripod: two groups alternating
            // Group A (phase 0.0): LF, RM, LB
            // Group B (phase 0.5): RF, LM, RB
            [
                (LegId::LeftFront, 0.0),
                (LegId::LeftMiddle, 0.5),
                (LegId::LeftBack, 0.0),
                (LegId::RightFront, 0.5),
                (LegId::RightMiddle, 0.0),
                (LegId::RightBack, 0.5),
            ]
        }
        GaitType::Tetrapod => {
            // Tetrapod: 3 groups, 2 legs move at a time while 4 support
            // Better when a leg is disabled - adjust groups dynamically
            let enabled: Vec<LegId> = [
                LegId::LeftFront,
                LegId::LeftMiddle,
                LegId::LeftBack,
                LegId::RightFront,
                LegId::RightMiddle,
                LegId::RightBack,
            ]
            .into_iter()
            .filter(|l| !disabled_legs.contains(l))
            .collect();
            
            // Distribute phases evenly among enabled legs
            let phase_step = 1.0 / (enabled.len().max(1) as f32 / 2.0).ceil();
            
            let mut offsets = [
                (LegId::LeftFront, 0.0),
                (LegId::LeftMiddle, 0.0),
                (LegId::LeftBack, 0.0),
                (LegId::RightFront, 0.0),
                (LegId::RightMiddle, 0.0),
                (LegId::RightBack, 0.0),
            ];
            
            // Default tetrapod pattern (when all legs enabled)
            // Pairs: (LF, RB), (RM, LM), (RF, LB)
            if disabled_legs.is_empty() {
                offsets = [
                    (LegId::LeftFront, 0.0),
                    (LegId::LeftMiddle, 0.333),
                    (LegId::LeftBack, 0.666),
                    (LegId::RightFront, 0.666),
                    (LegId::RightMiddle, 0.333),
                    (LegId::RightBack, 0.0),
                ];
            } else {
                // Dynamic assignment for disabled legs
                for (i, leg) in enabled.iter().enumerate() {
                    let phase = (i as f32 * phase_step) % 1.0;
                    for offset in &mut offsets {
                        if offset.0 == *leg {
                            offset.1 = phase;
                        }
                    }
                }
            }
            
            offsets
        }
        GaitType::Wave => {
            // Wave gait: each leg moves sequentially
            // Order: LF -> LM -> LB -> RB -> RM -> RF
            [
                (LegId::LeftFront, 0.0),
                (LegId::LeftMiddle, 0.167),
                (LegId::LeftBack, 0.333),
                (LegId::RightFront, 0.833),
                (LegId::RightMiddle, 0.667),
                (LegId::RightBack, 0.5),
            ]
        }
        GaitType::Ripple => {
            // Ripple gait: legs move in sequence, alternating sides
            // Typical phase order (6 legs):
            // LF, RM, LB, RF, LM, RB
            // With higher duty factor, only one leg lifts at a time
            [
                (LegId::LeftFront, 0.0),
                (LegId::RightMiddle, 0.166),
                (LegId::LeftBack, 0.333),
                (LegId::RightFront, 0.5),
                (LegId::LeftMiddle, 0.666),
                (LegId::RightBack, 0.833),
            ]
        }
    }
}

/// Calculate leg state for a given phase in the gait cycle
pub fn calculate_leg_state(
    phase: f32,
    phase_offset: f32,
    duty_factor: f32,
    is_enabled: bool,
) -> LegGaitState {
    if !is_enabled {
        // Disabled legs stay in stance position
        return LegGaitState {
            phase_offset,
            is_swing: false,
            swing_progress: 0.0,
        };
    }
    
    // Calculate leg's current phase in cycle
    let leg_phase = (phase + phase_offset) % 1.0;
    
    // Swing phase is when leg_phase < (1.0 - duty_factor)
    // Stance phase is when leg_phase >= (1.0 - duty_factor)
    let swing_duration = 1.0 - duty_factor;
    let is_swing = leg_phase < swing_duration;
    
    let swing_progress = if is_swing {
        leg_phase / swing_duration
    } else {
        0.0
    };
    
    LegGaitState {
        phase_offset,
        is_swing,
        swing_progress,
    }
}

/// Calculate foot position offset based on gait state
/// Returns (stride_offset, height_offset) in mm
pub fn calculate_foot_offset(
    state: &LegGaitState,
    step_length: f32,
    step_height: f32,
    move_magnitude: f32,
) -> (f32, f32) {
    if state.is_swing {
        // Swing phase: leg lifts and moves forward
        // Use sine curve for smooth motion
        let t = state.swing_progress;
        
        // Horizontal: move from back to front of stride
        let stride_offset = (t * 2.0 - 1.0) * step_length * 0.5 * move_magnitude;
        
        // Vertical: parabolic lift (peaks at middle of swing)
        let height_offset = (t * std::f32::consts::PI).sin() * step_height;
        
        (stride_offset, height_offset)
    } else {
        // Stance phase: foot on ground, body moves over it
        let stance_progress = (state.phase_offset % 1.0).max(0.0);
        
        // Foot moves backward relative to body (body moves forward over foot)
        let stride_offset = (0.5 - stance_progress) * step_length * move_magnitude;
        
        (stride_offset, 0.0)
    }
}

/// UI display info for current gait
#[derive(Resource, Default)]
pub struct GaitDisplayInfo {
    pub current_gait_name: String,
    pub enabled_legs: usize,
    pub disabled_legs_list: String,
}

impl GaitDisplayInfo {
    pub fn update(&mut self, config: &GaitConfig) {
        self.current_gait_name = config.gait_type.name().to_string();
        self.enabled_legs = config.enabled_leg_count();
        
        let disabled: Vec<String> = config
            .disabled_legs
            .iter()
            .map(|l| format!("{:?}", l))
            .collect();
        
        self.disabled_legs_list = if disabled.is_empty() {
            "None".to_string()
        } else {
            disabled.join(", ")
        };
    }
}

/// Key bindings for gait control
pub struct GaitKeyBindings {
    /// Key to cycle through gait types
    pub cycle_gait: KeyCode,
    /// Key for tripod gait
    pub tripod: KeyCode,
    /// Key for tetrapod gait  
    pub tetrapod: KeyCode,
    /// Key for wave gait
    pub wave: KeyCode,
    /// Key for ripple gait
    pub ripple: KeyCode,
    /// Keys to toggle individual legs (1-6)
    pub toggle_legs: [KeyCode; 6],
}

impl Default for GaitKeyBindings {
    fn default() -> Self {
        Self {
            cycle_gait: KeyCode::Tab,
            tripod: KeyCode::Digit1,
            tetrapod: KeyCode::Digit2,
            wave: KeyCode::Digit3,
            ripple: KeyCode::Digit4,
            toggle_legs: [
                KeyCode::F1,  // Left Front
                KeyCode::F2,  // Left Middle
                KeyCode::F3,  // Left Back
                KeyCode::F4,  // Right Front
                KeyCode::F5,  // Right Middle
                KeyCode::F6,  // Right Back
            ],
        }
    }
}

/// System to handle gait switching via keyboard
pub fn gait_input_system(
    keyboard: Res<ButtonInput<KeyCode>>,
    mut gait_config: ResMut<GaitConfig>,
    mut display_info: ResMut<GaitDisplayInfo>,
) {
    let bindings = GaitKeyBindings::default();
    
    // Cycle through gaits with Tab
    if keyboard.just_pressed(bindings.cycle_gait) {
        gait_config.gait_type = gait_config.gait_type.next();
        info!("Switched to {} gait", gait_config.gait_type.name());
    }
    
    // Direct gait selection with number keys
    if keyboard.just_pressed(bindings.tripod) {
        gait_config.gait_type = GaitType::Tripod;
        info!("Switched to Tripod gait");
    }
    if keyboard.just_pressed(bindings.tetrapod) {
        gait_config.gait_type = GaitType::Tetrapod;
        info!("Switched to Tetrapod gait");
    }
    if keyboard.just_pressed(bindings.wave) {
        gait_config.gait_type = GaitType::Wave;
        info!("Switched to Wave gait");
    }
    if keyboard.just_pressed(bindings.ripple) {
        gait_config.gait_type = GaitType::Ripple;
        info!("Switched to Ripple gait");
    }
    
    // Toggle individual legs with F1-F6
    let leg_ids = [
        LegId::LeftFront,
        LegId::LeftMiddle,
        LegId::LeftBack,
        LegId::RightFront,
        LegId::RightMiddle,
        LegId::RightBack,
    ];
    
    for (i, key) in bindings.toggle_legs.iter().enumerate() {
        if keyboard.just_pressed(*key) {
            let leg = leg_ids[i];
            gait_config.toggle_leg(leg);
            let state = if gait_config.is_leg_enabled(leg) {
                "enabled"
            } else {
                "disabled"
            };
            info!("{:?} {}", leg, state);
        }
    }
    
    // Update display info
    display_info.update(&gait_config);
}
