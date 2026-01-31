//! Hexmath - Hexapod Mathematics and Control Library
//!
//! A comprehensive library for hexapod robot kinematics, gait generation,
//! and control algorithms.
//!
//! # Quick Start
//!
//! ```rust,no_run
//! use hexmath::prelude::*;
//!
//! // Create a hexapod with default configuration
//! let mut hexapod = Hexapod::default();
//!
//! // Or use the builder for custom configuration
//! let mut hexapod = HexapodBuilder::new()
//!     .standing_height(80.0)
//!     .step_length(50.0)
//!     .gait_type(GaitType::Tripod)
//!     .build();
//!
//! // Set up for standing
//! hexapod.stand();
//!
//! // Start walking forward
//! hexapod.set_velocity(1.0, 0.0);
//!
//! // Game loop
//! loop {
//!     let dt = 0.016; // ~60 FPS
//!     hexapod.update(dt);
//!     
//!     // Get angles for servos
//!     let angles = hexapod.get_all_angles();
//!     // ... send to hardware
//!     # break;
//! }
//! ```
//!
//! # Modules
//!
//! - [`types`] - Core types (Vec3, Pose, JointAngles, LegId)
//! - [`config`] - Configuration structures for hexapod geometry
//! - [`ik`] - Inverse kinematics solver
//! - [`fk`] - Forward kinematics
//! - [`gait`] - Gait patterns and walking algorithms
//! - [`leg`] - Individual leg representation
//! - [`hexapod`] - Main hexapod controller

pub mod config;
pub mod fk;
pub mod gait;
pub mod hexapod;
pub mod ik;
pub mod leg;
pub mod types;

/// Prelude module for convenient imports
///
/// ```rust
/// use hexmath::prelude::*;
/// ```
pub mod prelude {
    pub use crate::config::{BodyConfig, GaitConfig, HexapodConfig, LegGeometry, LegMount};
    pub use crate::fk::{forward_kinematics, fk_for_rendering, LegJoints};
    #[cfg(feature = "bevy")]
    pub use crate::fk::fk_for_bevy;
    pub use crate::gait::{GaitController, GaitState, GaitType, LegMotion};
    pub use crate::hexapod::{Hexapod, HexapodBuilder};
    pub use crate::ik::{is_reachable, solve_ik, solve_leg_ik};
    pub use crate::leg::{Leg, LegState};
    pub use crate::types::{JointAngles, LegId, Pose, Vec3};
}

// Re-export main types at crate root for convenience
pub use hexapod::{Hexapod, HexapodBuilder};
pub use types::{JointAngles, LegId, Pose, Vec3};