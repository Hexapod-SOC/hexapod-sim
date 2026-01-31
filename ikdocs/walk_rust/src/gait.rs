use crate::config::{GaitParams, LEG_COUNT, LEG_ORDER};
use crate::math::{Pose6D, Vec3};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct GaitState {
    pub phase: f64, // 0..1
    pub mode: i32,
}

impl Default for GaitState {
    fn default() -> Self {
        Self { phase: 0.0, mode: 1 }
    }
}

pub fn build_leg_dirs(radius: f64, z: f64, yaw_deg: f64, elongation: f64) -> [Vec3; LEG_COUNT] {
    let yaw = PI * yaw_deg / 180.0;
    let c = yaw.cos();
    let s = yaw.sin();
    let mut dirs = [Vec3::default(); LEG_COUNT];

    for &leg in &LEG_ORDER {
        let mut v = match leg {
            0 => Vec3::new(-c, s, 0.0),
            1 => Vec3::new(-1.0, 0.0, 0.0),
            2 => Vec3::new(-c, -s, 0.0),
            3 => Vec3::new(c, s, 0.0),
            4 => Vec3::new(1.0, 0.0, 0.0),
            _ => Vec3::new(c, -s, 0.0),
        };
        v = v.scale(radius);
        if leg != 1 && leg != 4 {
            v = v.scale(elongation);
        }
        v.z = z;
        dirs[leg] = v;
    }
    dirs
}

pub fn gait_pose(phase: f64, mode: i32) -> Pose6D {
    let a = 2.0 * PI * phase;
    match mode {
        1 => Pose6D::new(0.0, 0.0, (-a.cos() * 60.0) + 30.0, 0.0, 0.0, a.sin() * 15.0),
        2 => Pose6D::new(-a.cos() * 40.0, 0.0, 0.0, 0.0, a.sin() * 15.0, 0.0),
        3 => Pose6D::new(-a.cos() * 40.0, 0.0, 0.0, 0.0, -a.sin() * 15.0, 0.0),
        4 => Pose6D::new(0.0, -a.cos() * 60.0, 0.0, 0.0, 0.0, -a.sin() * 15.0),
        5 => Pose6D::new(-a.cos() * 40.0, 0.0, 0.0, 0.0, a.cos() * 15.0, -7.0),
        6 => Pose6D::new(-a.cos() * 40.0, 0.0, 0.0, 0.0, 0.0, a.sin() * 50.0),
        7 => Pose6D::new(-a.cos() * 40.0, a.sin() * 50.0, 0.0, 0.0, a.cos() * 12.0, a.sin() * 12.0),
        _ => Pose6D::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    }
}

pub fn advance_phase(state: &mut GaitState, dt: f64, params: GaitParams) {
    let speed = params.speed_factor.max(0.1);
    state.phase = (state.phase + dt * speed) % 1.0;
}
