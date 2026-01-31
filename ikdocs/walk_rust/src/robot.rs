use crate::config::{leg_offsets, Geometry, LEG_COUNT};
use crate::ik::{ik_solve_leg, JointAngles};
use crate::math::{Pose6D, Vec3};

#[derive(Clone, Debug, Default)]
pub struct RobotState {
    pub body: Pose6D,
    pub feet: [Vec3; LEG_COUNT],
}

impl RobotState {
    pub fn new(geom: Geometry) -> Self {
        let mut feet = [Vec3::default(); LEG_COUNT];
        let offsets = leg_offsets(geom);
        for i in 0..LEG_COUNT {
            feet[i] = offsets[i];
            feet[i].z = geom.leg_sitting_z;
        }
        Self {
            body: Pose6D::new(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            feet,
        }
    }

    pub fn apply_body_pose(&mut self, pose: Pose6D) {
        self.body = pose;
    }

    pub fn set_foot(&mut self, leg: usize, pos: Vec3) {
        if leg < LEG_COUNT {
            self.feet[leg] = pos;
        }
    }

    pub fn solve_all(&self, geom: Geometry) -> [JointAngles; LEG_COUNT] {
        let mut out = [JointAngles::default(); LEG_COUNT];
        for i in 0..LEG_COUNT {
            out[i] = ik_solve_leg(geom, self.feet[i]);
        }
        out
    }
}
