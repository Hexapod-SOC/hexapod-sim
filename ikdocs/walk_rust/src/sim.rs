use crate::config::{GaitParams, Geometry, LEG_COUNT};
use crate::gait::{advance_phase, build_leg_dirs, gait_pose, GaitState};
use crate::math::{Pose6D, Vec3};
use crate::robot::RobotState;

pub struct Simulator {
    pub geom: Geometry,
    pub gait: GaitParams,
    pub state: GaitState,
    pub robot: RobotState,
}

impl Simulator {
    pub fn new() -> Self {
        let geom = Geometry::default();
        let gait = GaitParams::default();
        let robot = RobotState::new(geom);
        Self {
            geom,
            gait,
            state: GaitState::default(),
            robot,
        }
    }

    pub fn step(&mut self, dt: f64) {
        advance_phase(&mut self.state, dt, self.gait);
        let pose = gait_pose(self.state.phase, self.state.mode);
        let body_pose = Pose6D::new(
            pose.pos.x,
            pose.pos.y,
            -self.gait.body_lift,
            pose.rot.x,
            pose.rot.y,
            pose.rot.z,
        );
        self.robot.apply_body_pose(body_pose);

        let leg_dirs = build_leg_dirs(
            self.gait.radius,
            self.geom.leg_sitting_z + pose.pos.z,
            self.gait.corner_leg_angle_deg,
            self.gait.elongation,
        );

        for i in 0..LEG_COUNT {
            let mut foot = leg_dirs[i];
            foot.z += if i % 2 == 0 { self.gait.step_lift * (pose.rot.z / 15.0) } else { 0.0 };
            self.robot.set_foot(i, foot);
        }
    }

    pub fn dump_angles(&self) -> String {
        let angles = self.robot.solve_all(self.geom);
        let mut out = String::new();
        for (i, a) in angles.iter().enumerate() {
            out.push_str(&format!("L{}: c={:6.2} f={:6.2} t={:6.2}  ", i + 1, a.coxa, a.femur, a.tibia));
        }
        out
    }
}
