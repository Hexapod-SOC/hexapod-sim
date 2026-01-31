use crate::math::Vec3;

pub const LEG_COUNT: usize = 6;

#[derive(Clone, Copy, Debug)]
pub struct Geometry {
    pub coxa_len: f64,
    pub femur_len: f64,
    pub tibia_len: f64,
    pub l1_to_r1: f64,
    pub l1_to_l3: f64,
    pub l2_to_r2: f64,
    pub leg_connection_z: f64,
    pub leg_sitting_z: f64,
    pub coxa_attach_angle: f64,
    pub femur_attach_angle: f64,
    pub tibia_attach_angle: f64,
}

impl Default for Geometry {
    fn default() -> Self {
        // From config-2040.txt in the dump.
        Self {
            coxa_len: 43.0,
            femur_len: 80.0,
            tibia_len: 134.0,
            l1_to_r1: 126.0,
            l1_to_l3: 167.0,
            l2_to_r2: 163.0,
            leg_connection_z: -10.0,
            leg_sitting_z: -40.0,
            coxa_attach_angle: -8.0,
            femur_attach_angle: 35.0,
            tibia_attach_angle: 68.0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GaitParams {
    pub radius: f64,
    pub corner_leg_angle_deg: f64,
    pub elongation: f64,
    pub body_lift: f64,
    pub step_lift: f64,
    pub speed_factor: f64,
}

impl Default for GaitParams {
    fn default() -> Self {
        Self {
            radius: 220.0,
            corner_leg_angle_deg: 55.0,
            elongation: 1.15,
            body_lift: 40.0,
            step_lift: 40.0,
            speed_factor: 1.0,
        }
    }
}

pub const LEG_ORDER: [usize; LEG_COUNT] = [0, 3, 1, 4, 2, 5];

pub fn leg_offsets(geom: Geometry) -> [Vec3; LEG_COUNT] {
    // Rough placement of leg bases around body frame.
    // L1 L2 L3 R1 R2 R3
    [
        Vec3::new(-geom.l1_to_r1 / 2.0, geom.l1_to_l3 / 2.0, geom.leg_connection_z),
        Vec3::new(0.0, 0.0, geom.leg_connection_z),
        Vec3::new(geom.l1_to_r1 / 2.0, -geom.l1_to_l3 / 2.0, geom.leg_connection_z),
        Vec3::new(geom.l1_to_r1 / 2.0, geom.l1_to_l3 / 2.0, geom.leg_connection_z),
        Vec3::new(0.0, 0.0, geom.leg_connection_z),
        Vec3::new(-geom.l1_to_r1 / 2.0, -geom.l1_to_l3 / 2.0, geom.leg_connection_z),
    ]
}
