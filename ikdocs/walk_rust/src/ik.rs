use crate::config::Geometry;
use crate::math::Vec3;

#[derive(Clone, Copy, Debug, Default)]
pub struct JointAngles {
    pub coxa: f64,
    pub femur: f64,
    pub tibia: f64,
}

fn clamp(v: f64, lo: f64, hi: f64) -> f64 {
    v.max(lo).min(hi)
}

pub fn ik_solve_leg(geom: Geometry, foot: Vec3) -> JointAngles {
    // Planar IK in the leg's local frame: coxa rotates around Z, femur+tibia in vertical plane.
    let coxa_angle = foot.y.atan2(foot.x).to_degrees();
    let horizontal = (foot.x * foot.x + foot.y * foot.y).sqrt() - geom.coxa_len;
    let vertical = foot.z;

    let l1 = geom.femur_len;
    let l2 = geom.tibia_len;
    let dist = (horizontal * horizontal + vertical * vertical).sqrt();

    let cos_knee = clamp((l1 * l1 + l2 * l2 - dist * dist) / (2.0 * l1 * l2), -1.0, 1.0);
    let knee = (std::f64::consts::PI - cos_knee.acos()).to_degrees();

    let cos_shoulder = clamp((l1 * l1 + dist * dist - l2 * l2) / (2.0 * l1 * dist.max(1e-6)), -1.0, 1.0);
    let shoulder = (vertical.atan2(horizontal) + cos_shoulder.acos()).to_degrees();

    JointAngles {
        coxa: coxa_angle + geom.coxa_attach_angle,
        femur: shoulder + geom.femur_attach_angle,
        tibia: knee + geom.tibia_attach_angle,
    }
}
