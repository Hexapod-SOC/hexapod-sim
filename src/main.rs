mod camera;

use camera::{CameraPlugin, CameraSettingsPlugin, ScenePlugin};
use bevy::{camera_controller::free_camera::FreeCameraPlugin, prelude::*};
use hexmath::hexapod::{Hexapod, Leg, LegId};
use hexmath::ik::{ik_solve_leg, Geometry};
use glam::Vec3 as GlamVec3;

const SCALE: f32 = 1.0 / 100.0; // scale from mm to bevy units (meters)

#[derive(Resource)]
struct BodyEntity(Entity);

#[derive(Resource)]
struct WalkState {
    time: f32,
    speed: f32,
    step_length: f32,
    step_height: f32,
    base_height: f32,
}

#[derive(Resource)]
struct HexapodState(Hexapod);

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        // Plugin that enables FreeCamera functionality
        .add_plugins(FreeCameraPlugin)
        // Example code plugins
        .add_plugins((CameraPlugin, CameraSettingsPlugin, ScenePlugin))
        .add_systems(Startup, setup)
    .add_systems(Update, walk_and_render_system)
        .run();
}

/// this component indicates what entities should rotate
#[derive(Component)]
struct Rotator;

/// rotates the parent, which will result in the child also rotating
fn rotator_system(time: Res<Time>, mut query: Query<&mut Transform, With<Rotator>>) {
    for mut transform in &mut query {
        transform.rotate_x(3.0 * time.delta_secs());
    }
}

/// set up a simple scene with a "parent" cube and a "child" cube
fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let cube_handle = meshes.add(Cuboid::new(2.0, 2.0, 2.0));
    let cube_material_handle = materials.add(StandardMaterial {
        base_color: Color::srgb(0.8, 0.7, 0.6),
        ..default()
    });

    // circular base
    commands.spawn((
        Mesh3d(meshes.add(Circle::new(14.0))),
        MeshMaterial3d(materials.add(Color::WHITE)),
        Transform::from_rotation(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)),
    ));

    // parent cube
    commands.spawn((
        Mesh3d(cube_handle.clone()),
        MeshMaterial3d(cube_material_handle.clone()),
        Transform::from_xyz(0.0, 0.0, 1.0),
        Rotator,
        children![(
            // child cube
            Mesh3d(cube_handle),
            MeshMaterial3d(cube_material_handle.clone()),
            Transform::from_xyz(0.0, 0.0, 3.0),
        )],
    ));

    let hexapod = Hexapod::new();

    let body = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(
                hexapod.dimensions.body_width * SCALE,
                hexapod.dimensions.body_height * SCALE,
                hexapod.dimensions.body_length * SCALE,
            ))),
            MeshMaterial3d(materials.add(Color::srgb_u8(124, 144, 255))),
            Transform::from_xyz(0.0, 10.0, 0.0),
        ))
        .id();

    render_legs(body, &hexapod, &mut commands, &mut meshes, &mut materials);

    commands.insert_resource(BodyEntity(body));
    commands.insert_resource(WalkState {
        time: 0.0,
        speed: 1.5,
        step_length: 30.0,
        step_height: 30.0,
        base_height: -70.0,
    });
    commands.insert_resource(HexapodState(hexapod));
}

fn walk_and_render_system(
    time: Res<Time>,
    mut walk: ResMut<WalkState>,
    mut hexapod: ResMut<HexapodState>,
    body: Res<BodyEntity>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    children_query: Query<&Children>,
) {
    walk.time += time.delta_secs() * walk.speed;

    let tripod_a = [LegId::LeftFront, LegId::RightMiddle, LegId::LeftBack];
    let tripod_b = [LegId::RightFront, LegId::LeftMiddle, LegId::RightBack];

    for (leg_id, phase_offset) in tripod_a
        .into_iter()
        .map(|id| (id, 0.0))
        .chain(tripod_b.into_iter().map(|id| (id, std::f32::consts::PI)))
    {
        let phase = walk.time + phase_offset;
        let swing = phase.sin().max(0.0);
        let stride = phase.cos() * walk.step_length;

        let leg = get_leg_mut(&mut hexapod.0, leg_id);
        let reach = leg.femur_length * 0.6 + leg.tibia_length * 0.4;
        let foot = GlamVec3::new(
            leg.coxa_length + reach,
            stride,
            walk.base_height + walk.step_height * swing,
        );

        let geom = Geometry {
            coxa_len: leg.coxa_length,
            femur_len: leg.femur_length,
            tibia_len: leg.tibia_length,
            coxa_attach_angle: 0.0,
            femur_attach_angle: 0.0,
            tibia_attach_angle: 0.0,
        };

        let angles = ik_solve_leg(geom, foot);
        leg.set_target_angles(angles.coxa, angles.femur, angles.tibia);
    }

    clear_body_children(body.0, &mut commands, &children_query);
    render_legs(body.0, &hexapod.0, &mut commands, &mut meshes, &mut materials);
}

fn render_legs(
    body: Entity,
    hexapod: &Hexapod,
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    commands.entity(body).with_children(|parent| {
        let joint_radius = 0.05;
        let capsule_radius = 0.035;

        let joint_color = Color::srgb_u8(250, 230, 160);
        let capsule_color = Color::srgb_u8(200, 200, 220);
        let joint_mesh_handle = meshes.add(Sphere::new(joint_radius));

        let mut spawn_leg_from_angles = |leg: &Leg| {
            let anchor = Vec3::new(
                leg.location.x * SCALE,
                leg.location.z * SCALE,
                leg.location.y * SCALE,
            );

            let coxa_len = leg.coxa_length * SCALE;
            let femur_len = leg.femur_length * SCALE;
            let tibia_len = leg.tibia_length * SCALE;

            let base_yaw = if leg.location.x >= 0.0 { 0.0 } else { std::f32::consts::PI };
            let coxa_yaw = base_yaw + leg.target_coxa_angle.to_radians();
            let femur_pitch = leg.target_femur_angle.to_radians();
            let tibia_pitch = -leg.target_tibia_angle.to_radians();

            let forward = Vec3::new(coxa_yaw.cos(), 0.0, coxa_yaw.sin());
            let up = Vec3::Y;

            let coxa_end = anchor + forward * coxa_len;
            let femur_dir = forward * femur_pitch.cos() + up * femur_pitch.sin();
            let femur_end = coxa_end + femur_dir * femur_len;

            let tibia_total_pitch = femur_pitch + tibia_pitch;
            let tibia_dir = forward * tibia_total_pitch.cos() + up * tibia_total_pitch.sin();
            let tibia_end = femur_end + tibia_dir * tibia_len;

            let all_joints = [anchor, coxa_end, femur_end, tibia_end];
            for joint in all_joints {
                parent.spawn((
                    Mesh3d(joint_mesh_handle.clone()),
                    MeshMaterial3d(materials.add(joint_color)),
                    Transform::from_translation(joint),
                ));
            }

            let segments = [
                (anchor, coxa_end),
                (coxa_end, femur_end),
                (femur_end, tibia_end),
            ];

            for (start, end) in segments {
                let direction = end - start;
                let length = direction.length();
                if length <= f32::EPSILON {
                    continue;
                }

                let midpoint = start + direction * 0.5;
                let rotation = Quat::from_rotation_arc(Vec3::Y, direction.normalize());

                parent.spawn((
                    Mesh3d(meshes.add(Capsule3d::new(capsule_radius, length))),
                    MeshMaterial3d(materials.add(capsule_color)),
                    Transform::from_translation(midpoint).with_rotation(rotation),
                ));
            }
        };

        let legs = [
            &hexapod.legs.left_front,
            &hexapod.legs.left_middle,
            &hexapod.legs.left_back,
            &hexapod.legs.right_front,
            &hexapod.legs.right_middle,
            &hexapod.legs.right_back,
        ];

        for leg in legs {
            spawn_leg_from_angles(leg);
        }
    });
}

fn clear_body_children(body: Entity, commands: &mut Commands, children_query: &Query<&Children>) {
    if let Ok(children) = children_query.get(body) {
        for child in children.iter() {
            commands.entity(child).despawn();
        }
    }
}

fn get_leg_mut(hexapod: &mut Hexapod, leg_id: LegId) -> &mut Leg {
    match leg_id {
        LegId::LeftFront => &mut hexapod.legs.left_front,
        LegId::LeftMiddle => &mut hexapod.legs.left_middle,
        LegId::LeftBack => &mut hexapod.legs.left_back,
        LegId::RightFront => &mut hexapod.legs.right_front,
        LegId::RightMiddle => &mut hexapod.legs.right_middle,
        LegId::RightBack => &mut hexapod.legs.right_back,
    }
}
