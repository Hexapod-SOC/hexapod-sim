mod camera;

use bevy::prelude::*;
use bevy_asset::RenderAssetUsages;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use camera::{CameraPlugin, CameraSettingsPlugin, ScenePlugin};
use bevy_rapier3d::prelude::*;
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
    body_pos: Vec3,
    body_velocity: Vec3,
}

#[derive(Resource)]
struct HexapodState(Hexapod);

/// Marker component for the camera that follows the hexapod
#[derive(Component)]
struct FollowCamera {
    offset: Vec3,  // Offset from target (x, y, z) where y is height
}




fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(RapierPhysicsPlugin::<NoUserData>::default())
        .add_plugins(RapierDebugRenderPlugin::default())
        // Example code plugins
        .add_plugins((CameraPlugin, CameraSettingsPlugin, ScenePlugin))
        .add_systems(Startup, setup)
        .add_systems(PostStartup, setup_follow_camera)
        .add_systems(Update, (walk_and_render_system, camera_follow_system))
        .run();
}

/// Setup the camera to follow the hexapod
fn setup_follow_camera(
    mut commands: Commands,
    camera_query: Query<Entity, With<Camera3d>>,
) {
    if let Ok(camera_entity) = camera_query.single() {
        commands.entity(camera_entity).insert(FollowCamera {
            offset: Vec3::new(-2.5, 4.5, 9.0), // Camera offset from hexapod
        });
    }
}

/// System to make camera follow the hexapod
fn camera_follow_system(
    walk: Res<WalkState>,
    mut camera_query: Query<(&mut Transform, &FollowCamera), With<Camera3d>>,
) {
    if let Ok((mut camera_transform, follow)) = camera_query.single_mut() {
        // Follow hexapod's X and Z position, keep camera's own height offset
        let target_pos = Vec3::new(
            walk.body_pos.x + follow.offset.x,
            follow.offset.y,  // Keep fixed height
            walk.body_pos.z + follow.offset.z,
        );
        
        // Smoothly interpolate camera position
        camera_transform.translation = camera_transform.translation.lerp(target_pos, 0.1);
        
        // Look at the hexapod
        camera_transform.look_at(walk.body_pos, Vec3::Y);
    }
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
    mut images: ResMut<Assets<Image>>,
) {
    let cube_handle = meshes.add(Cuboid::new(2.0, 2.0, 2.0));
    let cube_material_handle = materials.add(StandardMaterial {
        base_color: Color::srgb(0.8, 0.7, 0.6),
        ..default()
    });

    // platform
    let platform_radius = 14.0;
    let platform_thickness = 0.1;
    let checker = create_checkerboard(&mut images, 8, 8, 64, Color::srgb(0.9, 0.9, 0.9), Color::srgb(0.2, 0.2, 0.2));
    let platform_material = materials.add(StandardMaterial {
        base_color_texture: Some(checker),
        perceptual_roughness: 0.9,
        ..default()
    });
    commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(
            platform_radius * 2.0,
            platform_thickness,
            platform_radius * 2.0,
        ))),
        MeshMaterial3d(platform_material),
        Transform::from_xyz(0.0, -platform_thickness * 0.5, 0.0),
        RigidBody::Fixed,
        Collider::cuboid(platform_radius, platform_thickness * 0.5, platform_radius),
        Friction::coefficient(1.0),
        Restitution::coefficient(0.0),
    ));



    let hexapod = Hexapod::new();

    let base_height = -70.0;
    let body_height = (-base_height * SCALE).max(0.2);

    let body = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(
                hexapod.dimensions.body_width * SCALE,
                hexapod.dimensions.body_height * SCALE,
                hexapod.dimensions.body_length * SCALE,
            ))),
            MeshMaterial3d(materials.add(Color::srgb_u8(124, 144, 255))),
            Transform::from_xyz(0.0, body_height, 0.0),
        ))
        .id();

    render_legs(body, &hexapod, &mut commands, &mut meshes, &mut materials);

    commands.insert_resource(BodyEntity(body));
    commands.insert_resource(WalkState {
        time: 0.0,
        speed: 1.5,
        step_length: 30.0,
        step_height: 30.0,
        base_height,
        body_pos: Vec3::new(0.0, body_height, 0.0),
        body_velocity: Vec3::ZERO,
    });
    commands.insert_resource(HexapodState(hexapod));
}

fn create_checkerboard(
    images: &mut Assets<Image>,
    squares_x: u32,
    squares_y: u32,
    pixels_per_square: u32,
    light: Color,
    dark: Color,
) -> Handle<Image> {
    let width = squares_x * pixels_per_square;
    let height = squares_y * pixels_per_square;
    let mut data = Vec::with_capacity((width * height * 4) as usize);

    for y in 0..height {
        for x in 0..width {
            let sx = x / pixels_per_square;
            let sy = y / pixels_per_square;
            let use_light = (sx + sy) % 2 == 0;
            let color = if use_light { light } else { dark };
            let [r, g, b, a] = color.to_srgba().to_u8_array();
            data.extend_from_slice(&[r, g, b, a]);
        }
    }

    let image = Image::new_fill(
        Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        &data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD | RenderAssetUsages::MAIN_WORLD,
    );

    images.add(image)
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
    mut body_query: Query<&mut Transform>,
) {
    let dt = time.delta_secs();
    walk.time += dt * walk.speed;

    let tripod_a = [LegId::LeftFront, LegId::RightMiddle, LegId::LeftBack];
    let tripod_b = [LegId::RightFront, LegId::LeftMiddle, LegId::RightBack];

    // Ground level
    let ground_level = 0.0;
    let foot_radius = 0.03; // Small offset so feet don't clip into ground

    // Track body movement from stance legs
    let mut body_push_z = 0.0;
    let mut stance_count = 0;

    // First pass: update leg IK targets
    for (leg_id, phase_offset) in tripod_a
        .into_iter()
        .map(|id| (id, 0.0))
        .chain(tripod_b.into_iter().map(|id| (id, std::f32::consts::PI)))
    {
        let phase = walk.time + phase_offset;
        let swing = phase.sin().max(0.0); // 0 = stance, >0 = swing
        
        // Stride: forward/backward foot position relative to body (in world frame)
        let stride_world = phase.cos() * walk.step_length;
        
        // Check if this is a left-side leg (need to mirror stride for proper walking)
        let is_left = matches!(leg_id, LegId::LeftFront | LegId::LeftMiddle | LegId::LeftBack);
        // Left legs face opposite direction, so their "forward" in local coords is flipped
        let stride_world = if is_left { -stride_world } else { stride_world };

        let leg = get_leg_mut(&mut hexapod.0, leg_id);
        let reach = leg.femur_length * 0.6 + leg.tibia_length * 0.4;
        
        // Convert world-frame stride to leg-local frame
        // The leg's mount angle rotates its local coordinate system
        // We need to counter-rotate the stride direction
        let mount_rad = leg.mount_angle.to_radians();
        // In leg local coords: X = outward, Y = perpendicular to outward (in horizontal plane)
        // For a leg with mount_angle, we need to rotate the world stride into leg coords
        // World forward (Z in bevy) maps to leg Y when mount_angle = 0
        // With mount angle, we need to account for the rotation
        let stride_local_x = stride_world * mount_rad.sin();  // Component along leg's outward direction
        let stride_local_y = stride_world * mount_rad.cos();  // Component perpendicular (forward in leg frame)
        
        // Foot target in leg-local coordinates
        // X = outward from body, Y = forward/back in leg frame, Z = up/down (negative = down)
        let foot = GlamVec3::new(
            leg.coxa_length + reach + stride_local_x,
            stride_local_y,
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
        
        // If foot is in stance (on ground), it pushes the body
        // Stance phase: swing < 0.1, meaning foot is on ground
        // The foot's velocity relative to body = d(stride)/dt = -sin(phase) * step_length * speed
        // When foot moves backward relative to body (negative velocity), body moves forward
        if swing < 0.1 {
            let stride_velocity = -phase.sin() * walk.step_length * walk.speed;
            // Body moves opposite to foot's relative motion
            // foot moving back (-velocity) = body moving forward (+z)
            body_push_z += -stride_velocity * SCALE;
            stance_count += 1;
        }
    }

    // Second pass: find where stance feet end up, to determine body height
    let mut stance_foot_heights: Vec<f32> = Vec::new();
    
    let all_legs = [
        (&hexapod.0.legs.left_front, LegId::LeftFront),
        (&hexapod.0.legs.left_middle, LegId::LeftMiddle),
        (&hexapod.0.legs.left_back, LegId::LeftBack),
        (&hexapod.0.legs.right_front, LegId::RightFront),
        (&hexapod.0.legs.right_middle, LegId::RightMiddle),
        (&hexapod.0.legs.right_back, LegId::RightBack),
    ];
    
    for (leg, leg_id) in &all_legs {
        let phase_offset = match leg_id {
            LegId::LeftFront | LegId::RightMiddle | LegId::LeftBack => 0.0,
            _ => std::f32::consts::PI,
        };
        let phase = walk.time + phase_offset;
        let swing = phase.sin().max(0.0);
        
        // Only consider stance feet (swing < threshold)
        if swing < 0.1 {
            let joints = compute_leg_joints(leg);
            // joints[3].y is the foot's vertical offset from body in Bevy coords
            stance_foot_heights.push(joints[3].y);
        }
    }

    // Calculate body height so lowest stance foot touches ground
    let body_height = if !stance_foot_heights.is_empty() {
        let lowest_foot_offset = stance_foot_heights.iter().cloned().fold(f32::INFINITY, f32::min);
        // Body height = ground level - lowest foot offset + small gap
        ground_level - lowest_foot_offset + foot_radius
    } else {
        walk.body_pos.y // Keep current height if no feet on ground
    };

    // Move body based on stance feet pushing
    // Average the push from all stance feet
    if stance_count > 0 {
        let avg_push = body_push_z / stance_count as f32;
        walk.body_pos.z += avg_push * dt;
    }
    walk.body_pos.y = body_height;

    // Update body transform
    if let Ok(mut transform) = body_query.get_mut(body.0) {
        transform.translation = walk.body_pos;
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
            let all_joints = compute_leg_joints(leg);
            let anchor = all_joints[0];
            let coxa_end = all_joints[1];
            let femur_end = all_joints[2];
            let tibia_end = all_joints[3];
            for joint in all_joints.iter() {
                parent.spawn((
                    Mesh3d(joint_mesh_handle.clone()),
                    MeshMaterial3d(materials.add(joint_color)),
                    Transform::from_translation(*joint),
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



fn compute_leg_joints(leg: &Leg) -> [Vec3; 4] {
    let anchor = Vec3::new(
        leg.location.x * SCALE,
        leg.location.z * SCALE,
        leg.location.y * SCALE,
    );

    let coxa_len = leg.coxa_length * SCALE;
    let femur_len = leg.femur_length * SCALE;
    let tibia_len = leg.tibia_length * SCALE;

    // Base yaw: left legs point in -X direction (PI), right legs point in +X direction (0)
    let base_yaw = if leg.location.x >= 0.0 { 0.0 } else { std::f32::consts::PI };
    // Add mount angle (the physical angle the servo is mounted at)
    // and the coxa servo angle (controlled by IK)
    let mount_yaw = leg.mount_angle.to_radians();
    let coxa_yaw = base_yaw + mount_yaw + leg.target_coxa_angle.to_radians();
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

    [anchor, coxa_end, femur_end, tibia_end]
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
