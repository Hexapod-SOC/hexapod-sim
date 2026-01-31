//! Hexapod Simulation with Bevy
//!
//! A 3D visualization and simulation of a hexapod robot using the hexmath library.

mod camera;

use bevy::prelude::*;
use bevy_asset::RenderAssetUsages;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use bevy_rapier3d::prelude::*;

// Import hexmath types with explicit names to avoid conflicts with Bevy
use hexmath::{Hexapod, HexapodBuilder};
use hexmath::gait::GaitType;

// =============================================================================
// Constants
// =============================================================================

/// Scale factor: mm to Bevy units (meters)
const SCALE: f32 = 1.0 / 100.0;

// =============================================================================
// Components & Resources
// =============================================================================

/// Main hexapod robot resource
#[derive(Resource)]
struct HexapodResource {
    hexapod: Hexapod,
    body_entity: Entity,
    body_yaw: f32,
    world_position: Vec3,
}

/// Input state from controller or keyboard
#[derive(Resource, Default)]
struct InputState {
    forward: f32,
    strafe: f32,
    turn: f32,
}

/// Camera that follows the hexapod
#[derive(Component)]
struct FollowCamera {
    offset: Vec3,
}

// =============================================================================
// Plugin
// =============================================================================

/// Main hexapod simulation plugin
pub struct HexapodPlugin;

impl Plugin for HexapodPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<InputState>()
            .add_systems(Startup, setup_hexapod)
            .add_systems(PostStartup, setup_follow_camera)
            .add_systems(Update, (
                handle_input,
                update_hexapod,
                render_hexapod,
                camera_follow,
            ).chain());
    }
}

// =============================================================================
// Setup Systems
// =============================================================================

fn setup_hexapod(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    // Create ground platform
    spawn_ground(&mut commands, &mut meshes, &mut materials, &mut images);
    
    // Create hexapod
    let hexapod = HexapodBuilder::new()
        .standing_height(70.0)
        .step_length(80.0)  // Step length in mm
        .step_height(35.0)
        .speed(1.5)
        .gait_type(GaitType::Tripod)
        .build();
    
    let body_height = hexapod.config.standing_height * SCALE;
    
    // Spawn body mesh
    let body_entity = commands.spawn((
        Mesh3d(meshes.add(Cuboid::new(
            hexapod.config.body.width * SCALE,
            hexapod.config.body.height * SCALE,
            hexapod.config.body.length * SCALE,
        ))),
        MeshMaterial3d(materials.add(Color::srgb_u8(124, 144, 255))),
        Transform::from_xyz(0.0, body_height, 0.0),
        Name::new("HexapodBody"),
    )).id();
    
    commands.insert_resource(HexapodResource {
        hexapod,
        body_entity,
        body_yaw: 0.0,
        world_position: bevy::prelude::Vec3::new(0.0, body_height, 0.0).into(),
    });
}

fn spawn_ground(
    commands: &mut Commands,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    images: &mut Assets<Image>,
) {
    let platform_radius = 14.0;
    let platform_thickness = 0.1;
    
    let checker = create_checkerboard(
        images, 8, 8, 64,
        Color::srgb(0.9, 0.9, 0.9),
        Color::srgb(0.2, 0.2, 0.2),
    );
    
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
        Name::new("Ground"),
    ));
}

fn setup_follow_camera(
    mut commands: Commands,
    camera_query: Query<Entity, With<Camera3d>>,
) {
    if let Ok(camera_entity) = camera_query.single() {
        commands.entity(camera_entity).insert(FollowCamera {
            offset: bevy::prelude::Vec3::new(-2.5, 4.5, 9.0),
        });
    }
}

// =============================================================================
// Update Systems
// =============================================================================

fn handle_input(
    time: Res<Time>,
    gamepads: Query<&Gamepad>,
    keyboard: Res<ButtonInput<KeyCode>>,
    mut input: ResMut<InputState>,
    mut hex_res: ResMut<HexapodResource>,
) {
    let dt = time.delta_secs();
    
    let mut forward = 0.0f32;
    let mut strafe = 0.0f32;
    let mut turn = 0.0f32;
    
    // Gamepad input
    for gamepad in gamepads.iter() {
        if let Some(y) = gamepad.get(GamepadAxis::LeftStickY) {
            forward = y;
        }
        if let Some(x) = gamepad.get(GamepadAxis::LeftStickX) {
            strafe = x;
        }
        if let Some(rx) = gamepad.get(GamepadAxis::RightStickX) {
            turn = rx;
        }
        
        // Triggers for turning
        let lt = gamepad.get(GamepadAxis::LeftZ).unwrap_or(0.0);
        let rt = gamepad.get(GamepadAxis::RightZ).unwrap_or(0.0);
        if turn.abs() < 0.1 {
            turn = rt - lt;
        }
    }
    
    // Keyboard fallback
    if forward.abs() < 0.1 && strafe.abs() < 0.1 && turn.abs() < 0.1 {
        if keyboard.pressed(KeyCode::KeyW) { forward = 1.0; }
        if keyboard.pressed(KeyCode::KeyS) { forward = -1.0; }
        if keyboard.pressed(KeyCode::KeyA) { strafe = -1.0; }
        if keyboard.pressed(KeyCode::KeyD) { strafe = 1.0; }
        if keyboard.pressed(KeyCode::KeyQ) { turn = -1.0; }
        if keyboard.pressed(KeyCode::KeyE) { turn = 1.0; }
    }
    
    // Deadzone
    if forward.abs() < 0.1 { forward = 0.0; }
    if strafe.abs() < 0.1 { strafe = 0.0; }
    if turn.abs() < 0.15 { turn = 0.0; }
    
    input.forward = forward;
    input.strafe = strafe;
    input.turn = turn;
    
    // Update body yaw (negative for correct rotation direction)
    let turn_speed = 1.5;
    hex_res.body_yaw -= turn * turn_speed * dt;
}

fn update_hexapod(
    time: Res<Time>,
    input: Res<InputState>,
    mut hex_res: ResMut<HexapodResource>,
    mut body_query: Query<&mut Transform>,
) {
    let dt = time.delta_secs();
    
    // Base body movement speed at full input (in meters per second)
    let base_speed_m = 0.5;
    // Convert to mm/s for hexmath
    let base_speed_mm = base_speed_m * 1000.0;
    
    // Tell hexapod the BASE speed (not scaled by input - gait handles that internally)
    hex_res.hexapod.gait.set_body_speed(base_speed_mm);
    
    // Set movement from input (normalized -1 to 1)
    hex_res.hexapod.set_velocity(input.forward, input.strafe);
    hex_res.hexapod.set_turn(input.turn);
    
    // Update hexapod state
    hex_res.hexapod.update(dt);
    
    // Calculate body movement from stance legs
    let is_moving = input.forward.abs() > 0.01 || input.strafe.abs() > 0.01 || input.turn.abs() > 0.01;
    
    if is_moving {
        // Movement direction in world frame (Bevy uses Y-up, Z is forward)
        let yaw = hex_res.body_yaw;
        let world_forward = Vec3::new(yaw.sin(), 0.0, yaw.cos());
        let world_right = Vec3::new(yaw.cos(), 0.0, -yaw.sin());
        
        // Body speed: base_speed * input direction (input is -1 to 1)
        let movement = world_forward * input.forward * base_speed_m * dt
                     + world_right * input.strafe * base_speed_m * dt;
        
        hex_res.world_position.x += movement.x;
        hex_res.world_position.z += movement.z;
    }
    
    // Update body height based on standing height
    let body_height = hex_res.hexapod.config.standing_height * SCALE;
    hex_res.world_position.y = body_height;
    
    // Update body transform
    let body_entity = hex_res.body_entity;
    let world_pos = hex_res.world_position;
    let body_yaw = hex_res.body_yaw;
    
    if let Ok(mut transform) = body_query.get_mut(body_entity) {
        transform.translation = world_pos;
        transform.rotation = Quat::from_rotation_y(body_yaw);
    }
}

fn render_hexapod(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    hex_res: Res<HexapodResource>,
    children_query: Query<&Children>,
) {
    // Clear existing leg meshes
    if let Ok(children) = children_query.get(hex_res.body_entity) {
        for child in children.iter() {
            commands.entity(child).despawn();
        }
    }
    
    // Render legs
    let joint_radius = 0.05;
    let capsule_radius = 0.035;
    let joint_color = Color::srgb_u8(250, 230, 160);
    let capsule_color = Color::srgb_u8(200, 200, 220);
    
    let joint_mesh = meshes.add(Sphere::new(joint_radius));
    
    commands.entity(hex_res.body_entity).with_children(|parent| {
        for leg in hex_res.hexapod.legs_iter() {
            // Get joint positions using FK
            let joints = leg.get_joints_bevy(SCALE);
            
            // Spawn joint spheres
            for joint_pos in &joints {
                parent.spawn((
                    Mesh3d(joint_mesh.clone()),
                    MeshMaterial3d(materials.add(joint_color)),
                    Transform::from_translation(*joint_pos),
                ));
            }
            
            // Spawn leg segments
            let segments = [
                (joints[0], joints[1]),
                (joints[1], joints[2]),
                (joints[2], joints[3]),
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
        }
    });
}

fn camera_follow(
    hex_res: Res<HexapodResource>,
    mut camera_query: Query<(&mut Transform, &FollowCamera), With<Camera3d>>,
) {
    if let Ok((mut camera_transform, follow)) = camera_query.single_mut() {
        let target_pos = Vec3::new(
            hex_res.world_position.x + follow.offset.x,
            follow.offset.y,
            hex_res.world_position.z + follow.offset.z,
        );
        
        camera_transform.translation = camera_transform.translation.lerp(target_pos, 0.1);
        camera_transform.look_at(hex_res.world_position, Vec3::Y);
    }
}

// =============================================================================
// Utility Functions
// =============================================================================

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

// =============================================================================
// Main
// =============================================================================

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(RapierPhysicsPlugin::<NoUserData>::default())
        .add_plugins(RapierDebugRenderPlugin::default())
        .add_plugins((
            camera::CameraPlugin,
            camera::CameraSettingsPlugin,
            camera::ScenePlugin,
        ))
        .add_plugins(HexapodPlugin)
        .run();
}
