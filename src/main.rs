mod camera;
mod gait;

use bevy::prelude::*;
use bevy::input::gamepad::{GamepadConnection, GamepadEvent};
use bevy_asset::RenderAssetUsages;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use camera::{CameraPlugin, CameraSettingsPlugin, ScenePlugin};
use bevy_rapier3d::prelude::*;
use hexmath::hexapod::{Hexapod, Leg, LegId};
use hexmath::ik::{ik_solve_leg, Geometry};
use glam::Vec3 as GlamVec3;

use gait::{GaitConfig, GaitDisplayInfo, GaitType, get_leg_phase_offsets, calculate_leg_state, gait_input_system};

const SCALE: f32 = 1.0 / 100.0; // scale from mm to bevy units (meters)

#[derive(Resource)]
struct BodyEntity(Entity);

#[derive(Resource)]
struct WalkState {
    time: f32,
    phase: f32,  // Current phase in gait cycle (0.0 to 1.0)
    body_pos: Vec3,
    body_velocity: Vec3,
}

/// Input state from controller or keyboard
#[derive(Resource, Default)]
struct InputState {
    /// Forward/backward movement (-1 to 1)
    move_forward: f32,
    /// Left/right strafe (-1 to 1)
    move_strafe: f32,
    /// Turn left/right (-1 to 1)
    turn: f32,
    /// Current body rotation (yaw) in radians
    body_yaw: f32,
}

#[derive(Resource)]
struct HexapodState(Hexapod);

#[derive(Resource)]
struct SimulationSpeed {
    value: f32,
    min: f32,
    max: f32,
}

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
        .init_resource::<InputState>()
        .init_resource::<GaitConfig>()
        .init_resource::<GaitDisplayInfo>()
        .insert_resource(SimulationSpeed { value: 1.0, min: 0.1, max: 2.0 })
        .add_systems(Startup, setup)
        .add_systems(PostStartup, (setup_follow_camera, setup_gait_ui, setup_angles_ui, setup_speed_ui))
        .add_systems(Update, (
            gait_input_system,
            handle_gait_tuning_input,
            handle_input_system,
            walk_and_render_system,
            camera_follow_system,
            update_gait_ui,
            update_angles_ui,
            update_speed_ui,
            handle_speed_slider_input,
            handle_speed_keybinds,
        ).chain())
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

/// Marker component for gait UI text
#[derive(Component)]
struct GaitUiText;

/// Marker component for joint angles UI text
#[derive(Component)]
struct JointAnglesUiText;

#[derive(Component)]
struct SpeedSliderTrack;

#[derive(Component)]
struct SpeedSliderHandle;

#[derive(Component)]
struct SpeedSliderText;

/// Setup the gait display UI
fn setup_gait_ui(mut commands: Commands) {
    commands.spawn((
        Text::new(""),
        TextFont {
            font_size: 20.0,
            ..default()
        },
        TextColor(Color::WHITE),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(10.0),
            left: Val::Px(10.0),
            ..default()
        },
        GaitUiText,
    ));
}

/// Setup the joint angles display UI
fn setup_angles_ui(mut commands: Commands) {
    commands.spawn((
        Text::new(""),
        TextFont {
            font_size: 16.0,
            ..default()
        },
        TextColor(Color::srgb(0.85, 0.9, 1.0)),
        Node {
            position_type: PositionType::Absolute,
            top: Val::Px(10.0),
            right: Val::Px(10.0),
            ..default()
        },
        JointAnglesUiText,
    ));
}

fn setup_speed_ui(mut commands: Commands) {
    const TRACK_WIDTH: f32 = 220.0;
    const TRACK_HEIGHT: f32 = 18.0;
    const HANDLE_WIDTH: f32 = 10.0;
    const HANDLE_HEIGHT: f32 = 22.0;

    commands.spawn((
        Text::new("Sim Speed: 1.00x"),
        TextFont {
            font_size: 16.0,
            ..default()
        },
        TextColor(Color::srgb(0.9, 0.9, 0.9)),
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(16.0),
            left: Val::Px(10.0),
            ..default()
        },
        SpeedSliderText,
    ));

    commands.spawn((
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Px(40.0),
            left: Val::Px(10.0),
            width: Val::Px(TRACK_WIDTH),
            height: Val::Px(TRACK_HEIGHT),
            ..default()
        },
        BackgroundColor(Color::srgb(0.2, 0.2, 0.25)),
        BorderRadius::all(Val::Px(6.0)),
        Interaction::default(),
        SpeedSliderTrack,
    )).with_children(|parent| {
        parent.spawn((
            Node {
                position_type: PositionType::Absolute,
                left: Val::Px(0.0),
                top: Val::Px(-(HANDLE_HEIGHT - TRACK_HEIGHT) * 0.5),
                width: Val::Px(HANDLE_WIDTH),
                height: Val::Px(HANDLE_HEIGHT),
                ..default()
            },
            BackgroundColor(Color::srgb(0.9, 0.7, 0.3)),
            BorderRadius::all(Val::Px(4.0)),
            SpeedSliderHandle,
        ));
    });
}

/// Update the gait UI display
fn update_gait_ui(
    gait_config: Res<GaitConfig>,
    display_info: Res<GaitDisplayInfo>,
    mut query: Query<&mut Text, With<GaitUiText>>,
) {
    if let Ok(mut text) = query.single_mut() {
        **text = format!(
            "Gait: {} (1/2/3/4 or Tab to switch)\n\
             Legs: {}/6 enabled\n\
             Disabled: {}\n\
             Gait Speed: {:.1}x\n\
             Step L: {:.0}  Step H: {:.0}\n\
             Base H: {:.0}  Duty: {:.2}\n\
             Push: {:.2}\n\
             \n\
             Controls:\n\
             1=Tripod 2=Tetrapod 3=Wave 4=Ripple\n\
             Z/X StepL  C/V StepH  B/N BaseH\n\
             G/H Duty   J/K Push   ,/. GaitSpeed\n\
             WASD - Move | QE - Turn\n\
             F1-F6 - Toggle legs",
            display_info.current_gait_name,
            display_info.enabled_legs,
            display_info.disabled_legs_list,
            gait_config.speed,
            gait_config.step_length,
            gait_config.step_height,
            gait_config.base_height,
            gait_config.duty_factor,
            gait_config.body_push_gain,
        );
    }
}

fn handle_gait_tuning_input(
    keyboard: Res<ButtonInput<KeyCode>>,
    mut gait_config: ResMut<GaitConfig>,
) {
    const STEP_LEN_STEP: f32 = 5.0;
    const STEP_H_STEP: f32 = 2.0;
    const BASE_H_STEP: f32 = 2.0;
    const DUTY_STEP: f32 = 0.02;
    const PUSH_STEP: f32 = 0.1;
    const GAIT_SPEED_STEP: f32 = 0.1;

    if keyboard.just_pressed(KeyCode::KeyZ) {
        gait_config.step_length = (gait_config.step_length - STEP_LEN_STEP).max(5.0);
    }
    if keyboard.just_pressed(KeyCode::KeyX) {
        gait_config.step_length = (gait_config.step_length + STEP_LEN_STEP).min(120.0);
    }

    if keyboard.just_pressed(KeyCode::KeyC) {
        gait_config.step_height = (gait_config.step_height - STEP_H_STEP).max(1.0);
    }
    if keyboard.just_pressed(KeyCode::KeyV) {
        gait_config.step_height = (gait_config.step_height + STEP_H_STEP).min(80.0);
    }

    if keyboard.just_pressed(KeyCode::KeyB) {
        gait_config.base_height = (gait_config.base_height - BASE_H_STEP).max(-120.0);
    }
    if keyboard.just_pressed(KeyCode::KeyN) {
        gait_config.base_height = (gait_config.base_height + BASE_H_STEP).min(-10.0);
    }

    if keyboard.just_pressed(KeyCode::KeyG) {
        gait_config.duty_factor = (gait_config.duty_factor - DUTY_STEP).clamp(0.2, 0.95);
    }
    if keyboard.just_pressed(KeyCode::KeyH) {
        gait_config.duty_factor = (gait_config.duty_factor + DUTY_STEP).clamp(0.2, 0.95);
    }

    if keyboard.just_pressed(KeyCode::KeyJ) {
        gait_config.body_push_gain = (gait_config.body_push_gain - PUSH_STEP).clamp(0.1, 10.0);
    }
    if keyboard.just_pressed(KeyCode::KeyK) {
        gait_config.body_push_gain = (gait_config.body_push_gain + PUSH_STEP).clamp(0.1, 10.0);
    }

    if keyboard.just_pressed(KeyCode::Comma) {
        gait_config.speed = (gait_config.speed - GAIT_SPEED_STEP).clamp(0.1, 5.0);
    }
    if keyboard.just_pressed(KeyCode::Period) {
        gait_config.speed = (gait_config.speed + GAIT_SPEED_STEP).clamp(0.1, 5.0);
    }
}

/// Update the joint angles display UI
fn update_angles_ui(
    hexapod: Res<HexapodState>,
    mut query: Query<&mut Text, With<JointAnglesUiText>>,
) {
    if let Ok(mut text) = query.single_mut() {
        let legs = [
            ("LF", &hexapod.0.legs.left_front),
            ("LM", &hexapod.0.legs.left_middle),
            ("LB", &hexapod.0.legs.left_back),
            ("RF", &hexapod.0.legs.right_front),
            ("RM", &hexapod.0.legs.right_middle),
            ("RB", &hexapod.0.legs.right_back),
        ];

        let mut lines = String::from("Joint Angles\n");
        for (label, leg) in legs {
            lines.push_str(&format!(
                "{}  C:{:>5.1} F:{:>5.1} T:{:>5.1}\n",
                label,
                leg.target_coxa_angle,
                leg.target_femur_angle,
                leg.target_tibia_angle,
            ));
        }

        **text = lines;
    }
}

fn update_speed_ui(
    sim_speed: Res<SimulationSpeed>,
    mut text_query: Query<&mut Text, With<SpeedSliderText>>,
    mut handle_query: Query<&mut Node, With<SpeedSliderHandle>>,
) {
    const TRACK_WIDTH: f32 = 220.0;
    const HANDLE_WIDTH: f32 = 10.0;

    if let Ok(mut text) = text_query.single_mut() {
        **text = format!("Sim Speed: {:.2}x", sim_speed.value);
    }

    let t = ((sim_speed.value - sim_speed.min) / (sim_speed.max - sim_speed.min)).clamp(0.0, 1.0);
    let handle_x = t * (TRACK_WIDTH - HANDLE_WIDTH);

    if let Ok(mut handle_node) = handle_query.single_mut() {
        handle_node.left = Val::Px(handle_x);
    }
}

fn handle_speed_slider_input(
    mouse: Res<ButtonInput<MouseButton>>,
    windows: Query<&Window>,
    track_query: Query<&GlobalTransform, With<SpeedSliderTrack>>,
    mut sim_speed: ResMut<SimulationSpeed>,
) {
    const TRACK_WIDTH: f32 = 220.0;
    const TRACK_HEIGHT: f32 = 18.0;

    if !mouse.pressed(MouseButton::Left) {
        return;
    }

    let window = match windows.single() {
        Ok(w) => w,
        Err(_) => return,
    };

    let cursor = match window.cursor_position() {
        Some(pos) => pos,
        None => return,
    };

    for transform in track_query.iter() {
        let track_center = transform.translation().truncate();
        let left = track_center.x - TRACK_WIDTH * 0.5;
        let right = track_center.x + TRACK_WIDTH * 0.5;
        let top = track_center.y + TRACK_HEIGHT * 0.5;
        let bottom = track_center.y - TRACK_HEIGHT * 0.5;

        if cursor.x < left || cursor.x > right || cursor.y < bottom || cursor.y > top {
            continue;
        }

        let t = ((cursor.x - left) / TRACK_WIDTH).clamp(0.0, 1.0);
        sim_speed.value = sim_speed.min + t * (sim_speed.max - sim_speed.min);
    }
}

fn handle_speed_keybinds(
    keyboard: Res<ButtonInput<KeyCode>>,
    mut sim_speed: ResMut<SimulationSpeed>,
) {
    let step = 0.1;

    if keyboard.just_pressed(KeyCode::Minus) || keyboard.just_pressed(KeyCode::NumpadSubtract) {
        sim_speed.value = (sim_speed.value - step).clamp(sim_speed.min, sim_speed.max);
    }

    if keyboard.just_pressed(KeyCode::Equal) || keyboard.just_pressed(KeyCode::NumpadAdd) {
        sim_speed.value = (sim_speed.value + step).clamp(sim_speed.min, sim_speed.max);
    }
}

/// Handle gamepad and keyboard input for controlling the hexapod
fn handle_input_system(
    time: Res<Time>,
    gamepads: Query<&Gamepad>,
    keyboard: Res<ButtonInput<KeyCode>>,
    sim_speed: Res<SimulationSpeed>,
    mut input_state: ResMut<InputState>,
) {
    let dt = time.delta_secs() * sim_speed.value;
    
    // Reset input
    let mut forward = 0.0;
    let mut strafe = 0.0;
    let mut turn = 0.0;
    
    // Try to get gamepad input first
    for gamepad in gamepads.iter() {
        // Left stick for movement
        if let Some(left_stick_y) = gamepad.get(GamepadAxis::LeftStickY) {
            forward = left_stick_y;
        }
        if let Some(left_stick_x) = gamepad.get(GamepadAxis::LeftStickX) {
            strafe = -left_stick_x;
        }
        
        // Right stick X for turning
        if let Some(right_stick_x) = gamepad.get(GamepadAxis::RightStickX) {
            turn = right_stick_x;
        }
        
        // Triggers can also be used for turning
        let left_trigger = gamepad.get(GamepadAxis::LeftZ).unwrap_or(0.0);
        let right_trigger = gamepad.get(GamepadAxis::RightZ).unwrap_or(0.0);
        if turn.abs() < 0.1 {
            turn = right_trigger - left_trigger;
        }
    }
    
    // Keyboard fallback (WASD + QE for turning)
    if forward.abs() < 0.1 && strafe.abs() < 0.1 && turn.abs() < 0.1 {
        if keyboard.pressed(KeyCode::KeyW) {
            forward = 1.0;
        }
        if keyboard.pressed(KeyCode::KeyS) {
            forward = -1.0;
        }
        if keyboard.pressed(KeyCode::KeyA) {
            strafe = -1.0;
        }
        if keyboard.pressed(KeyCode::KeyD) {
            strafe = 1.0;
        }
        if keyboard.pressed(KeyCode::KeyQ) {
            turn = -1.0;
        }
        if keyboard.pressed(KeyCode::KeyE) {
            turn = 1.0;
        }
    }
    
    // Apply deadzone
    if forward.abs() < 0.1 { forward = 0.0; }
    if strafe.abs() < 0.1 { strafe = 0.0; }
    if turn.abs() < 0.15 { turn = 0.0; }
    
    input_state.move_forward = forward;
    input_state.move_strafe = strafe;
    input_state.turn = turn;
    
    // Update body yaw based on turn input
    let turn_speed = 1.5; // radians per second
    input_state.body_yaw += turn * turn_speed * dt;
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
        phase: 0.0,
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
    input_state: Res<InputState>,
    gait_config: Res<GaitConfig>,
    sim_speed: Res<SimulationSpeed>,
    mut walk: ResMut<WalkState>,
    mut hexapod: ResMut<HexapodState>,
    body: Res<BodyEntity>,
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    children_query: Query<&Children>,
    mut body_query: Query<&mut Transform>,
) {
    let dt = time.delta_secs() * sim_speed.value;
    
    // Calculate movement magnitude from input
    let move_magnitude = (input_state.move_forward.powi(2) + input_state.move_strafe.powi(2)).sqrt();
    let is_moving = move_magnitude > 0.1 || input_state.turn.abs() > 0.1;
    
    // Only advance walk cycle if there's input
    if is_moving {
        let effective_speed = move_magnitude.max(input_state.turn.abs());
        walk.phase = (walk.phase + dt * gait_config.speed * effective_speed) % 1.0;
        walk.time += dt * gait_config.speed * effective_speed;
    }

    // Get phase offsets for current gait type
    let phase_offsets = get_leg_phase_offsets(gait_config.gait_type, &gait_config.disabled_legs);

    // Ground level
    let ground_level = 0.0;
    let foot_radius = 0.03; // Small offset so feet don't clip into ground

    // Track body movement from stance legs
    let mut body_push = Vec3::ZERO;
    let mut stance_count = 0;

    // Process each leg
    for (leg_id, phase_offset) in phase_offsets {
        let is_enabled = gait_config.is_leg_enabled(leg_id);
        
        // Calculate leg's gait state
        let duty_factor = match gait_config.gait_type {
            GaitType::Ripple => 0.83,
            _ => gait_config.duty_factor,
        };

        let leg_state = calculate_leg_state(
            walk.phase,
            phase_offset,
            duty_factor,
            is_enabled,
        );
        
        // Calculate stride based on gait state
        let (stride_offset, height_offset) = if is_enabled {
            if leg_state.is_swing {
                // Swing phase: smooth motion from back to front
                let t = leg_state.swing_progress.clamp(0.0, 1.0);
                let swing_curve = (t * std::f32::consts::PI).sin();
                let stride_ease = (1.0 - (t * std::f32::consts::PI).cos()) * 0.5; // 0..1

                let stride = (-0.5 + stride_ease) * gait_config.step_length;
                let height = swing_curve * gait_config.step_height;
                (stride, height)
            } else {
                // Stance phase: foot moves backward relative to body
                let stance_progress = (walk.phase + phase_offset) % 1.0;
                let swing_duration = 1.0 - duty_factor;
                let stance_normalized = ((stance_progress - swing_duration) / duty_factor).clamp(0.0, 1.0);

                let stance_ease = (1.0 - (stance_normalized * std::f32::consts::PI).cos()) * 0.5; // 0..1
                let stride = (0.5 - stance_ease) * gait_config.step_length;
                (stride, 0.0)
            }
        } else {
            // Disabled leg: keep in neutral stance position
            (0.0, 0.0)
        };
        
        // Calculate world-frame movement direction from input
        let move_dir_forward = input_state.move_forward;
        let move_dir_strafe = input_state.move_strafe;
        
        // For turning, add differential to left vs right legs
        let is_left = matches!(leg_id, LegId::LeftFront | LegId::LeftMiddle | LegId::LeftBack);
        let turn_differential = if is_left { -input_state.turn } else { input_state.turn };
        
        // Combine forward movement with turn differential
        let effective_stride = stride_offset * (move_dir_forward + turn_differential * 0.5);
        let strafe_stride = stride_offset * move_dir_strafe;
        
        // Left legs face opposite direction
        let effective_stride = if is_left { -effective_stride } else { effective_stride };
        let strafe_stride = if is_left { strafe_stride } else { -strafe_stride };

        let leg = get_leg_mut(&mut hexapod.0, leg_id);
        let reach = leg.femur_length * 0.6 + leg.tibia_length * 0.4;
        
        // Convert world-frame stride to leg-local frame
        let mount_rad = leg.mount_angle.to_radians();
        
        // Combine forward stride and strafe into leg-local coordinates
        let stride_local_x = effective_stride * mount_rad.sin() + strafe_stride * mount_rad.cos();
        let stride_local_y = effective_stride * mount_rad.cos() - strafe_stride * mount_rad.sin();
        
        // Foot target in leg-local coordinates
        let foot = GlamVec3::new(
            leg.coxa_length + reach + stride_local_x,
            stride_local_y,
            gait_config.base_height + height_offset,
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
        
        // If foot is in stance and enabled, calculate body push
        if !leg_state.is_swing && is_enabled && is_moving {
            let phase_velocity = gait_config.speed * move_magnitude.max(input_state.turn.abs());
            let stride_velocity = -phase_velocity * gait_config.step_length;
            
            // Push in the direction we're trying to move
            let push_forward = -stride_velocity * input_state.move_forward * gait_config.body_push_gain;
            let push_strafe = stride_velocity * input_state.move_strafe * gait_config.body_push_gain;
            
            body_push.z += push_forward * SCALE;
            body_push.x += push_strafe * SCALE;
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
    
    let phase_offsets_map: std::collections::HashMap<_, _> = phase_offsets.iter().cloned().collect();
    
    for (leg, leg_id) in &all_legs {
        if !gait_config.is_leg_enabled(*leg_id) {
            continue;
        }
        
        let phase_offset = phase_offsets_map.get(leg_id).copied().unwrap_or(0.0);
        let duty_factor = match gait_config.gait_type {
            GaitType::Ripple => 0.83,
            _ => gait_config.duty_factor,
        };

        let leg_state = calculate_leg_state(
            walk.phase,
            phase_offset,
            duty_factor,
            true,
        );
        
        // Only consider stance feet
        if !leg_state.is_swing {
            let joints = compute_leg_joints(leg);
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

    // Move body based on stance feet pushing (in world coordinates, rotated by body yaw)
    if stance_count > 0 && is_moving {
        let avg_push = body_push / stance_count as f32;
        
        // Rotate push by body yaw to get world movement
        let yaw = input_state.body_yaw;
        let world_push_x = avg_push.x * yaw.cos() - avg_push.z * yaw.sin();
        let world_push_z = avg_push.x * yaw.sin() + avg_push.z * yaw.cos();
        
        walk.body_pos.x += world_push_x * dt;
        walk.body_pos.z += world_push_z * dt;
    }
    walk.body_pos.y = body_height;

    // Update body transform with position and rotation
    if let Ok(mut transform) = body_query.get_mut(body.0) {
        transform.translation = walk.body_pos;
        transform.rotation = Quat::from_rotation_y(input_state.body_yaw);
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
