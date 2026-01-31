# Walk Rust (no Cargo)

This is a minimal Rust walking simulator built from the dump-derived kinematics logic. It prints joint angles for 6 legs each step.

## Files
- `src/main.rs` – entry point
- `src/config.rs` – geometry + gait parameters
- `src/math.rs` – vectors + pose helpers
- `src/gait.rs` – leg directions + gait pose
- `src/ik.rs` – 3-link leg IK
- `src/robot.rs` – robot state + IK application
- `src/sim.rs` – main stepping loop

## Build and run (no Cargo)
```zsh
cd /home/adam/Documents/APPGRQDLE/walk_rust
rustc src/main.rs -O -o walk_sim
./walk_sim 50 50
```

Args: `./walk_sim <steps> <dt_ms>`

## Notes
- Uses geometry constants from `config-2040.txt` in the dump.
- The IK is a standard planar 3-link approximation (coxa/femur/tibia).
