# hexgait

Reusable gait and motion logic for the hexapod. This crate contains the gait state machine and movement math, while render/input/GUI remain in the sim.

## Usage

```rust
use hexgait::{GaitConfig, InputState, WalkState, step_hexapod};
use hexmath::hexapod::Hexapod;

let mut hexapod = Hexapod::new();
let mut walk = WalkState::default();
let input = InputState::default();
let gait = GaitConfig::default();

step_hexapod(
    &mut hexapod,
    &mut walk,
    &input,
    &gait,
    0.016,
    1.0,
    0.0,
    0.0,
);
```
