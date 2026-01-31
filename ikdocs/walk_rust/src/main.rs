mod config;
mod gait;
mod ik;
mod math;
mod robot;
mod sim;

use sim::Simulator;
use std::env;
use std::thread;
use std::time::{Duration, Instant};

fn main() {
    let args: Vec<String> = env::args().collect();
    let steps: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(50);
    let dt_ms: u64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(50);

    let mut sim = Simulator::new();
    let dt = dt_ms as f64 / 1000.0;

    println!("Starting walk sim: steps={} dt_ms={}", steps, dt_ms);
    let start = Instant::now();
    for _ in 0..steps {
        sim.step(dt);
        println!("{}", sim.dump_angles());
        thread::sleep(Duration::from_millis(dt_ms));
    }
    println!("Done in {:?}", start.elapsed());
}
