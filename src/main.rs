//! A drone weaves through moving pillars and slips through a gate before it shuts.
//!
//! Fifteen times a second the drone simulates 1,000 futures and steers by their
//! cost-weighted average (MPPI, see [`evolutionary_planning::mppi`]). [`world`] holds the
//! course and the dynamics, [`flight`] closes the loop between planning and flying, and
//! [`view`] draws it.
//!
//! For comparison, [`optimum`] finds the fastest way for a drone that knows the future, and
//! [`tube`] proves which parts of it would be safe in the wind. Neither of them steers.

#![forbid(unsafe_code)]

mod flight;
mod optimum;
mod tube;
mod view;
mod world;

use std::time::Duration;

use game_toolkit::prelude::*;

use crate::flight::Flight;
use crate::view::View;

/// The running simulator.
struct Simulator {
    /// Generates the course of the current flight.
    seed: u64,
    /// The current flight.
    flight: Flight,
    /// Draws it.
    view: View,
}

impl Game for Simulator {
    fn init(ctx: &mut Context) -> Result<Self> {
        Ok(Self {
            seed: 0,
            flight: Flight::new(0),
            view: View::new(&mut ctx.gfx),
        })
    }

    fn update(&mut self, ctx: &mut Context, _dt: f32) {
        if ctx.input.key_pressed(Key::Escape) {
            ctx.quit();
        }

        if ctx.input.key_pressed(Key::Space) {
            self.seed += 1;
            self.flight = Flight::new(self.seed);
        }

        self.flight.step();
    }

    fn render(&mut self, ctx: &mut Context, frame: &mut Frame) {
        let alpha = f64::from(ctx.time.alpha);

        self.view.draw(&mut ctx.gfx, frame, &self.flight, alpha);
    }
}

/// Opens the window and runs the simulator with one update per control period.
fn main() -> Result<()> {
    env_logger::init();

    run::<Simulator>(AppConfig {
        title: "drone-plan".into(),
        width: 720,
        height: 1000,
        fixed_timestep: Some(Duration::from_secs_f64(flight::DT)),
        depth_format: Some(wgpu::TextureFormat::Depth32Float),
        msaa_samples: 4,
        ..Default::default()
    })
}
