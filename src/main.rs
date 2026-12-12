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
mod lookahead;
mod optimum;
mod tube;
mod view;
mod world;

use std::time::Duration;

use game_toolkit::prelude::*;

use crate::flight::Flight;
use crate::lookahead::Lookahead;
use crate::view::View;

/// The running simulator.
struct Simulator {
    /// Generates the course of the current flight.
    seed: u64,
    /// The flight on screen.
    flight: Flight,
    /// The same flight in the control periods to come, computed ahead of time.
    upcoming: Lookahead,
    /// Draws it.
    view: View,
}

impl Game for Simulator {
    fn init(ctx: &mut Context) -> Result<Self> {
        Ok(Self {
            seed: 0,
            flight: Flight::new(0),
            upcoming: Lookahead::new(0),
            view: View::new(&mut ctx.gfx),
        })
    }

    fn update(&mut self, ctx: &mut Context, _dt: f32) {
        // There is no window to close in a browser.
        if cfg!(not(target_arch = "wasm32")) && ctx.input.key_pressed(Key::Escape) {
            ctx.quit();
        }

        let tapped = ctx.input.any_touch_pressed() || ctx.input.mouse_pressed(MouseButton::Left);
        if tapped || ctx.input.key_pressed(Key::Space) {
            self.seed += 1;
            self.upcoming = Lookahead::new(self.seed);
        }

        // After the last control period there is nothing new, and it stays on screen.
        if let Some(flight) = self.upcoming.next() {
            self.flight = flight;
        }
    }

    fn render(&mut self, ctx: &mut Context, frame: &mut Frame) {
        let alpha = f64::from(ctx.time.alpha);

        self.view.draw(&mut ctx.gfx, frame, &self.flight, alpha);
        #[cfg(target_arch = "wasm32")]
        self.upcoming.prepare();
    }
}

/// Opens the window and runs the simulator with one update per control period.
fn main() -> Result<()> {
    #[cfg(not(target_arch = "wasm32"))]
    env_logger::init();

    run::<Simulator>(AppConfig {
        title: "drone-plan".into(),
        width: 720,
        height: 1000,
        fixed_timestep: Some(Duration::from_secs_f64(flight::DT)),
        // Leaves a control period no fewer frames than planning has slices. Slow devices thus
        // fly in slow motion, where catching up would pile all slices onto a single frame.
        #[cfg(target_arch = "wasm32")]
        max_frame_time: Duration::from_secs_f64(flight::DT / f64::from(lookahead::SLICES)),
        depth_format: Some(wgpu::TextureFormat::Depth32Float),
        msaa_samples: 4,
        canvas_id: Some("game".into()),
        web_css_size: true,
        // There are no assets to look for.
        web_preload: Some(Vec::new()),
        ..Default::default()
    })
}
