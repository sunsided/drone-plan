//! The HUD: how many futures crash, how long the gate stays open, and how the flight ended.

use game_toolkit::prelude::*;

use crate::flight::{Flight, Outcome};
use crate::view::{CYAN, LIME, Moment, ORANGE, scale};
use crate::world::GATE_SHUT_TIME;

/// Panel backgrounds and frames.
const PANELS: Layer = Layer(1);
/// Everything written on them.
const TEXT: Layer = Layer(2);
/// The size of a panel in design pixels, like all lengths here (see [`scale`]).
const PANEL_SIZE: [f32; 2] = [300.0, 84.0];
/// The distance of the panels from the edges of the screen.
const MARGIN: f32 = 24.0;

/// What the player can do.
const HELP: &str = if cfg!(target_arch = "wasm32") {
    "Tap or Space: new course"
} else {
    "Space: new course   Esc: quit"
};

/// Draws the HUD on a screen of `size` in pixels.
pub fn draw(painter: &mut Painter<'_>, size: [f32; 2], flight: &Flight, moment: Moment) {
    let scale = scale(size);
    let [width, height] = size.map(|length| length / scale);
    let crashing = format!("{} / {}", flight.crashing_futures(), flight.futures.len());
    let remaining = format!("{:.1} s", (GATE_SHUT_TIME - moment.time).max(0.0));
    let right = width - MARGIN - PANEL_SIZE[0];
    let mut hud = Hud { painter, scale };

    hud.panel(MARGIN, &crashing, "futures that crash", ORANGE);
    hud.panel(right, &remaining, "until the gate shuts", CYAN);

    if let Some((text, color)) = verdict(flight.outcome) {
        hud.centered([width / 2.0, height * 0.3], text, 56.0, color);
    }

    let yardstick = comparison(flight);
    hud.centered([width / 2.0, height - 70.0], &yardstick, 18.0, LIME);
    hud.centered([width / 2.0, height - 40.0], HELP, 18.0, Color::WHITE);
}

/// How the hypothetical optimum does: from here on, or against the finished flight.
fn comparison(flight: &Flight) -> String {
    match (flight.outcome, &flight.optimum, flight.best_arrival) {
        (Outcome::Flying, Some(optimum), _) => format!(
            "Hypothetical optimum: arrives at {:.1} s, {:.0} % proven safe in wind",
            optimum.arrival,
            100.0 * optimum.proven_share()
        ),
        (Outcome::Flying, None, _) => "Hypothetical optimum: none found".into(),
        (_, _, Some(best)) => format!(
            "Flown in {:.2} s, hypothetical optimum {best:.2} s",
            flight.time
        ),
        (_, _, None) => String::new(),
    }
}

/// What to announce about a finished flight, and in which color.
fn verdict(outcome: Outcome) -> Option<(&'static str, Color)> {
    match outcome {
        Outcome::Flying => None,
        Outcome::Passed => Some(("Made it!", CYAN)),
        Outcome::Crashed => Some(("Crashed", ORANGE)),
        Outcome::ShutOut => Some(("Too late", ORANGE)),
    }
}

/// Draws in design pixels.
struct Hud<'a, 'b> {
    /// Draws in pixels.
    painter: &'a mut Painter<'b>,
    /// Pixels per design pixel.
    scale: f32,
}

impl Hud<'_, '_> {
    /// Draws a framed `value` over its `label`, with the left edge at `left`.
    fn panel(&mut self, left: f32, value: &str, label: &str, color: Color) {
        let position = [left, MARGIN].map(|length| length * self.scale);
        let size = PANEL_SIZE.map(|length| length * self.scale);
        let center = left + PANEL_SIZE[0] / 2.0;

        self.painter
            .draw_rect(position, size)
            .color(Color::BLACK.with_alpha(0.6))
            .layer(PANELS);
        self.painter
            .draw_rect(position, size)
            .color(color)
            .layer(PANELS)
            .outline(2.0 * self.scale);
        self.centered([center, MARGIN + 8.0], value, 36.0, color);
        self.centered([center, MARGIN + 52.0], label, 18.0, Color::WHITE);
    }

    /// Draws one line of text centered around `top` (its top center).
    fn centered(&mut self, top: [f32; 2], text: &str, size: f32, color: Color) {
        self.painter
            .draw_text(top.map(|length| length * self.scale), text)
            .size(size * self.scale)
            .color(color)
            .align(Align::Center)
            .layer(TEXT);
    }
}
