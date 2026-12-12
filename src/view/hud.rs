//! The HUD: how many futures crash, how long the gate stays open, and how the flight ended.

use game_toolkit::prelude::*;

use crate::flight::{Flight, Outcome};
use crate::view::{CYAN, LIME, Moment, ORANGE};
use crate::world::GATE_SHUT_TIME;

/// Panel backgrounds and frames.
const PANELS: Layer = Layer(1);
/// Everything written on them.
const TEXT: Layer = Layer(2);
/// The size of a panel in pixels.
const PANEL_SIZE: [f32; 2] = [300.0, 84.0];
/// The distance of the panels from the edges of the screen.
const MARGIN: f32 = 24.0;

/// Draws the HUD on a screen of `width` by `height` pixels.
pub fn draw(painter: &mut Painter<'_>, [width, height]: [f32; 2], flight: &Flight, moment: Moment) {
    let crashing = format!("{} / {}", flight.crashing_futures(), flight.futures.len());
    let remaining = format!("{:.1} s", (GATE_SHUT_TIME - moment.time).max(0.0));
    let right = width - MARGIN - PANEL_SIZE[0];

    panel(painter, MARGIN, &crashing, "futures that crash", ORANGE);
    panel(painter, right, &remaining, "until the gate shuts", CYAN);

    if let Some((text, color)) = verdict(flight.outcome) {
        centered(painter, [width / 2.0, height * 0.3], text, 56.0, color);
    }

    let yardstick = comparison(flight);
    centered(
        painter,
        [width / 2.0, height - 70.0],
        &yardstick,
        18.0,
        LIME,
    );

    let help = "Space: new course   Esc: quit";
    centered(
        painter,
        [width / 2.0, height - 40.0],
        help,
        18.0,
        Color::WHITE,
    );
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
            "Flown in {:.1} s, hypothetical optimum {best:.1} s",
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

/// Draws a framed `value` over its `label`, with the left edge at `left`.
fn panel(painter: &mut Painter<'_>, left: f32, value: &str, label: &str, color: Color) {
    let position = [left, MARGIN];
    let center = left + PANEL_SIZE[0] / 2.0;

    painter
        .draw_rect(position, PANEL_SIZE)
        .color(Color::BLACK.with_alpha(0.6))
        .layer(PANELS);
    painter
        .draw_rect(position, PANEL_SIZE)
        .color(color)
        .layer(PANELS)
        .outline(2.0);
    centered(painter, [center, MARGIN + 8.0], value, 36.0, color);
    centered(painter, [center, MARGIN + 52.0], label, 18.0, Color::WHITE);
}

/// Draws one line of text centered around `top` (its top center).
fn centered(painter: &mut Painter<'_>, top: [f32; 2], text: &str, size: f32, color: Color) {
    painter
        .draw_text(top, text)
        .size(size)
        .color(color)
        .align(Align::Center)
        .layer(TEXT);
}
