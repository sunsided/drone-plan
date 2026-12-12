//! Draws the simulated futures, the plan and the drone's trail as lines over the scene.

use game_toolkit::prelude::*;

use crate::flight::{Flight, Outcome};
use crate::view::projection::{Projection, polyline};
use crate::view::{CYAN, Moment, ORANGE};
use crate::world::Vec2;

/// Only every n-th future is drawn; more only saturates the glow.
const DRAW_EVERY: usize = 4;

/// Draws the futures and the plan of a running flight, and the trail up to `moment`.
pub fn draw(painter: &mut Painter<'_>, projection: &Projection, flight: &Flight, moment: Moment) {
    // The newest position lies ahead of the interpolated drone.
    let flown = flight.trail.iter().rev().skip(1).rev().copied();
    let trail: Vec<Vec2> = flown.chain([moment.drone]).collect();
    polyline(painter, projection, &trail, 5.0, CYAN.with_alpha(0.5));

    if flight.outcome != Outcome::Flying {
        return;
    }

    for future in flight.futures.iter().step_by(DRAW_EVERY) {
        let color = if future.crashes { ORANGE } else { CYAN };

        polyline(
            painter,
            projection,
            &future.path,
            1.5,
            color.with_alpha(0.12),
        );
    }

    polyline(painter, projection, &flight.planned, 3.0, Color::WHITE);
}
