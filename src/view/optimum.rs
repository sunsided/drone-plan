//! Draws the hypothetical optimum and the tube it could be blown around in.

use game_toolkit::prelude::*;

use crate::flight::{Flight, Outcome};
use crate::tube::Section;
use crate::view::projection::{Projection, area, polyline};
use crate::view::{LIME, MAGENTA};
use crate::world::Vec2;

/// Draws the optimum of a running flight: lime where it is proven safe, magenta elsewhere.
pub fn draw(painter: &mut Painter<'_>, projection: &Projection, flight: &Flight) {
    let Some(optimum) = &flight.optimum else {
        return;
    };

    if flight.outcome != Outcome::Flying {
        return;
    }

    let mut behind = [optimum.trajectory[0].position; 2];
    for (states, section) in optimum.trajectory.windows(2).zip(&optimum.tube) {
        let color = if section.proven_safe { LIME } else { MAGENTA };
        let ahead = edges(section);
        let corners = [behind[0], behind[1], ahead[1], ahead[0]];
        let line = [states[0].position, states[1].position];

        area(painter, projection, corners, color.with_alpha(0.3));
        polyline(painter, projection, &line, 3.0, color);
        behind = ahead;
    }
}

/// The left and right edge of the tube at the end of `section`.
fn edges(section: &Section) -> [Vec2; 2] {
    [[section.x.lo, section.y], [section.x.hi, section.y]]
}
