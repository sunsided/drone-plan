//! Draws the simulated futures, the plan and the drone's trail as lines over the scene.

use game_toolkit::prelude::*;

use crate::flight::{Flight, Outcome};
use crate::view::{CYAN, Moment, ORANGE, scene, to_f32};
use crate::world::Vec2;

/// The futures are drawn over the 3D scene and under the HUD.
const LAYER: Layer = Layer(0);
/// Only every n-th future is drawn; more only saturates the glow.
const DRAW_EVERY: usize = 4;

/// Maps the corridor plane at the drone's height to the screen.
#[derive(Debug)]
pub struct Projection {
    /// The 3D camera's view-projection matrix.
    matrix: Mat4,
    /// The size of the screen in pixels.
    size: [f32; 2],
}

impl Projection {
    /// The projection of the current 3D camera.
    pub fn new(gfx: &Graphics) -> Self {
        let (width, height) = gfx.size();

        Self {
            matrix: gfx.camera3d.view_proj(),
            size: [to_f32(width), to_f32(height)],
        }
    }

    /// The pixel that shows `position`, or `None` if it lies behind the camera.
    fn project(&self, position: Vec2) -> Option<[f32; 2]> {
        let point = scene::at_flight_height(position);
        let clip = |row: usize| {
            let offset = self.matrix[3][row];

            (0..3).fold(offset, |sum, axis| {
                sum + self.matrix[axis][row] * point[axis]
            })
        };
        let depth = clip(3);

        (depth > 0.1).then(|| {
            [
                (0.5 + 0.5 * clip(0) / depth) * self.size[0],
                (0.5 - 0.5 * clip(1) / depth) * self.size[1],
            ]
        })
    }
}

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

/// Draws the connected line through `path`, adding its light to what is behind it.
fn polyline(
    painter: &mut Painter<'_>,
    projection: &Projection,
    path: &[Vec2],
    thickness: f32,
    color: Color,
) {
    for segment in path.windows(2) {
        let ends = projection
            .project(segment[0])
            .zip(projection.project(segment[1]));

        if let Some((a, b)) = ends {
            painter.line_ex(a, b, thickness, color, LAYER, BlendMode::Additive);
        }
    }
}
