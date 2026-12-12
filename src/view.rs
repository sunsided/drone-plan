//! Draws a [`Flight`]: the course in 3D, the futures as glowing lines over it, and the HUD.

mod futures;
mod hud;
mod mesh;
mod optimum;
mod projection;
mod scene;

use game_toolkit::prelude::*;

use crate::flight::{DT, Flight, Outcome};
use crate::view::projection::Projection;
use crate::view::scene::Scene;
use crate::world::{Drone, Vec2};

/// The blueprint blue behind everything.
const BACKGROUND: Color = Color::hex(0x0b_2a5c);
/// Safe futures, the corridor and the gate.
const CYAN: Color = Color::hex(0x35_d0ff);
/// Pillars and crashing futures.
const ORANGE: Color = Color::hex(0xff_8a2b);

/// The hypothetical optimum and the parts of it that are proven safe.
const LIME: Color = Color::hex(0x9d_ff5a);
/// The parts of the optimum that could not be proven safe.
const MAGENTA: Color = Color::hex(0xff_3fc8);

/// The screen size in pixels that text and lines are dimensioned for.
const DESIGN_SIZE: [f32; 2] = [720.0, 1000.0];

/// How much larger than designed to draw text and lines so they suit a screen of this size.
fn scale([width, height]: [f32; 2]) -> f32 {
    (width / DESIGN_SIZE[0]).min(height / DESIGN_SIZE[1])
}

/// The moment to draw, between the last two control periods.
#[derive(Debug, Clone, Copy)]
struct Moment {
    /// The interpolated position of the drone.
    drone: Vec2,
    /// The interpolated flight time in seconds.
    time: f64,
}

impl Moment {
    /// The moment at the fraction `alpha` of the control period `flight` completed last.
    /// Finished flights stand still at their end.
    fn new(flight: &Flight, alpha: f64) -> Self {
        let now = flight.drone.position;
        let [.., previous, _] = flight.trail.as_slice() else {
            return Self {
                drone: now,
                time: flight.time,
            };
        };
        let alpha = match flight.outcome {
            Outcome::Flying => alpha,
            _ => 1.0,
        };

        Self {
            drone: std::array::from_fn(|axis| {
                previous[axis] + (now[axis] - previous[axis]) * alpha
            }),
            time: flight.time - DT * (1.0 - alpha),
        }
    }
}

/// The renderer.
#[derive(Debug)]
pub struct View {
    /// The 3D part.
    scene: Scene,
}

impl View {
    /// Uploads the meshes and points the camera at the start.
    pub fn new(gfx: &mut Graphics) -> Self {
        gfx.camera3d.design_aspect = Some(DESIGN_SIZE[0] / DESIGN_SIZE[1]);
        scene::follow(&mut gfx.camera3d, Drone::START.position);

        Self {
            scene: Scene::new(gfx),
        }
    }

    /// Draws `flight` at the fraction `alpha` of its last control period.
    pub fn draw(&self, gfx: &mut Graphics, frame: &mut Frame, flight: &Flight, alpha: f64) {
        let moment = Moment::new(flight, alpha);
        // The toolkit uploads the 3D camera at the start of a frame, so moving it here takes
        // effect in the next one. The overlay has to use the camera this frame's meshes get.
        let projection = Projection::new(gfx);
        scene::follow(&mut gfx.camera3d, moment.drone);

        let mut painter = frame.painter(gfx);
        painter.clear(BACKGROUND);
        self.scene.draw(&mut painter, &flight.world, moment);
        optimum::draw(&mut painter, &projection, flight);
        futures::draw(&mut painter, &projection, flight, moment);
        hud::draw(&mut painter, projection.size, flight, moment);
    }
}

/// Converts a simulation or pixel value for drawing.
#[expect(
    clippy::cast_possible_truncation,
    reason = "f32 precision is plenty for drawing a 50 m corridor"
)]
fn to_f32(value: impl Into<f64>) -> f32 {
    value.into() as f32
}
