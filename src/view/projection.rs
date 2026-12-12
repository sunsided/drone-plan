//! Draws lines and areas of the corridor plane over the 3D scene.

use game_toolkit::prelude::*;

use crate::view::{scale, scene, to_f32};
use crate::world::Vec2;

/// Everything here is drawn over the 3D scene and under the HUD.
const LAYER: Layer = Layer(0);

/// Maps the corridor plane at the drone's height to the screen.
#[derive(Debug)]
pub struct Projection {
    /// The 3D camera's view-projection matrix.
    matrix: Mat4,
    /// The size of the screen in pixels.
    pub size: [f32; 2],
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

/// Draws the connected line through `path`, adding its light to what is behind it. The
/// `thickness` is in design pixels, see [`scale`].
pub fn polyline(
    painter: &mut Painter<'_>,
    projection: &Projection,
    path: &[Vec2],
    thickness: f32,
    color: Color,
) {
    let thickness = thickness * scale(projection.size);

    for segment in path.windows(2) {
        let ends = projection
            .project(segment[0])
            .zip(projection.project(segment[1]));

        if let Some((a, b)) = ends {
            painter.line_ex(a, b, thickness, color, LAYER, BlendMode::Additive);
        }
    }
}

/// Fills the quadrilateral with the given `corners` in loop order, adding its light to what is
/// behind it.
pub fn area(painter: &mut Painter<'_>, projection: &Projection, corners: [Vec2; 4], color: Color) {
    let [a, b, c, d] = corners.map(|corner| projection.project(corner));

    if let (Some(a), Some(b), Some(c), Some(d)) = (a, b, c, d) {
        painter.quad_ex([a, b, c, d], color, LAYER, BlendMode::Additive);
    }
}
