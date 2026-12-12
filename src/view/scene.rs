//! The 3D part of the view: floor grid, rails, pillars, gate and drone.
//!
//! The corridor's `x` stays `x`, its forward axis `y` becomes `-z`, and `y` points up.

use game_toolkit::prelude::*;

use crate::view::{CYAN, Moment, ORANGE, mesh, to_f32};
use crate::world::{
    CORRIDOR_HALF_WIDTH, DRONE_RADIUS, GATE_HALF_DEPTH, GATE_Y, PILLAR_RADIUS, Pillar, Vec2, World,
    gate_half_gap,
};

/// How high the drone flies, in meters.
const FLIGHT_HEIGHT: f64 = 1.0;
/// The height of the pillars.
const PILLAR_HEIGHT: f64 = 2.2;
/// The height of the gate walls.
const GATE_HEIGHT: f64 = 3.0;
/// The width of grid lines and rails.
const LINE_WIDTH: f64 = 0.05;
/// The spacing of the floor grid.
const GRID_SPACING: u32 = 2;
/// How far the floor reaches behind the gate and behind the start.
const FLOOR_MARGIN: f64 = 12.0;
/// The floor grid lines.
const GRID: Color = Color::hex(0x1f_4a86);
/// The drone's body and arms.
const BODY: Color = Color::hex(0xf0_f6ff);

/// The uploaded unit meshes.
#[derive(Debug)]
pub struct Scene {
    /// See [`mesh::cube`].
    cube: MeshId,
    /// See [`mesh::cylinder`].
    cylinder: MeshId,
}

impl Scene {
    /// Uploads the meshes.
    pub fn new(gfx: &mut Graphics) -> Self {
        let (cube_vertices, cube_indices) = mesh::cube();
        let (cylinder_vertices, cylinder_indices) = mesh::cylinder();

        Self {
            cube: gfx.create_mesh(&cube_vertices, &cube_indices),
            cylinder: gfx.create_mesh(&cylinder_vertices, &cylinder_indices),
        }
    }

    /// Draws the whole scene at `moment`.
    pub fn draw(&self, painter: &mut Painter<'_>, world: &World, moment: Moment) {
        self.draw_floor(painter);

        for pillar in &world.pillars {
            self.draw_pillar(painter, pillar, moment.time);
        }

        self.draw_gate(painter, moment.time);
        self.draw_drone(painter, moment.drone);
    }

    /// Draws the grid and the corridor's edges.
    fn draw_floor(&self, painter: &mut Painter<'_>) {
        let length = GATE_Y + 2.0 * FLOOR_MARGIN;
        let middle = GATE_Y / 2.0;

        for x in lines(-CORRIDOR_HALF_WIDTH, CORRIDOR_HALF_WIDTH) {
            self.block(painter, [x, 0.0, middle], [LINE_WIDTH, 0.01, length], GRID);
        }

        for y in lines(-FLOOR_MARGIN, GATE_Y + FLOOR_MARGIN) {
            let width = 2.0 * CORRIDOR_HALF_WIDTH;

            self.block(painter, [0.0, 0.0, y], [width, 0.01, LINE_WIDTH], GRID);
        }

        for side in [-1.0, 1.0] {
            let x = side * CORRIDOR_HALF_WIDTH;

            self.block(painter, [x, 0.2, middle], [0.1, 0.4, length], CYAN);
        }
    }

    /// Draws a pillar where it is at `time`, and the rail it slides on.
    fn draw_pillar(&self, painter: &mut Painter<'_>, pillar: &Pillar, time: f64) {
        let [x, y] = pillar.position(time);
        let rail = [2.0 * pillar.amplitude, 0.02, 1.5 * LINE_WIDTH];

        self.block(painter, [pillar.center, 0.02, y], rail, ORANGE);
        self.disc(painter, [x, 0.0, y], [PILLAR_RADIUS, PILLAR_HEIGHT], ORANGE);
    }

    /// Draws both gate walls, which close in from the sides.
    fn draw_gate(&self, painter: &mut Painter<'_>, time: f64) {
        let gap = gate_half_gap(time);
        let width = CORRIDOR_HALF_WIDTH - gap;

        for side in [-1.0, 1.0] {
            let center = [side * (gap + width / 2.0), GATE_HEIGHT / 2.0, GATE_Y];

            self.block(
                painter,
                center,
                [width, GATE_HEIGHT, 2.0 * GATE_HALF_DEPTH],
                CYAN,
            );
        }
    }

    /// Draws the drone: a body, two crossed arms, and cyan front and orange rear rotors.
    fn draw_drone(&self, painter: &mut Painter<'_>, [x, y]: Vec2) {
        let rotor = DRONE_RADIUS * 0.45;
        let offset = DRONE_RADIUS - rotor / 2.0;

        self.disc(painter, [x, FLIGHT_HEIGHT - 0.05, y], [0.16, 0.18], BODY);

        for (side, front) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
            let hub = [x + side * offset, FLIGHT_HEIGHT + 0.05, y + front * offset];
            let color = if front > 0.0 { CYAN } else { ORANGE };
            let arm = [x + side * offset / 2.0, FLIGHT_HEIGHT, y + front * offset];

            self.disc(painter, hub, [rotor, 0.03], color);
            self.block(painter, arm, [offset, 0.04, 0.05], BODY);
        }

        self.block(
            painter,
            [x, FLIGHT_HEIGHT, y],
            [0.06, 0.05, 2.0 * offset],
            BODY,
        );
    }

    /// Draws a box given its center `[x, height, y]` and its size along the same axes.
    fn block(&self, painter: &mut Painter<'_>, center: [f64; 3], size: [f64; 3], color: Color) {
        painter.mesh(self.cube, placed(center, size), color);
    }

    /// Draws an upright cylinder standing on `base`, given its `[radius, height]`.
    fn disc(
        &self,
        painter: &mut Painter<'_>,
        base: [f64; 3],
        [radius, height]: [f64; 2],
        color: Color,
    ) {
        painter.mesh(self.cylinder, placed(base, [radius, height, radius]), color);
    }
}

/// Points `camera` at the drone and the course ahead of it, from above and behind.
pub fn follow(camera: &mut Camera3D, [x, y]: Vec2) {
    camera.eye = [0.5 * x, 9.0, 7.5 - y].map(to_f32);
    camera.target = [0.6 * x, 0.0, -6.5 - y].map(to_f32);
}

/// Where a point of the corridor plane lies in 3D at the drone's height.
pub fn at_flight_height([x, y]: Vec2) -> [f32; 3] {
    [x, FLIGHT_HEIGHT, -y].map(to_f32)
}

/// The model matrix that scales a unit mesh to `size` and moves it to `[x, height, y]`.
fn placed([x, height, y]: [f64; 3], size: [f64; 3]) -> Mat4 {
    transform::mul(
        &transform::translation([x, height, -y].map(to_f32)),
        &transform::scale(size.map(to_f32)),
    )
}

/// The positions of the grid lines from `from` to `to`.
fn lines(from: f64, to: f64) -> impl Iterator<Item = f64> {
    (0..)
        .map(move |line: u32| from + f64::from(line * GRID_SPACING))
        .take_while(move |position| *position <= to)
}
