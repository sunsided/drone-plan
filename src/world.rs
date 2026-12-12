//! The obstacle course and the drone's dynamics, as pure functions of state and time.
//!
//! The corridor runs along `y` from the start at `0` to the gate at [`GATE_Y`]; `x` is the
//! lateral axis with the center line at `0`. Units are meters and seconds. Everything that
//! moves has a closed-form position at any time, so the planner can look into the future with
//! the same code that decides the real flight.

use evolutionary_planning::uniform;
use rand_core::Rng;

/// A position, velocity or direction in the corridor plane: `[x, y]`.
pub type Vec2 = [f64; 2];
/// An acceleration command along both axes: `[x, y]`.
pub type Control = [f64; 2];

/// Half the width of the corridor.
pub const CORRIDOR_HALF_WIDTH: f64 = 6.0;
/// Where the gate stands along the corridor.
pub const GATE_Y: f64 = 44.0;
/// Half the thickness of the gate walls.
pub const GATE_HALF_DEPTH: f64 = 0.3;
/// Half the gap between the gate walls at time zero.
const GATE_HALF_GAP: f64 = 3.0;
/// When the gap between the gate walls reaches zero.
pub const GATE_SHUT_TIME: f64 = 12.5;
/// The radius of every pillar.
pub const PILLAR_RADIUS: f64 = 1.3;
/// The radius of the drone's collision disc, rotors included.
pub const DRONE_RADIUS: f64 = 0.4;
/// The strongest acceleration the drone can command along each axis.
pub const ACCELERATION_LIMIT: f64 = 7.0;
/// Aerodynamic drag: the deceleration per unit of speed.
pub const DRAG: f64 = 1.2;
/// The spacing of the pillar rows along the corridor.
const ROW_SPACING: f64 = 6.0;
/// The number of pillar rows.
const ROWS: u32 = 6;

/// The drone's motion state: a point mass steered by acceleration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Drone {
    /// The center of the drone.
    pub position: Vec2,
    /// Its velocity.
    pub velocity: Vec2,
}

impl Drone {
    /// The drone at rest at the start of the corridor.
    pub const START: Self = Self {
        position: [0.0, 0.0],
        velocity: [0.0, 0.0],
    };

    /// The state after accelerating by `control` for `dt` seconds (semi-implicit Euler).
    #[must_use]
    pub fn step(self, control: Control, dt: f64) -> Self {
        let velocity: Vec2 = std::array::from_fn(|axis| {
            let v = self.velocity[axis];

            v + (control[axis] - DRAG * v) * dt
        });
        let position = std::array::from_fn(|axis| self.position[axis] + velocity[axis] * dt);

        Self { position, velocity }
    }

    /// Whether the drone is entirely behind the gate.
    #[must_use]
    pub fn has_passed(self) -> bool {
        self.position[1] > GATE_Y + GATE_HALF_DEPTH + DRONE_RADIUS
    }
}

/// A pillar that slides back and forth on a lateral rail.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pillar {
    /// The position of the rail along the corridor.
    pub y: f64,
    /// The middle of the rail.
    pub center: f64,
    /// How far the pillar moves to either side of [`Pillar::center`].
    pub amplitude: f64,
    /// The angular frequency of the motion in radians per second.
    frequency: f64,
    /// The phase of the motion at time zero, in radians.
    phase: f64,
}

impl Pillar {
    /// A pillar that does not move.
    #[cfg(test)]
    pub fn standing([x, y]: Vec2) -> Self {
        Self {
            y,
            center: x,
            amplitude: 0.0,
            frequency: 0.0,
            phase: 0.0,
        }
    }

    /// Where the center of the pillar is at `time`.
    #[must_use]
    pub fn position(&self, time: f64) -> Vec2 {
        let offset = self.amplitude * (self.frequency * time + self.phase).sin();

        [self.center + offset, self.y]
    }

    /// The motion within `half_width` seconds of `time`, as a polynomial.
    #[must_use]
    pub fn motion_around(&self, time: f64, half_width: f64) -> Sweep {
        let (sin, cos) = (self.frequency * time + self.phase).sin_cos();
        let angle = self.frequency * half_width;

        Sweep {
            position: self.position(time),
            linear: self.amplitude * angle * cos,
            quadratic: -self.amplitude * angle * angle * sin / 2.0,
            remainder: self.amplitude * angle.powi(3) / 6.0,
        }
    }
}

/// The lateral motion of a pillar during a short interval, as its second-order Taylor polynomial
/// in the normalized time `τ` in `[-1, 1]`: `x(τ) = position + linear τ + quadratic τ²`, off by
/// at most `remainder`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sweep {
    /// The position in the middle of the interval.
    pub position: Vec2,
    /// The coefficient of `τ`.
    pub linear: f64,
    /// The coefficient of `τ²`.
    pub quadratic: f64,
    /// The bound on the error (Lagrange remainder).
    pub remainder: f64,
}

/// The obstacle course: moving pillars in front of the closing gate.
#[derive(Debug, Clone, PartialEq)]
pub struct World {
    /// All pillars, in order along the corridor.
    pub pillars: Vec<Pillar>,
}

impl World {
    /// A random course: rows of two pillars alternate with single ones that sweep most of the
    /// corridor.
    #[must_use]
    pub fn random<R: Rng + ?Sized>(rng: &mut R) -> Self {
        let mut pillars = Vec::new();

        for row in 1..=ROWS {
            let y = f64::from(row) * ROW_SPACING;
            let (centers, amplitude): (&[f64], f64) = match row % 2 {
                1 => (&[-3.0, 3.0], 1.4),
                _ => (&[0.0], 3.6),
            };
            let frequency = uniform(rng, 0.6, 1.3);
            let phase = uniform(rng, 0.0, std::f64::consts::TAU);

            pillars.extend(centers.iter().map(|&center| Pillar {
                y,
                center,
                amplitude,
                frequency,
                phase,
            }));
        }

        Self { pillars }
    }

    /// The free distance between a drone at `position` and the nearest obstacle at `time`;
    /// zero or less is a crash.
    #[must_use]
    pub fn clearance(&self, position: Vec2, time: f64) -> f64 {
        let sides = CORRIDOR_HALF_WIDTH - position[0].abs();
        let walls = sides.min(gate_distance(position, time));
        let nearest = self.pillars.iter().fold(walls, |nearest, pillar| {
            // The planners spend most of their time here, and most pillars are rows away.
            if (position[1] - pillar.y).abs() - PILLAR_RADIUS >= nearest {
                return nearest;
            }

            nearest.min(distance(position, pillar.position(time)) - PILLAR_RADIUS)
        });

        nearest - DRONE_RADIUS
    }
}

/// Half the gap between the gate walls at `time`; zero once the gate has shut.
#[must_use]
pub fn gate_half_gap(time: f64) -> f64 {
    GATE_HALF_GAP * (1.0 - time / GATE_SHUT_TIME).clamp(0.0, 1.0)
}

/// The distance between two points.
#[must_use]
pub fn distance(a: Vec2, b: Vec2) -> f64 {
    length(a[0] - b[0], a[1] - b[1])
}

/// The length of the vector `(x, y)`.
///
/// `f64::hypot` guards against overflow in software on the web, which took up most of the
/// planning time there. The corridor is far too short to need that.
#[expect(clippy::imprecise_flops, reason = "`hypot` is too slow on the web")]
fn length(x: f64, y: f64) -> f64 {
    (x * x + y * y).sqrt()
}

/// The distance from `position` to the nearer gate wall at `time`; zero inside a wall.
fn gate_distance(position: Vec2, time: f64) -> f64 {
    let beside = (gate_half_gap(time) - position[0].abs()).max(0.0);
    let before = ((position[1] - GATE_Y).abs() - GATE_HALF_DEPTH).max(0.0);

    length(beside, before)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A course without pillars.
    const EMPTY: World = World {
        pillars: Vec::new(),
    };

    #[test]
    fn gate_lets_the_drone_through_only_while_open() {
        assert!(EMPTY.clearance([0.0, GATE_Y], 0.0) > 0.0);
        assert!(EMPTY.clearance([GATE_HALF_GAP, GATE_Y], 0.0) <= 0.0);
        assert!(EMPTY.clearance([0.0, GATE_Y], GATE_SHUT_TIME) <= 0.0);
        assert!(EMPTY.clearance([0.0, GATE_Y - 2.0], GATE_SHUT_TIME) > 0.0);
    }

    #[test]
    fn clearance_follows_moving_pillars() {
        let pillar = Pillar {
            y: 10.0,
            center: 0.0,
            amplitude: 4.0,
            frequency: std::f64::consts::FRAC_PI_2,
            phase: 0.0,
        };
        let world = World {
            pillars: vec![pillar],
        };

        assert!(world.clearance([0.0, 10.0], 0.0) <= 0.0);
        assert!(world.clearance([0.0, 10.0], 1.0) > 0.0);
        assert!(world.clearance([4.0, 10.0], 1.0) <= 0.0);
    }
}
