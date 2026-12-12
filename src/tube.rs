//! Reachability analysis: is a trajectory still safe if the wind pushes the drone around?
//!
//! The drone flies the trajectory's controls blindly while an unknown wind accelerates it by up
//! to [`WIND`] on each axis, differently in every control period. The places it can end up in
//! form a tube around the trajectory that widens with time. Each section of the tube covers one
//! whole control period, not only its end, and is checked against every obstacle.
//!
//! Within a section, the drone and the pillars are sparse polynomial zonotopes that share one
//! dependent factor: the time `τ` in `[-1, 1]`. Their difference therefore compares both at the
//! same instant, instead of the whole sweep of one with the whole sweep of the other.
//!
//! The answer is one-sided: a section is either proven safe (up to floating-point rounding), or
//! nothing is known about it.

use nalgebra::{DMatrix, DVector};
use polyzonotope::{FactorId, Interval, Reduction, SparsePolyZonotope, Zonotope};

use crate::flight::DT;
use crate::world::{
    CORRIDOR_HALF_WIDTH, DRAG, DRONE_RADIUS, Drone, GATE_HALF_DEPTH, GATE_Y, PILLAR_RADIUS, Pillar,
    World, gate_half_gap,
};

/// The strongest wind, as an acceleration along each axis in m/s².
const WIND: f64 = 0.1;
/// The generators per dimension at which the error set is simplified (and grows a little).
const MAX_ORDER: f64 = 12.0;

/// The part of the tube the drone can be in during one control period.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Section {
    /// The range of lateral positions.
    pub x: Interval,
    /// Where the trajectory is along the corridor at the end of the period.
    pub y: f64,
    /// Whether no obstacle can touch the drone anywhere in this section.
    pub proven_safe: bool,
}

/// The tube around `trajectory`, whose states are one control period apart and start at `time`.
#[must_use]
pub fn around(world: &World, trajectory: &[Drone], time: f64) -> Vec<Section> {
    let clock = FactorId::fresh();
    let mut error = Zonotope::new(DVector::zeros(4), DMatrix::zeros(4, 0));
    let mut start = time;

    trajectory
        .windows(2)
        .map(|period| {
            error = gust(&error);
            let drone = reachable_positions(period[0], period[1], &error, clock);
            let section = section(world, &drone, period[1], start, clock);
            error = drift(&error);
            start += DT;

            section
        })
        .collect()
}

/// The deviations `[x, y, vx, vy]` from the trajectory after drag and wind changed the velocity
/// in a control period.
fn gust(error: &Zonotope) -> Zonotope {
    let keep = 1.0 - DRAG * DT;
    let damping = DMatrix::from_diagonal(&DVector::from_vec(vec![1.0, 1.0, keep, keep]));
    let push = WIND * DT;
    let wind = DMatrix::from_column_slice(4, 2, &[0.0, 0.0, push, 0.0, 0.0, 0.0, 0.0, push]);

    error
        .linear_map(&damping)
        .minkowski_sum(&Zonotope::new(DVector::zeros(4), wind))
        .reduce(MAX_ORDER, Reduction::Girard)
}

/// The deviations at the end of a control period: the velocity has moved the position.
fn drift(error: &Zonotope) -> Zonotope {
    let mut motion = DMatrix::identity(4, 4);
    motion[(0, 2)] = DT;
    motion[(1, 3)] = DT;

    error.linear_map(&motion)
}

/// Where the drone can be during the control period from `from` to `to`, as a function of the
/// factor `clock`: it moves at the velocity of `to`, give or take the velocity `error`.
fn reachable_positions(
    from: Drone,
    to: Drone,
    error: &Zonotope,
    clock: FactorId,
) -> SparsePolyZonotope {
    let half_step = to.velocity.map(|v| v * DT / 2.0);
    let center = [0, 1].map(|axis| from.position[axis] + half_step[axis]);
    let generators = error.generators();
    let position_error = generators.rows(0, 2);
    let velocity_error = generators.rows(2, 2) * (DT / 2.0);
    let count = generators.ncols();

    // The error halfway through the period, then what the velocity error adds until its ends.
    // The latter is a product with the clock; a generator of its own encloses it.
    let mut independent = DMatrix::zeros(2, 2 * count);
    independent
        .columns_mut(0, count)
        .copy_from(&(position_error + &velocity_error));
    independent
        .columns_mut(count, count)
        .copy_from(&velocity_error);

    SparsePolyZonotope::new(
        DVector::from_column_slice(&center),
        DMatrix::from_column_slice(2, 1, &half_step),
        independent,
        DMatrix::from_element(1, 1, 1),
        vec![clock],
    )
    .expect("every matrix has two rows, and the clock is the only factor")
}

/// Checks the positions `drone` of the control period that begins at `start` and ends in `to`.
fn section(
    world: &World,
    drone: &SparsePolyZonotope,
    to: Drone,
    start: f64,
    clock: FactorId,
) -> Section {
    let hull = drone.interval_hull();
    let (x, y) = (hull.0[0], hull.0[1]);
    let proven_safe = clears_walls(x, y, start + DT)
        && world
            .pillars
            .iter()
            .all(|pillar| clears_pillar(pillar, drone, start, clock));

    Section {
        x,
        y: to.position[1],
        proven_safe,
    }
}

/// Whether a drone anywhere in `x` and `y` stays clear of the corridor's sides and of the gate,
/// which only closes further until `end`.
fn clears_walls(x: Interval, y: Interval, end: f64) -> bool {
    let reach = GATE_HALF_DEPTH + DRONE_RADIUS;
    let beside_gate = y.hi < GATE_Y - reach || y.lo > GATE_Y + reach;
    let room = if beside_gate {
        CORRIDOR_HALF_WIDTH
    } else {
        gate_half_gap(end)
    };

    x.mag() + DRONE_RADIUS < room
}

/// Whether `drone` provably stays clear of `pillar` during the control period beginning at
/// `start`.
///
/// The offset from the pillar to the drone has to be longer than both radii. It is at least as
/// long as its component along any fixed direction, and the line between the centers is a good
/// one.
fn clears_pillar(pillar: &Pillar, drone: &SparsePolyZonotope, start: f64, clock: FactorId) -> bool {
    let offset = drone.exact_plus(&negated_positions(pillar, start, clock));
    let direction = offset.center().normalize();
    let distance = offset.linear_map(&DMatrix::from_row_slice(1, 2, direction.as_slice()));

    distance.interval_hull().0[0].lo > PILLAR_RADIUS + DRONE_RADIUS
}

/// Where `pillar` is during the control period beginning at `start`, mirrored at the origin, as
/// a function of the factor `clock`.
fn negated_positions(pillar: &Pillar, start: f64, clock: FactorId) -> SparsePolyZonotope {
    let sweep = pillar.motion_around(start + DT / 2.0, DT / 2.0);

    SparsePolyZonotope::new(
        -DVector::from_column_slice(&sweep.position),
        DMatrix::from_column_slice(2, 2, &[-sweep.linear, 0.0, -sweep.quadratic, 0.0]),
        DMatrix::from_column_slice(2, 1, &[sweep.remainder, 0.0]),
        DMatrix::from_row_slice(1, 2, &[1, 2]),
        vec![clock],
    )
    .expect("every matrix has two rows, and the clock is the only factor")
}

#[cfg(test)]
mod tests {
    use evolutionary_planning::{SplitMix64, uniform};

    use super::*;
    use crate::optimum::fastest_trajectory;
    use crate::world::Control;

    /// Flies `trajectory` through random wind and checks every section on the way.
    fn fly_through_wind(world: &World, trajectory: &[Drone], tube: &[Section], seed: u64) {
        let mut rng = SplitMix64::new(seed);
        let mut drone = trajectory[0];

        for (index, (period, section)) in trajectory.windows(2).zip(tube).enumerate() {
            let control: Control = std::array::from_fn(|axis| {
                let calm = (period[1].velocity[axis] - period[0].velocity[axis]) / DT
                    + DRAG * period[0].velocity[axis];
                // The first four seeds blow steadily toward each corner, the others at random.
                let gust = match seed {
                    0..4 => WIND * if seed >> axis & 1 == 0 { -1.0 } else { 1.0 },
                    _ => uniform(&mut rng, -WIND, WIND),
                };

                calm + gust
            });
            let next = drone.step(control, DT);

            for part in 0..=10 {
                let elapsed = DT * f64::from(part) / 10.0;
                let time = DT * f64::from(u32::try_from(index).unwrap()) + elapsed;
                let position =
                    [0, 1].map(|axis| drone.position[axis] + next.velocity[axis] * elapsed);

                assert!(section.x.contains(position[0], 1e-9), "period {index}");
                assert!(
                    !section.proven_safe || world.clearance(position, time) > 0.0,
                    "crash in proven period {index}"
                );
            }

            drone = next;
        }
    }

    #[test]
    fn tube_holds_every_windy_flight() {
        for seed in 0..10 {
            let world = World::random(&mut SplitMix64::new(seed));
            let trajectory =
                fastest_trajectory(&world, Drone::START, 0.0).expect("the course is passable");
            let tube = around(&world, &trajectory, 0.0);
            let proven = tube.iter().filter(|section| section.proven_safe).count();

            assert_eq!(tube.len(), trajectory.len() - 1);
            assert!(proven > 0, "the start is in the open");

            for wind in 0..20 {
                fly_through_wind(&world, &trajectory, &tube, wind);
            }
        }
    }

    #[test]
    fn crash_is_never_proven_safe() {
        // Straight through the middle of a pillar that stands still.
        let world = World {
            pillars: vec![Pillar::standing([0.0, 3.0])],
        };
        let trajectory: Vec<Drone> = (0..60)
            .scan(Drone::START, |drone, _| {
                *drone = drone.step([0.0, 5.0], DT);

                Some(*drone)
            })
            .collect();

        for section in around(&world, &trajectory, 0.0) {
            let touches = (section.y - 3.0).abs() < PILLAR_RADIUS + DRONE_RADIUS;

            assert!(!(touches && section.proven_safe), "{section:?}");
        }
    }
}
