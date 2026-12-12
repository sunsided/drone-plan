//! The hypothetical optimum: the fastest way through the gate for a drone that knows where
//! every obstacle will be, all the way to the goal.
//!
//! A real drone could not plan this, since it would have to see through the whole course and
//! into the future. It only serves as a yardstick for the planner that steers
//! ([`mppi`](crate::mppi)), which looks less than three seconds ahead.
//!
//! The search is A* over the drone's position, velocity and time, with the same dynamics and
//! crash test as the real flight. It is optimal for its motion primitives: full, no or reverse
//! acceleration on each axis, held for [`HOLD`] control periods. States that fall into the
//! same small cell at the same time count as one, which keeps the search finite but makes the
//! optimum approximate.

use std::hash::{Hash, Hasher};

use heuristic_search::{Limits, Successors, a_star, heuristic_fn};

use crate::flight::DT;
use crate::mppi::Control;
use crate::world::{ACCELERATION_LIMIT, DRONE_RADIUS, Drone, GATE_Y, World, gate_half_gap};

/// The number of control periods each motion primitive is held for.
const HOLD: u32 = 3;
/// The cost of one control period; large enough to leave room for [`STEERING_COST`].
const PERIOD_COST: u32 = 1000;
/// The cost of steering sideways for one control period. Decides between equally fast paths
/// in favor of the calmer one and is too small to buy any time.
const STEERING_COST: u32 = 10;
/// The edge length of the cells that merge similar positions, in meters.
const POSITION_CELL: f64 = 0.25;
/// The edge length of the cells that merge similar velocities, in meters per second.
const VELOCITY_CELL: f64 = 0.8;
/// Gives up after this many expansions (some 50 ms), so that a hard course cannot stall the
/// simulator for longer than about one control period.
const MAX_EXPANSIONS: u64 = 6_000;

/// A drone state at a number of control periods from now.
#[derive(Debug, Clone, Copy)]
struct Node {
    /// The state of the drone.
    drone: Drone,
    /// The control periods since the start of the search.
    periods: u32,
}

impl Node {
    /// What identifies the node: the time and the cell of its position and velocity.
    fn cell(&self) -> (u32, [i32; 4]) {
        let [x, y] = self.drone.position.map(|p| p / POSITION_CELL);
        let [vx, vy] = self.drone.velocity.map(|v| v / VELOCITY_CELL);

        #[expect(
            clippy::cast_possible_truncation,
            reason = "the corridor spans a few hundred cells"
        )]
        let cell = [x, y, vx, vy].map(|value| value.round() as i32);

        (self.periods, cell)
    }
}

impl PartialEq for Node {
    fn eq(&self, other: &Self) -> bool {
        self.cell() == other.cell()
    }
}

impl Eq for Node {}

impl Hash for Node {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.cell().hash(state);
    }
}

/// The motions a drone can make through `world`, starting at `time`.
struct Motions<'a> {
    /// The obstacle course.
    world: &'a World,
    /// The flight time at the start of the search.
    time: f64,
}

impl Motions<'_> {
    /// The node after holding `control`, or `None` if that crashes. Stops behind the gate.
    fn hold(&self, from: &Node, control: Control) -> Option<Node> {
        let mut node = *from;

        for _ in 0..HOLD {
            node.drone = node.drone.step(control, DT);
            node.periods += 1;

            let time = self.time + f64::from(node.periods) * DT;
            if self.world.clearance(node.drone.position, time) <= 0.0 {
                return None;
            }

            if node.drone.has_passed() {
                break;
            }
        }

        Some(node)
    }
}

impl Successors for Motions<'_> {
    type State = Node;
    type Action = Control;
    type Cost = u32;

    fn successors(&self, state: &Node, mut emit: impl FnMut(Control, Node, u32)) {
        const LEVELS: [f64; 3] = [0.0, -ACCELERATION_LIMIT, ACCELERATION_LIMIT];

        for forward in LEVELS {
            for sideways in LEVELS {
                let control = [sideways, forward];
                let Some(next) = self.hold(state, control) else {
                    continue;
                };
                let steering = if sideways == 0.0 { 0 } else { STEERING_COST };
                let periods = next.periods - state.periods;

                emit(control, next, periods * (PERIOD_COST + steering));
            }
        }
    }
}

/// The fastest trajectory of `drone` from `time` through the gate: its states from now on, one
/// per control period. `None` if there is none, or if the search gave up.
#[must_use]
pub fn fastest_trajectory(world: &World, drone: Drone, time: f64) -> Option<Vec<Drone>> {
    let motions = Motions { world, time };
    let start = Node { drone, periods: 0 };
    let goal = |node: &Node| node.drone.has_passed();
    let heuristic = heuristic_fn(|node: &Node| remaining_cost(node, time));
    let limits = Limits::expansions(MAX_EXPANSIONS);

    a_star(&motions, start, &goal, heuristic, limits)
        .into_solution()
        .map(|solution| replay(drone, &solution.actions))
}

/// The states of `drone` while it flies `controls`, each held for [`HOLD`] control periods, up
/// to the one behind the gate.
fn replay(mut drone: Drone, controls: &[Control]) -> Vec<Drone> {
    let mut states = vec![drone];

    for &control in controls {
        for _ in 0..HOLD {
            if drone.has_passed() {
                break;
            }

            drone = drone.step(control, DT);
            states.push(drone);
        }
    }

    states
}

/// What it costs at least to get from `node` through the gate: full throttle, no obstacles.
/// `None` if the gate has closed in on the drone's size by the time it could get there.
/// `start` is the flight time at the start of the search.
fn remaining_cost(node: &Node, start: f64) -> Option<u32> {
    let before_gate = node.drone.position[1] < GATE_Y;
    let to_gate = full_throttle_periods(node.drone, |drone| drone.position[1] >= GATE_Y);
    let arrival = start + f64::from(node.periods + to_gate) * DT;

    if before_gate && gate_half_gap(arrival) <= DRONE_RADIUS {
        return None;
    }

    Some(PERIOD_COST * full_throttle_periods(node.drone, Drone::has_passed))
}

/// The number of control periods until `drone` has `arrived` if it accelerates forward all the
/// time.
fn full_throttle_periods(mut drone: Drone, arrived: impl Fn(Drone) -> bool) -> u32 {
    let mut periods = 0;

    while !arrived(drone) {
        drone = drone.step([0.0, ACCELERATION_LIMIT], DT);
        periods += 1;
    }

    periods
}

#[cfg(test)]
mod tests {
    use evolutionary_planning::SplitMix64;

    use super::*;
    use crate::world::GATE_SHUT_TIME;

    #[test]
    fn trajectory_is_flyable_and_passes_the_gate() {
        for seed in 0..10 {
            let world = World::random(&mut SplitMix64::new(seed));
            let trajectory =
                fastest_trajectory(&world, Drone::START, 0.0).expect("the course is passable");
            let mut time = 0.0;

            for state in &trajectory[1..] {
                time += DT;
                assert!(world.clearance(state.position, time) > 0.0, "seed {seed}");
            }

            assert!(trajectory.last().is_some_and(|state| state.has_passed()));
        }
    }

    #[test]
    fn empty_course_is_flown_at_full_throttle() {
        let world = World {
            pillars: Vec::new(),
        };
        let trajectory = fastest_trajectory(&world, Drone::START, 0.0).expect("nothing in the way");
        let periods = full_throttle_periods(Drone::START, Drone::has_passed);

        assert_eq!(trajectory.len() - 1, usize::try_from(periods).unwrap());
    }

    #[test]
    fn no_trajectory_once_the_gate_is_out_of_reach() {
        let world = World {
            pillars: Vec::new(),
        };

        assert_eq!(
            fastest_trajectory(&world, Drone::START, GATE_SHUT_TIME - 5.0),
            None
        );
    }
}
