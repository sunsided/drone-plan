//! One attempt to reach the gate: the closed loop of planning and flying.
//!
//! ```mermaid
//! graph LR
//!     state[drone state] --> replan[replan over 1,000 futures]
//!     replan --> fly[fly the first control for one period]
//!     fly --> judge[crashed, passed or shut out?]
//!     judge -->|still flying| state
//! ```

use evolutionary_planning::SplitMix64;

use crate::mppi::{Config, Control, Mppi};
use crate::optimum::fastest_trajectory;
use crate::tube::{self, Section};
use crate::world::{ACCELERATION_LIMIT, Drone, GATE_SHUT_TIME, GATE_Y, Vec2, World, distance};

/// The control period in seconds, which is also the integration step. 1,000 futures at 15 Hz
/// are 15,000 simulated flights per second.
pub const DT: f64 = 1.0 / 15.0;
/// The number of futures simulated per control period.
const FUTURES: usize = 1000;
/// The point the drone is drawn to, a little behind the gate.
const TARGET: Vec2 = [0.0, GATE_Y + 2.0];
/// The cost of a crash, far above what any detour costs.
const CRASH_COST: f64 = 1000.0;
/// The extra cost for each step a crash cuts off, so that a later crash is the lesser evil.
const CRASH_STEP_COST: f64 = 50.0;
/// Flying closer to an obstacle than this, in meters, costs extra.
const COMFORT_DISTANCE: f64 = 0.5;
/// The cost per step of touching an obstacle; falls to zero at [`COMFORT_DISTANCE`].
const DISCOMFORT_COST: f64 = 40.0;

/// How a flight stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// Still on the way.
    Flying,
    /// Through the gate in time.
    Passed,
    /// Hit a pillar, the corridor or the gate.
    Crashed,
    /// The gate shut first.
    ShutOut,
}

/// One simulated flight into the future.
#[derive(Debug, Clone, PartialEq)]
pub struct Future {
    /// The positions from the current one on, one per control period. Ends early at a crash
    /// or behind the gate. Never empty.
    pub path: Vec<Vec2>,
    /// Whether it ends in a crash.
    pub crashes: bool,
    /// What the planner minimizes: mostly the distance to the gate, summed over the steps.
    cost: f64,
}

/// The hypothetical optimum from one moment of the flight on. It does not steer the drone.
#[derive(Debug, Clone, PartialEq)]
pub struct Optimum {
    /// The fastest trajectory through the gate, one state per control period.
    pub trajectory: Vec<Drone>,
    /// Where the drone could end up around it in the wind, one section per control period.
    pub tube: Vec<Section>,
    /// The flight time at which it passes the gate.
    pub arrival: f64,
}

impl Optimum {
    /// The optimum for `drone` at `time`, or `None` if the gate is out of reach.
    fn find(world: &World, drone: Drone, time: f64) -> Option<Self> {
        let trajectory = fastest_trajectory(world, drone, time)?;
        let tube = tube::around(world, &trajectory, time);
        let arrival = tube.iter().fold(time, |arrival, _| arrival + DT);

        Some(Self {
            trajectory,
            tube,
            arrival,
        })
    }

    /// The share of the trajectory that is proven safe in the wind, in `[0, 1]`.
    #[must_use]
    pub fn proven_share(&self) -> f64 {
        let count = |sections: usize| f64::from(u32::try_from(sections).unwrap_or(u32::MAX));
        let proven = self.tube.iter().filter(|section| section.proven_safe);

        count(proven.count()) / count(self.tube.len())
    }
}

/// A drone on its way through a random course.
#[derive(Debug, Clone)]
pub struct Flight {
    /// The obstacle course.
    pub world: World,
    /// The drone now.
    pub drone: Drone,
    /// Seconds since the start.
    pub time: f64,
    /// Whether the flight is over, and how it ended.
    pub outcome: Outcome,
    /// What the planner simulated in the last control period.
    pub futures: Vec<Future>,
    /// Where the plan of the last control period leads.
    pub planned: Vec<Vec2>,
    /// The hypothetical optimum from the start of the last control period on.
    pub optimum: Option<Optimum>,
    /// When the optimum from the very start would have passed the gate.
    pub best_arrival: Option<f64>,
    /// Every position so far, one per control period. Never empty.
    pub trail: Vec<Vec2>,
    /// Plans the controls.
    planner: Mppi,
    /// Feeds the planner's noise.
    rng: SplitMix64,
}

impl Flight {
    /// A drone at the start of the course generated from `seed`.
    #[must_use]
    pub fn new(seed: u64) -> Self {
        let mut rng = SplitMix64::new(seed);
        let world = World::random(&mut rng);
        let optimum = Optimum::find(&world, Drone::START, 0.0);

        Self {
            world,
            drone: Drone::START,
            time: 0.0,
            outcome: Outcome::Flying,
            futures: Vec::new(),
            planned: Vec::new(),
            best_arrival: optimum.as_ref().map(|optimum| optimum.arrival),
            optimum,
            trail: vec![Drone::START.position],
            planner: Mppi::new(Config {
                steps: 40,
                samples: FUTURES,
                lambda: 8.0,
                sigma: 4.0,
                smoothness: 0.8,
                limit: ACCELERATION_LIMIT,
            }),
            rng,
        }
    }

    /// Plans and flies one control period. Does nothing once the flight is over.
    pub fn step(&mut self) {
        if self.outcome != Outcome::Flying {
            return;
        }

        self.optimum = Optimum::find(&self.world, self.drone, self.time);
        let control = self.plan();
        self.drone = self.drone.step(control, DT);
        self.time += DT;
        self.trail.push(self.drone.position);
        self.outcome = self.judge();
    }

    /// The number of futures of the last control period that crash.
    #[must_use]
    pub fn crashing_futures(&self) -> usize {
        self.futures.iter().filter(|future| future.crashes).count()
    }

    /// Replans from the current state and returns the control to fly now.
    fn plan(&mut self) -> Control {
        let (world, drone, time) = (&self.world, self.drone, self.time);
        let futures = &mut self.futures;
        futures.clear();

        let mut objective = |controls: &[Control]| {
            let future = simulate(world, drone, time, controls);
            let cost = future.cost;
            futures.push(future);

            cost
        };
        let plan = self.planner.replan(&mut objective, &mut self.rng);
        self.planned = simulate(world, drone, time, plan).path;

        plan[0]
    }

    /// The outcome after the latest move.
    fn judge(&self) -> Outcome {
        if self.world.clearance(self.drone.position, self.time) <= 0.0 {
            Outcome::Crashed
        } else if self.drone.has_passed() {
            Outcome::Passed
        } else if self.time >= GATE_SHUT_TIME {
            Outcome::ShutOut
        } else {
            Outcome::Flying
        }
    }
}

/// Flies `controls` from `drone` at `time`, with every obstacle where it will be by then.
fn simulate(world: &World, mut drone: Drone, mut time: f64, controls: &[Control]) -> Future {
    let mut path = Vec::with_capacity(controls.len() + 1);
    path.push(drone.position);
    let mut cost = 0.0;

    for &control in controls {
        drone = drone.step(control, DT);
        time += DT;
        path.push(drone.position);

        let clearance = world.clearance(drone.position, time);
        if clearance <= 0.0 {
            cost += crash_cost(controls.len() + 1 - path.len());

            return Future {
                path,
                crashes: true,
                cost,
            };
        }

        if drone.has_passed() {
            break;
        }

        cost += distance(drone.position, TARGET) + discomfort(clearance);
    }

    Future {
        path,
        crashes: false,
        cost,
    }
}

/// The cost of a crash with `steps_left` steps of the plan still to go.
fn crash_cost(steps_left: usize) -> f64 {
    #[expect(clippy::cast_precision_loss, reason = "plans have a few dozen steps")]
    let steps_left = steps_left as f64;

    CRASH_COST + CRASH_STEP_COST * steps_left
}

/// The cost of passing an obstacle at the given positive `clearance`.
fn discomfort(clearance: f64) -> f64 {
    DISCOMFORT_COST * (1.0 - clearance / COMFORT_DISTANCE).max(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Flies the course of `seed` to its end.
    fn fly(seed: u64) -> Flight {
        let mut flight = Flight::new(seed);

        while flight.outcome == Outcome::Flying {
            flight.step();
        }

        flight
    }

    #[test]
    fn passes_the_gate_on_random_courses() {
        for seed in 0..10 {
            let flight = fly(seed);

            assert_eq!(flight.outcome, Outcome::Passed, "seed {seed}");
        }
    }

    #[test]
    fn optimum_stays_flyable_at_every_replan() {
        for seed in 0..2 {
            let mut flight = Flight::new(seed);

            while flight.outcome == Outcome::Flying {
                let start = flight.time;
                flight.step();

                let optimum = flight.optimum.as_ref().expect("the gate is in reach");
                let mut time = start;
                for state in &optimum.trajectory[1..] {
                    time += DT;
                    assert!(flight.world.clearance(state.position, time) > 0.0);
                }
            }
        }
    }

    #[test]
    fn futures_see_obstacles_where_they_will_be() {
        // Hovering in the gate is fine at first and fatal once the walls arrive.
        let world = World {
            pillars: Vec::new(),
        };
        let hovering = Drone {
            position: [0.0, GATE_Y],
            velocity: [0.0, 0.0],
        };

        assert!(world.clearance(hovering.position, 9.0) > 0.0);
        assert!(simulate(&world, hovering, 9.0, &[[0.0; 2]; 30]).crashes);
        assert!(!simulate(&world, hovering, 0.0, &[[0.0; 2]; 30]).crashes);
    }
}
