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
use evolutionary_planning::mppi::{Config, Mppi};

use crate::optimum::fastest_trajectory;
use crate::tube::{self, Section};
use crate::world::{
    ACCELERATION_LIMIT, Control, Drone, GATE_SHUT_TIME, GATE_Y, Vec2, World, distance,
};

/// The control period in seconds, which is also the integration step. 1,000 futures at 15 Hz
/// are 15,000 simulated flights per second.
pub const DT: f64 = 1.0 / 15.0;
/// The number of futures simulated per control period.
pub const FUTURES: usize = 1000;
/// How much of the acceleration carries over to the next control period, in `[0, 1)`.
///
/// The planner's noise is independent in every period and would mostly cancel itself out.
/// Feeding it through this filter turns it into swerves that last long enough to lead somewhere.
const CARRY_OVER: f64 = 0.8;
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
    /// Plans the inputs that [`accelerations`] turns into controls.
    planner: Mppi,
    /// The planner's inputs to try out in the current control period, empty between two.
    candidates: Vec<Vec<f64>>,
    /// The control flown in the last control period.
    control: Control,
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
                sigma: vec![3.0; 2],
                // Found by trial: at 1, the drone often stalls in front of the open gate, and
                // small values price the throttle itself and slow it down.
                persistence: 0.9,
                exploration: 0.0,
                ..Config::default()
            }),
            candidates: Vec::new(),
            control: [0.0; 2],
            rng,
        }
    }

    /// Plans and flies one control period. Does nothing once the flight is over.
    #[cfg(any(not(target_arch = "wasm32"), test))]
    pub fn step(&mut self) {
        while self.outcome == Outcome::Flying && !self.advance(FUTURES) {}
    }

    /// Does the next part of a control period's work, and returns whether that completed it: the
    /// first part finds the optimum, each further one simulates up to `count` futures, and the
    /// last of them also moves the drone. Must not be called once the flight is over.
    pub fn advance(&mut self, count: usize) -> bool {
        if self.candidates.is_empty() {
            self.optimum = Optimum::find(&self.world, self.drone, self.time);
            self.candidates = self.planner.ask(&mut self.rng).to_vec();
            self.futures.clear();

            return false;
        }

        self.simulate_futures(count);
        if self.futures.len() < self.candidates.len() {
            return false;
        }

        self.fly();

        true
    }

    /// The number of futures of the last control period that crash.
    #[must_use]
    pub fn crashing_futures(&self) -> usize {
        self.futures.iter().filter(|future| future.crashes).count()
    }

    /// Simulates the next `count` candidates that have no future yet.
    fn simulate_futures(&mut self, count: usize) {
        for inputs in self.candidates.iter().skip(self.futures.len()).take(count) {
            let controls = accelerations(self.control, inputs);

            self.futures
                .push(simulate(&self.world, self.drone, self.time, &controls));
        }
    }

    /// Updates the plan from the simulated futures and flies its first control.
    fn fly(&mut self) {
        let costs: Vec<f64> = self.futures.iter().map(|future| future.cost).collect();
        let plan = self.planner.tell(&costs);
        self.planner.advance();
        self.candidates.clear();

        let controls = accelerations(self.control, &plan.controls);
        self.planned = simulate(&self.world, self.drone, self.time, &controls).path;
        self.control = controls[0];
        self.drone = self.drone.step(self.control, DT);
        self.time += DT;
        self.trail.push(self.drone.position);
        self.outcome = self.judge();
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

/// The controls that follow `previous` for the planner's `inputs`, two per control period: a
/// low-pass filter (see [`CARRY_OVER`]) within the limits of the drone.
fn accelerations(previous: Control, inputs: &[f64]) -> Vec<Control> {
    let (inputs, _) = inputs.as_chunks::<2>();

    inputs
        .iter()
        .scan(previous, |control, input| {
            *control = std::array::from_fn(|axis| {
                (CARRY_OVER * control[axis] + input[axis])
                    .clamp(-ACCELERATION_LIMIT, ACCELERATION_LIMIT)
            });

            Some(*control)
        })
        .collect()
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
