//! Plans a bit in every frame.

use crate::flight::{FUTURES, Flight, Outcome};

/// How many frames share the work of a control period: one finds the optimum, the others
/// simulate the futures. A 60 Hz screen shows four frames in that time.
pub const SLICES: u32 = 3;
/// How many futures to simulate per frame.
const FUTURES_PER_SLICE: usize = FUTURES.div_ceil(SLICES as usize - 1);
/// The control periods of a flight, with the next one in the making.
#[derive(Debug)]
pub struct Lookahead {
    /// The flight, possibly in the middle of planning.
    flight: Flight,
    /// Whether `flight` is the next one to show.
    ready: bool,
}

impl Lookahead {
    /// Prepares the course of `seed`.
    pub fn new(seed: u64) -> Self {
        Self {
            flight: Flight::new(seed),
            ready: true,
        }
    }

    /// Does one slice of the work for the next control period, if any is left.
    pub fn prepare(&mut self) {
        if !self.ready && self.flight.outcome == Outcome::Flying {
            self.ready = self.flight.advance(FUTURES_PER_SLICE);
        }
    }

    /// The flight at the start, then after each control period. `None` once it is over.
    /// Catches up on the slices that the frames did not get to.
    pub fn next(&mut self) -> Option<Flight> {
        while !self.ready {
            if self.flight.outcome != Outcome::Flying {
                return None;
            }

            self.prepare();
        }

        self.ready = false;

        Some(self.flight.clone())
    }
}
