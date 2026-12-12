//! Plans in a thread.

use std::sync::mpsc::{Receiver, sync_channel};
use std::thread;

use crate::flight::{Flight, Outcome};

/// How many control periods are computed ahead of the one on screen.
///
/// Planning can take longer than a frame may last, most of all at the start, where the
/// hypothetical optimum spans the whole course. The lead keeps the picture smooth.
const LEAD: usize = 4;

/// The control periods of a flight, computed up to [`LEAD`] ahead.
#[derive(Debug)]
pub struct Lookahead(Receiver<Flight>);

impl Lookahead {
    /// Flies the course of `seed` in the background, until the flight ends or `self` is dropped.
    pub fn new(seed: u64) -> Self {
        let (sender, receiver) = sync_channel(LEAD);

        thread::spawn(move || {
            let mut flight = Flight::new(seed);

            while sender.send(flight.clone()).is_ok() && flight.outcome == Outcome::Flying {
                flight.step();
            }
        });

        Self(receiver)
    }

    /// The flight at the start, then after each control period. `None` once it is over.
    pub fn next(&mut self) -> Option<Flight> {
        // The thread hangs up after the last control period.
        self.0.recv().ok()
    }
}
