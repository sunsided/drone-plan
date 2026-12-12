//! Computes a flight ahead of the picture, so that planning does not hold up the rendering.
//!
//! Native builds plan in a background thread. Browsers offer none without special HTTP
//! headers, which GitHub Pages does not send, so there the work is sliced into frames.

#[cfg(not(target_arch = "wasm32"))]
mod background;
#[cfg(any(target_arch = "wasm32", test))]
mod sliced;

#[cfg(not(target_arch = "wasm32"))]
pub use background::Lookahead;
#[cfg(target_arch = "wasm32")]
pub use sliced::{Lookahead, SLICES};

#[cfg(test)]
mod tests {
    use super::{background, sliced};

    #[test]
    fn both_fly_the_same_way() {
        let mut background = background::Lookahead::new(0);
        let mut sliced = sliced::Lookahead::new(0);

        while let Some(flight) = background.next() {
            sliced.prepare();
            let other = sliced.next().expect("the flight goes on");

            assert_eq!(flight.trail, other.trail);
            assert_eq!(flight.outcome, other.outcome);
        }

        assert!(sliced.next().is_none());
    }
}
