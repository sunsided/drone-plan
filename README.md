# drone-plan

A drone weaves through moving pillars and tries to slip through a gate before it shuts. To
get there, it simulates 15,000 flights a second and crashes in a good part of them (thankfully
only in its head).

| | |
|---|---|
| ![A whole flight, from the start to the closing gate](docs/flight.gif) | ![The fan of simulated futures between two pillars](docs/screenshot.png) |

The idea comes from a reel by robotsimplified on Instagram. It is written in Rust on top of a
few of my crates: [game-toolkit](https://github.com/sunsided/game-toolkit)
draws the scene, [evolutionary-planning](https://github.com/sunsided/evolutionary-planning)
supplies the planner, [heuristic-search](https://github.com/sunsided/heuristic-search)
the A* and [polyzonotope](https://github.com/sunsided/polyzonotope) the sets.

## Running

```sh
cargo run --release
```

Space starts a new course, Esc quits.

It also runs [in the browser](https://sunsided.github.io/drone-plan/), on phones as well, where
a tap starts a new course. To build that yourself with [Trunk](https://trunkrs.dev):

```sh
rustup target add wasm32-unknown-unknown
trunk serve --release
```

There are no threads there, so the planning is spread over several frames instead. On slow
devices the drone flies in slow motion.

## What you're looking at

- **Cyan lines** are simulated futures that stay clear of everything.
- **Orange lines** are futures that end in a pillar, a side wall or the gate.
- **The white line** is the plan the drone settled on; it flies the first step of it and then
  plans again.
- **The lime band** is the hypothetical optimum, turning magenta where it couldn't be proven
  safe. It often leads straight through a pillar, since that pillar will have moved by then.

Only every fourth future is drawn, to keep the picture readable.

## How it works

The planner is called Model Predictive Path Integral control, or MPPI (Williams et al., 2017).
There is no search tree and no graph, only a current plan of 40 steps that covers the next 2.7
seconds. Fifteen times a second, the drone

1. adds random noise to the plan, 1,000 times over,
2. simulates every one of these variations and sums up its cost: the distance left to the gate
   at each step, a surcharge for getting uncomfortably close to something, and a large penalty
   for a crash,
3. and moves the plan by the average of the noise, weighted by how well each variation did:

```text
w     = exp(-cost / λ)
w     = w / sum(w)
plan += sum(w * noise)
```

A crashed future ends up with a weight of practically zero, so the average is made of the
flights that went well. The temperature λ decides how picky that average is. (There is also a
small price on the control effort, which I left out of the formula.)

The noise is independent in every step, so most of it cancels itself out and the drone would
hardly explore anything. The plan therefore doesn't contain the accelerations themselves but
the input of a low-pass filter that produces them, which turns the jitter into proper swerves.

Each future is checked against where the pillars and the gate *will be* at that moment, not
where they are now. The drone is cheating a little here: it knows the exact motion of every
obstacle, where a real one would have to estimate it.

## The hypothetical optimum

How good is the result? To find out, an A* search plans the fastest way from the drone
through the gate, again at every step, with the same dynamics and the same crash test. It
doesn't steer anything, and in real life it couldn't: it looks through the whole course and
into the future, where the planner above only sees the next 2.7 seconds. The search picks from
full, no or reverse thrust on each axis and treats nearly identical states as one, so it is an
optimum up to that resolution.

On the courses I tried, the optimum is to fly at full throttle all the way, which takes 8.5
seconds. The actual drone is less than a tenth of a second slower on average, despite its
short sight.

The fastest way also tends to scrape past the pillars, so the next question is whether it would
survive a bit of wind. The band is the set of all places the drone can end up in if it flies
that path blindly while the wind pushes it by up to 0.1 m/s² on each axis. Both the drone and
the pillars are polynomial zonotopes here, i.e. sets that keep track of how they depend on
time, so they are compared at the same instant and over the whole step rather than only at its
end. Lime means that no wind within that bound can cause a crash there (up to floating-point
rounding); magenta only means that there is no proof.

## Where to look

| File | |
|---|---|
| [`src/world.rs`](src/world.rs) | The course and the flight dynamics |
| [`src/flight.rs`](src/flight.rs) | The loop of planning and flying, and the cost function |
| [`src/lookahead.rs`](src/lookahead.rs) | Planning in the background, or in slices on the web |
| [`src/optimum.rs`](src/optimum.rs) | The A* search for the hypothetical optimum |
| [`src/tube.rs`](src/tube.rs) | The safety check with polynomial zonotopes |
| [`src/view.rs`](src/view.rs) | The 3D scene, the futures and the HUD |

`cargo test` flies ten courses without a window and expects the drone to pass the gate on
every one of them. It also sends the optimum through random wind and fails if a crash happens
where the band was lime.

## License

[EUPL-1.2](LICENSE), like game-toolkit.
