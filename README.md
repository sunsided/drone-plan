# drone-plan

A drone weaves through moving pillars and tries to slip through a gate before it shuts. To
get there, it simulates 15,000 flights a second and crashes in a good part of them (thankfully
only in its head).

| | |
|---|---|
| ![A whole flight, from the start to the closing gate](docs/flight.gif) | ![The fan of simulated futures between two pillars](docs/screenshot.png) |

The idea comes from a reel by robotsimplified on Instagram. It is written in Rust on top of two of my crates:
[game-toolkit](https://github.com/sunsided/game-toolkit) opens the window and draws the
scene, and [evolutionary-planning](https://github.com/sunsided/evolutionary-planning)
supplies the objective trait and the random sampling.

## Running

```sh
cargo run --release
```

Space starts a new course, Esc quits.

## What you're looking at

- **Cyan lines** are simulated futures that stay clear of everything.
- **Orange lines** are futures that end in a pillar, a side wall or the gate.
- **The white line** is the plan the drone settled on; it flies the first step of it and then
  plans again.

Only every fourth future is drawn, to keep the picture readable.

## How it works

The planner is called Model Predictive Path Integral control, or MPPI (Williams et al., 2017).
There is no search tree and no graph, only a current plan of 40 accelerations that covers the
next 2.7 seconds. Fifteen times a second, the drone

1. adds smooth random noise to the plan, 1,000 times over,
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
flights that went well. The temperature λ decides how picky that average is.

Each future is checked against where the pillars and the gate *will be* at that moment, not
where they are now. The drone is cheating a little here: it knows the exact motion of every
obstacle, where a real one would have to estimate it.

## Where to look

| File | |
|---|---|
| [`src/mppi.rs`](src/mppi.rs) | The planner, which knows nothing about drones |
| [`src/world.rs`](src/world.rs) | The course and the flight dynamics |
| [`src/flight.rs`](src/flight.rs) | The loop of planning and flying, and the cost function |
| [`src/view.rs`](src/view.rs) | The 3D scene, the futures and the HUD |

`cargo test` flies ten courses without a window and expects the drone to pass the gate on
every one of them.
