# Push Bot Capture

Dependency-free Rust command-line tool for planar capture-point geometry.
It computes an exact constant-height linear inverted pendulum trajectory and
exports deterministic CSV. This is a reduced-order offline reference, not a
robot controller or a physical stability test.

```text
                          horizontal impulse J [N s]
                                   ---->
                                   o    CoM (x, y), height h
                                   |
                                   |    fixed h
                support            |
           +-----------------------+------------+
           |                 p [CoP]            |
           +------------------------------------+
                          ground

     state + J/m ---> exact LIPM ---> capture point xi = x + v/omega
          |                                  |
          +--> current support geometry      +--> declared landing region
```

## Run

Rust 1.88 or later; no external crates.

```sh
git clone https://github.com/roscore/push-bot-capture.git
cd push-bot-capture
cargo test --locked --offline
cargo fmt --check
cargo clippy --locked --offline --all-targets -- -D warnings

# From rest: mass, height, support half-widths, torque bound, direction.
cargo run --locked --offline -- limit 60 0.85 0.12 0.16 65 1 0

# mass, height, support half-widths, torque, impulse XY, fixed pivot XY,
# delay, landing-region half-widths, number of intervals.
cargo run --locked --offline -- trace 60 0.85 0.12 0.16 65 30 0 0 0 0.42 0.3 0.3 100 > trace.csv
```

The limit is approximately 22.51 N s. The trace reports both geometric tests
as false for the supplied 30 N s push, zero pivot and 0.42 s delay. Assessment
goes to stderr; CSV contains time, CoM, velocity, capture point and fixed pivot.
100 intervals produce 101 observations. Invalid arguments return exit code 2
rather than replacing invalid input with defaults.

## Model

Coordinates are metres; velocities m/s; impulse N s; torque N m.
The origin is the initial CoM projection in the CLI. The library supports a
general finite initial state and repeated exact piecewise constant-pivot steps.

- omega = sqrt(g/h), g = 9.81 m/s². Impulse changes velocity by J/m.
- x'' = omega² (x - p), where p is a fixed horizontal pivot during each interval.
- xi = x + v/omega; xi(t) = p + exp(omega t)(xi(0) - p).
- Fixed-support feasibility is the intersection of an axis-aligned rectangle
  centered at zero with a radial resultant-torque bound of torque/(mg).
  The directional from-rest limit is analytic; it does not assume monotonic
  success of a more complex step planner.
- Delayed capture-region feasibility only tests the predicted capture point
  against a user-specified rectangle of possible landing pivots, not a verified
  physical foothold, sole contact, reachable swing, or multi-step trajectory.

Assumptions: fixed CoM height, flat rigid ground, nominal vertical force mg,
instantaneous horizontal impulse, no friction constraints, no contact
transitions, compliant joints, collision, flywheel or actuator tracking.
Neither flag establishes real recovery or available torque. Numerical range:
mass 0.1–10000 kg, height 0.01–100 m, omega times duration <= 20.

## Verification and origin

Derived from the educational assumptions of [roscore/push-bot](https://github.com/roscore/push-bot)
at commit 652c193a22d9f5107234392f14198f9319d9d4e2 (MIT). The original already
provides a Rust/WASM visual planner with illustrative hip and stepping models.
This separate, smaller implementation uses f64, strict inputs, exact geometry
and reproducible CLI traces; it does not reproduce its full planner or GUI.

Reference tests compare stationary and impulse cases, exact capture-point
evolution, stable mode, composition, support bounds, malformed input and an
independent RK4 integration across nine height/time combinations. CLI tests check
deterministic CSV, endpoint count/units, invalid-input rejection and analytic limit.

[MIT](LICENSE)
