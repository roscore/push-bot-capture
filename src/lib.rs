//! Offline planar constant-height LIPM. SI units throughout.
//! No hardware control, contact force model, or physical safety certification.
use std::fmt;

pub const G: f64 = 9.81;
const MAX_EXPONENT: f64 = 20.0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}
impl Vec2 {
    pub const ZERO: Self = Self { x: 0.0, y: 0.0 };
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    fn finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }
    fn norm(self) -> f64 {
        self.x.hypot(self.y)
    }
    fn add(self, rhs: Self) -> Self {
        Self::new(self.x + rhs.x, self.y + rhs.y)
    }
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.x - rhs.x, self.y - rhs.y)
    }
    fn scale(self, k: f64) -> Self {
        Self::new(self.x * k, self.y * k)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    InvalidModel,
    InvalidState,
    InvalidGeometry,
    InvalidDuration,
    InvalidDirection,
    PivotOutsideSupport,
    NumericalOverflow,
}
impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}
impl std::error::Error for Error {}
pub type Result<T> = std::result::Result<T, Error>;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub position: Vec2,
    pub velocity: Vec2,
}
impl State {
    pub const REST: Self = Self {
        position: Vec2::ZERO,
        velocity: Vec2::ZERO,
    };
    fn valid(self) -> bool {
        self.position.finite() && self.velocity.finite()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Model {
    mass: f64,
    height: f64,
    omega: f64,
}
impl Model {
    pub fn new(mass: f64, height: f64) -> Result<Self> {
        // Deliberately bounded numerical domain; no silent clamping.
        if !(0.1..=10_000.0).contains(&mass) || !(0.01..=100.0).contains(&height) {
            return Err(Error::InvalidModel);
        }
        Ok(Self {
            mass,
            height,
            omega: (G / height).sqrt(),
        })
    }
    pub fn mass(self) -> f64 {
        self.mass
    }
    pub fn height(self) -> f64 {
        self.height
    }
    pub fn omega(self) -> f64 {
        self.omega
    }
    pub fn impulse(self, state: State, impulse: Vec2) -> Result<State> {
        if !state.valid() || !impulse.finite() {
            return Err(Error::InvalidState);
        }
        let out = State {
            position: state.position,
            velocity: state.velocity.add(impulse.scale(1.0 / self.mass)),
        };
        if !out.valid() {
            return Err(Error::NumericalOverflow);
        }
        Ok(out)
    }
    pub fn capture_point(self, state: State) -> Result<Vec2> {
        if !state.valid() {
            return Err(Error::InvalidState);
        }
        let cp = state.position.add(state.velocity.scale(1.0 / self.omega));
        if !cp.finite() {
            return Err(Error::NumericalOverflow);
        }
        Ok(cp)
    }
    /// Exact solution through a constant point of pressure, using stable and divergent modes.
    pub fn advance(self, state: State, pivot: Vec2, dt: f64) -> Result<State> {
        if !state.valid() || !pivot.finite() {
            return Err(Error::InvalidState);
        }
        let a = self.omega * dt;
        if !dt.is_finite() || dt < 0.0 || a > MAX_EXPONENT {
            return Err(Error::InvalidDuration);
        }
        if dt == 0.0 {
            return Ok(state);
        }
        let unstable = state
            .position
            .sub(pivot)
            .add(state.velocity.scale(1.0 / self.omega))
            .scale(0.5 * a.exp());
        let stable = state
            .position
            .sub(pivot)
            .sub(state.velocity.scale(1.0 / self.omega))
            .scale(0.5 * (-a).exp());
        let out = State {
            position: pivot.add(unstable).add(stable),
            velocity: unstable.sub(stable).scale(self.omega),
        };
        if !out.valid() {
            return Err(Error::NumericalOverflow);
        }
        Ok(out)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Box2 {
    center: Vec2,
    half: Vec2,
}
impl Box2 {
    pub fn new(center: Vec2, half: Vec2) -> Result<Self> {
        if !center.finite() || !half.finite() || half.x < 0.0 || half.y < 0.0 {
            return Err(Error::InvalidGeometry);
        }
        Ok(Self { center, half })
    }
    pub fn contains(self, point: Vec2) -> bool {
        point.finite()
            && (point.x - self.center.x).abs() <= self.half.x
            && (point.y - self.center.y).abs() <= self.half.y
    }
}

/// Symmetric rectangle and resultant radial CoP torque bound, centered at origin.
/// Assumes nominal vertical force mg; not an actual actuator torque feasibility test.
#[derive(Clone, Copy, Debug)]
pub struct Support {
    bounds: Box2,
    radius: f64,
    model: Model,
}
impl Support {
    pub fn new(model: Model, half: Vec2, torque_nm: f64) -> Result<Self> {
        if !torque_nm.is_finite() || torque_nm < 0.0 {
            return Err(Error::InvalidGeometry);
        }
        let radius = torque_nm / (model.mass() * G);
        if !radius.is_finite() {
            return Err(Error::InvalidGeometry);
        }
        Ok(Self {
            bounds: Box2::new(Vec2::ZERO, half)?,
            radius,
            model,
        })
    }
    pub fn contains(self, cp: Vec2) -> bool {
        self.bounds.contains(cp) && cp.norm() <= self.radius
    }
    /// Largest impulse magnitude from rest along a direction whose CP lies in support.
    /// No timing, swing, or contact dynamics. Direction must be nonzero.
    pub fn impulse_limit(self, dir: Vec2) -> Result<f64> {
        let n = dir.norm();
        if !dir.finite() || !n.is_finite() || n == 0.0 {
            return Err(Error::InvalidDirection);
        }
        let unit = Vec2::new(dir.x / n, dir.y / n);
        let bound = |a: f64, b: f64| if b == 0.0 { f64::INFINITY } else { a / b.abs() };
        let r = self
            .radius
            .min(bound(self.bounds.half.x, unit.x))
            .min(bound(self.bounds.half.y, unit.y));
        let out = self.model.mass() * self.model.omega() * r;
        if !out.is_finite() {
            return Err(Error::NumericalOverflow);
        }
        Ok(out)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Assessment {
    pub post_impulse: State,
    pub immediate_cp: Vec2,
    pub fixed_support_feasible: bool,
    pub delayed_state: State,
    pub delayed_cp: Vec2,
    pub landing_region_feasible: bool,
}
/// Fixed support and an explicitly prescribed potential landing-pivot rectangle.
/// Does NOT find a feasible footstep; it only checks a point against a geometric set.
pub fn assess(
    model: Model,
    state: State,
    impulse: Vec2,
    support: Support,
    pivot: Vec2,
    delay: f64,
    landing: Box2,
) -> Result<Assessment> {
    if support.model.mass() != model.mass() || support.model.height() != model.height() {
        return Err(Error::InvalidModel);
    }
    if !support.contains(pivot) {
        return Err(Error::PivotOutsideSupport);
    }
    let post_impulse = model.impulse(state, impulse)?;
    let immediate_cp = model.capture_point(post_impulse)?;
    let delayed_state = model.advance(post_impulse, pivot, delay)?;
    let delayed_cp = model.capture_point(delayed_state)?;
    Ok(Assessment {
        post_impulse,
        immediate_cp,
        fixed_support_feasible: support.contains(immediate_cp),
        delayed_state,
        delayed_cp,
        landing_region_feasible: landing.contains(delayed_cp),
    })
}
