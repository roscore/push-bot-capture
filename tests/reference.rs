use push_bot_capture::*;
fn close(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() < tol, "{a} != {b} tolerance {tol}");
}
fn same(a: State, b: State, tol: f64) {
    close(a.position.x, b.position.x, tol);
    close(a.position.y, b.position.y, tol);
    close(a.velocity.x, b.velocity.x, tol);
    close(a.velocity.y, b.velocity.y, tol)
}
#[test]
fn rest_and_impulse() {
    let m = Model::new(60., 0.85).unwrap();
    let s = m.impulse(State::REST, Vec2::new(30., -12.)).unwrap();
    assert_eq!(s.position, Vec2::ZERO);
    close(s.velocity.x, 0.5, 1e-12);
    close(s.velocity.y, -0.2, 1e-12);
    let cp = m.capture_point(s).unwrap();
    close(cp.x, 0.5 / m.omega(), 1e-12);
    close(cp.y, -0.2 / m.omega(), 1e-12);
    assert_eq!(m.advance(State::REST, Vec2::ZERO, 1.).unwrap(), State::REST);
}
#[test]
fn baseline_ankle_limits() {
    // Public baseline default foot dimensions and stance; same shared model assumptions.
    let m = Model::new(60., 0.85).unwrap();
    let s = Support::new(m, Vec2::new(0.12, 0.16), 65.).unwrap();
    close(
        s.impulse_limit(Vec2::new(1., 0.)).unwrap(),
        65. / G * m.omega(),
        1e-10,
    );
    let s = Support::new(m, Vec2::new(0.1, 0.14), 180.).unwrap();
    close(
        s.impulse_limit(Vec2::new(1., 0.)).unwrap(),
        60. * 0.1 * m.omega(),
        1e-10,
    );
    close(
        s.impulse_limit(Vec2::new(0., 1.)).unwrap(),
        60. * 0.14 * m.omega(),
        1e-10,
    );
}
#[test]
fn support_direction_diagonal_and_degenerate() {
    let m = Model::new(50., 0.8).unwrap();
    let s = Support::new(m, Vec2::new(0.05, 0.2), 1000.).unwrap();
    let j = s.impulse_limit(Vec2::new(1., 1.)).unwrap();
    close(j, m.mass() * m.omega() * 0.05 * 2_f64.sqrt(), 1e-10);
    assert_eq!(s.impulse_limit(Vec2::ZERO), Err(Error::InvalidDirection));
    let s = Support::new(m, Vec2::new(0., 0.2), 1_000.).unwrap();
    assert_eq!(s.impulse_limit(Vec2::new(1., 0.)).unwrap(), 0.);
}
#[test]
fn semigroup_and_capture_point_law() {
    let m = Model::new(73., 1.03).unwrap();
    let s = State {
        position: Vec2::new(0.1, -0.3),
        velocity: Vec2::new(0.8, 0.4),
    };
    let p = Vec2::new(-0.07, 0.09);
    let full = m.advance(s, p, 0.51).unwrap();
    let a = m.advance(s, p, 0.19).unwrap();
    let b = m.advance(a, p, 0.32).unwrap();
    same(full, b, 1e-12);
    let x = m.capture_point(s).unwrap();
    let y = m.capture_point(full).unwrap();
    close(y.x, p.x + (x.x - p.x) * (m.omega() * 0.51).exp(), 1e-12);
    close(y.y, p.y + (x.y - p.y) * (m.omega() * 0.51).exp(), 1e-12);
}
#[test]
fn stable_mode_at_cp() {
    let m = Model::new(60., 0.85).unwrap();
    let s = State {
        position: Vec2::new(0.1, -0.1),
        velocity: Vec2::new(0.7, 0.3),
    };
    let p = m.capture_point(s).unwrap();
    let f = m.advance(s, p, 2.).unwrap();
    let y = m.capture_point(f).unwrap();
    close(y.x, p.x, 1e-11);
    close(y.y, p.y, 1e-11);
    assert!(f.velocity.x.abs() < 0.002);
}
fn rk4(x: f64, v: f64, p: f64, w: f64, t: f64) -> (f64, f64) {
    let mut x = x;
    let mut v = v;
    let n = 20_000;
    let h = t / n as f64;
    let a = |x: f64| w * w * (x - p);
    for _ in 0..n {
        let k1x = v;
        let k1v = a(x);
        let k2x = v + h * k1v / 2.;
        let k2v = a(x + h * k1x / 2.);
        let k3x = v + h * k2v / 2.;
        let k3v = a(x + h * k2x / 2.);
        let k4x = v + h * k3v;
        let k4v = a(x + h * k3x);
        x += h * (k1x + 2. * k2x + 2. * k3x + k4x) / 6.;
        v += h * (k1v + 2. * k2v + 2. * k3v + k4v) / 6.;
    }
    (x, v)
}
#[test]
fn independent_rk4_reference() {
    for h in [0.6, 0.85, 1.1] {
        let m = Model::new(60., h).unwrap();
        for t in [0.12, 0.42, 0.9] {
            let s = State {
                position: Vec2::new(0.03, -0.02),
                velocity: Vec2::new(0.9, -0.3),
            };
            let p = Vec2::new(0.1, -0.07);
            let f = m.advance(s, p, t).unwrap();
            let (x, v) = rk4(s.position.x, s.velocity.x, p.x, m.omega(), t);
            close(x, f.position.x, 1e-9);
            close(v, f.velocity.x, 1e-9);
            let (x, v) = rk4(s.position.y, s.velocity.y, p.y, m.omega(), t);
            close(x, f.position.y, 1e-9);
            close(v, f.velocity.y, 1e-9);
        }
    }
}
#[test]
fn delay_can_change_capture_geometry() {
    let m = Model::new(60., 0.85).unwrap();
    let s = Support::new(m, Vec2::new(0.12, 0.16), 65.).unwrap();
    let l = Box2::new(Vec2::ZERO, Vec2::new(0.3, 0.3)).unwrap();
    let a = assess(m, State::REST, Vec2::new(30., 0.), s, Vec2::ZERO, 0., l).unwrap();
    assert!(!a.fixed_support_feasible);
    assert!(a.landing_region_feasible);
    let b = assess(m, State::REST, Vec2::new(30., 0.), s, Vec2::ZERO, 0.5, l).unwrap();
    assert!(!b.landing_region_feasible);
    assert!(b.delayed_cp.x > a.immediate_cp.x);
}
#[test]
fn rejects_invalid_and_overflow() {
    assert!(Model::new(f64::NAN, 0.8).is_err());
    assert!(Model::new(50., 0.).is_err());
    let m = Model::new(50., 0.8).unwrap();
    assert!(Support::new(m, Vec2::new(-1., 0.2), 50.).is_err());
    assert!(m.advance(State::REST, Vec2::ZERO, -1.).is_err());
    assert!(m.advance(State::REST, Vec2::ZERO, 100.).is_err());
    let s = Support::new(m, Vec2::new(0.1, 0.1), 30.).unwrap();
    let l = Box2::new(Vec2::ZERO, Vec2::new(0.2, 0.2)).unwrap();
    assert_eq!(
        assess(m, State::REST, Vec2::ZERO, s, Vec2::new(1., 0.), 0.1, l).unwrap_err(),
        Error::PivotOutsideSupport
    );
    assert!(
        m.impulse(State::REST, Vec2::new(f64::INFINITY, 0.))
            .is_err()
    );
}
