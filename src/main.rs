use push_bot_capture::{Box2, Model, State, Support, Vec2, assess};
use std::{
    env,
    error::Error,
    io::{self, Write},
};

const USAGE: &str = "Usage: push-bot-capture [--help] | limit MASS_KG HEIGHT_M HALF_X_M HALF_Y_M TORQUE_NM DIR_X DIR_Y | trace MASS_KG HEIGHT_M HALF_X_M HALF_Y_M TORQUE_NM JX_NS JY_NS PIVOT_X_M PIVOT_Y_M DELAY_S LAND_HALF_X_M LAND_HALF_Y_M SAMPLES\nAll coordinates originate at the initial CoM projection. CSV to stdout; assessment to stderr.";
fn run() -> Result<(), Box<dyn Error>> {
    let a: Vec<String> = env::args().skip(1).collect();
    if a.is_empty() || a == ["--help"] {
        println!("{USAGE}");
        return Ok(());
    }
    if !((a.len() == 14 && a[0] == "trace") || (a.len() == 8 && a[0] == "limit")) {
        return Err(USAGE.into());
    }
    let n = |i: usize| -> Result<f64, Box<dyn Error>> {
        let v: f64 = a[i].parse()?;
        if !v.is_finite() {
            return Err("non-finite argument".into());
        }
        Ok(v)
    };
    let model = Model::new(n(1)?, n(2)?)?;
    let support = Support::new(model, Vec2::new(n(3)?, n(4)?), n(5)?)?;
    if a[0] == "limit" {
        let j = support.impulse_limit(Vec2::new(n(6)?, n(7)?))?;
        println!("fixed_support_impulse_limit_ns,{j:.9}");
        return Ok(());
    }
    let impulse = Vec2::new(n(6)?, n(7)?);
    let pivot = Vec2::new(n(8)?, n(9)?);
    let delay = n(10)?;
    if delay <= 0.0 {
        return Err("DELAY_S must be positive for a trace".into());
    }
    let landing = Box2::new(Vec2::ZERO, Vec2::new(n(11)?, n(12)?))?;
    let samples: usize = a[13].parse()?;
    if !(1..=10_000).contains(&samples) {
        return Err("SAMPLES must be 1..10000 intervals".into());
    }
    let result = assess(model, State::REST, impulse, support, pivot, delay, landing)?;
    eprintln!(
        "model=planar_lipm omega_rad_s={:.9} fixed_support_feasible={} landing_region_feasible={} (geometry only)",
        model.omega(),
        result.fixed_support_feasible,
        result.landing_region_feasible
    );
    let mut out = io::BufWriter::new(io::stdout().lock());
    writeln!(
        out,
        "t_s,com_x_m,com_y_m,vel_x_m_s,vel_y_m_s,capture_x_m,capture_y_m,pivot_x_m,pivot_y_m"
    )?;
    for i in 0..=samples {
        let t = delay * i as f64 / samples as f64;
        let z = model.advance(result.post_impulse, pivot, t)?;
        let cp = model.capture_point(z)?;
        writeln!(
            out,
            "{t:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9}",
            z.position.x, z.position.y, z.velocity.x, z.velocity.y, cp.x, cp.y, pivot.x, pivot.y
        )?;
    }
    out.flush()?;
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(2)
    }
}
