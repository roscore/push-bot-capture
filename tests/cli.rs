use std::process::Command;
fn run(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_push-bot-capture"))
        .args(args)
        .output()
        .unwrap()
}
#[test]
fn trace_has_exact_sample_count_and_units() {
    let args = [
        "trace", "60", "0.85", "0.12", "0.16", "65", "30", "0", "0", "0", "0.42", "0.3", "0.3",
        "10",
    ];
    let o = run(&args);
    assert!(o.status.success());
    let s = String::from_utf8(o.stdout.clone()).unwrap();
    let lines = s.lines().collect::<Vec<_>>();
    assert_eq!(lines.len(), 12);
    assert!(lines[0].starts_with("t_s,com_x_m"));
    assert!(lines[1].starts_with("0.000000000,0.000000000,0.000000000,0.500000000"));
    assert!(lines[11].starts_with("0.420000000,"));
    assert_eq!(run(&args).stdout, o.stdout);
    assert!(
        String::from_utf8(o.stderr)
            .unwrap()
            .contains("geometry only")
    );
}
#[test]
fn limit_analytic_output() {
    let o = run(&["limit", "60", "0.85", "0.12", "0.16", "65", "1", "0"]);
    assert!(o.status.success());
    let s = String::from_utf8(o.stdout).unwrap();
    let v: f64 = s.trim().split(',').nth(1).unwrap().parse().unwrap();
    assert!((v - 65.0 / 9.81 * (9.81_f64 / 0.85).sqrt()).abs() < 1e-8);
}
#[test]
fn invalid_cli_has_no_csv() {
    for args in [
        vec!["limit", "60", "NaN", "0.12", "0.16", "65", "1", "0"],
        vec!["limit", "60", "0.85", "0.12", "0.16", "65", "0", "0"],
        vec![
            "trace", "60", "0.85", "0.12", "0.16", "65", "30", "0", "0", "0", "0", "0.3", "0.3",
            "10",
        ],
        vec![
            "trace", "60", "0.85", "0.12", "0.16", "65", "30", "0", "1", "0", "0.42", "0.3", "0.3",
            "10",
        ],
    ] {
        let o = run(&args);
        assert_eq!(o.status.code(), Some(2));
        assert!(o.stdout.is_empty())
    }
}
