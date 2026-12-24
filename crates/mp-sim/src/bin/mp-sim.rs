//! Headless simulator: `mp-sim [--udp-out HOST:PORT | --udp-in HOST:PORT] [--vehicle copter|plane|rover]
#![allow(deprecated)]
//! [--home LAT,LON,ALT] [--seed N] [--scenario NAME|FILE] [--speedup X] [--sysid N] [--duration S]`.
//!
//! Default: send to 127.0.0.1:14550 so Mission Planner / QGroundControl pick it up automatically.

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, Instant};

use mp_sim::scenario::{builtin, builtin_names};
use mp_sim::udp::{UdpMode, UdpTransport};
use mp_sim::{Lla, Scenario, SimConfig, SimControl, SimServer, VehicleKind};

struct Args {
    mode: UdpMode,
    cfg: SimConfig,
    scenario: Option<String>,
    speedup: f64,
    duration: Option<f64>,
}

fn usage() -> String {
    format!(
        "usage: mp-sim [--udp-out HOST:PORT | --udp-in HOST:PORT] [--vehicle copter|plane|rover] [--home LAT,LON,ALT]\n              [--seed N] [--scenario NAME|FILE.json|FILE.toml] [--speedup X] [--sysid N] [--duration SECONDS]\nbuilt-in scenarios: {}",
        builtin_names().join(", ")
    )
}

fn parse(argv: &[String]) -> Result<Args, String> {
    let mut a = Args { mode: UdpMode::default(), cfg: SimConfig::default(), scenario: None, speedup: 1.0, duration: None };
    let mut it = argv.iter();
    while let Some(flag) = it.next() {
        let mut val = || it.next().cloned().ok_or_else(|| format!("{flag} needs a value"));
        match flag.as_str() {
            "--udp-out" => a.mode = UdpMode::Out { remote: val()?.parse::<SocketAddr>().map_err(|e| e.to_string())? },
            "--udp-in" => a.mode = UdpMode::In { bind: val()?.parse::<SocketAddr>().map_err(|e| e.to_string())? },
            "--vehicle" => a.cfg.kind = VehicleKind::parse(&val()?).ok_or("unknown vehicle")?,
            "--seed" => a.cfg.seed = val()?.parse().map_err(|_| "bad seed")?,
            "--sysid" => a.cfg.sysid = val()?.parse().map_err(|_| "bad sysid")?,
            "--speedup" => a.speedup = val()?.parse().map_err(|_| "bad speedup")?,
            "--duration" => a.duration = Some(val()?.parse().map_err(|_| "bad duration")?),
            "--scenario" => a.scenario = Some(val()?),
            "--home" => {
                let v: Vec<f64> = val()?.split(',').map(|s| s.trim().parse::<f64>()).collect::<Result<_, _>>().map_err(|_| "bad --home")?;
                match v.as_slice() {
                    [lat, lon, alt, ..] => a.cfg.home = Lla::new(*lat, *lon, *alt),
                    [lat, lon] => a.cfg.home = Lla::new(*lat, *lon, 0.0),
                    _ => return Err("bad --home".into()),
                }
            }
            "-h" | "--help" => return Err(usage()),
            other => return Err(format!("unknown argument {other}\n{}", usage())),
        }
    }
    Ok(a)
}

fn load_scenario(s: &str) -> Result<Scenario, String> {
    if builtin_names().contains(&s) {
        return builtin(s).map_err(|e| e.to_string());
    }
    let text = std::fs::read_to_string(s).map_err(|e| format!("{s}: {e}"))?;
    Scenario::parse(&text).map_err(|e| e.to_string())
}

fn main() {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let args = match parse(&argv) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    let link = match UdpTransport::open(args.mode) {
        Ok(l) => Arc::new(l),
        Err(e) => {
            eprintln!("cannot open UDP: {e}");
            std::process::exit(1);
        }
    };
    let scenario = match args.scenario.as_deref().map(load_scenario).transpose() {
        Ok(s) => s,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    println!("mp-sim: {:?} at {:.6},{:.6} — {:?} (local {:?})", args.cfg.kind, args.cfg.home.lat, args.cfg.home.lon, args.mode, link.local_addr());
    let server = SimServer::new(mp_sim::Sim::new(args.cfg), link);
    let handle = server.spawn();
    handle.control(SimControl::SetSpeedup(args.speedup));
    if let Some(sc) = scenario {
        println!("scenario: {}", sc.name);
        handle.control(SimControl::LoadScenario(sc));
    }
    let start = Instant::now();
    let mut last_print = Instant::now();
    loop {
        std::thread::sleep(Duration::from_millis(200));
        let done = args.duration.is_some_and(|d| start.elapsed().as_secs_f64() >= d) || !handle.is_running();
        if !done && last_print.elapsed() < Duration::from_secs(5) {
            continue;
        }
        last_print = Instant::now();
        let s = handle.snapshot();
        println!(
            "t={:7.1}s {:>9} armed={} alt={:6.1} err={:5.2}m gps={}/{} src={} ekf_pos={:.2}",
            s.t, s.mode, s.armed, -s.truth_ned[2], s.estimate_error_m, s.gps_fix, s.gps_sats, s.active_source_set, s.ekf.pos_horiz_variance
        );
        if done {
            break;
        }
    }
    handle.stop();
}
