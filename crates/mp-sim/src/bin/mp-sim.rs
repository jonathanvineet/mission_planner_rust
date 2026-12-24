//! Headless simulator: `mp-sim [--udp-out HOST:PORT | --udp-in HOST:PORT] [--vehicle copter|plane|rover|sub]
//! [--frame quad|hexa|octa|x8|y6|tri] [--terrain flat:H|slope:GN,GE|hills:A,W] [--count N]
//! [--home LAT,LON,ALT] [--seed N] [--scenario NAME|FILE] [--speedup X] [--sysid N] [--duration S]`.
//!
//! Default: send to 127.0.0.1:14550 so Mission Planner / QGroundControl pick it up automatically.

#![allow(deprecated)]

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, Instant};

use mp_sim::physics::MotorFrame;
use mp_sim::scenario::{builtin, builtin_names};
use mp_sim::udp::{UdpMode, UdpTransport};
use mp_sim::{Lla, Scenario, SimConfig, SimControl, SimServer, VehicleKind};

#[derive(Debug)]
struct Args {
    mode: UdpMode,
    cfg: SimConfig,
    scenario: Option<String>,
    speedup: f64,
    duration: Option<f64>,
    terrain: Option<String>,
    count: usize,
}

fn usage() -> String {
    format!(
        "usage: mp-sim [--udp-out HOST:PORT | --udp-in HOST:PORT] [--vehicle copter|plane|rover|sub] [--home LAT,LON,ALT]\n              [--frame quad|quad+|hexa|octa|x8|y6|tri] [--terrain flat:H|slope:GN,GE|hills:A,W] [--count N]\n              [--seed N] [--scenario NAME|FILE.json|FILE.toml] [--speedup X] [--sysid N] [--duration SECONDS]\nbuilt-in scenarios: {}",
        builtin_names().join(", ")
    )
}

fn parse(argv: &[String]) -> Result<Args, String> {
    let mut a = Args {
        mode: UdpMode::default(),
        cfg: SimConfig::default(),
        scenario: None,
        speedup: 1.0,
        duration: None,
        terrain: None,
        count: 1,
    };
    let mut it = argv.iter();
    while let Some(flag) = it.next() {
        let mut val = || {
            it.next()
                .cloned()
                .ok_or_else(|| format!("{flag} needs a value"))
        };
        match flag.as_str() {
            "--udp-out" => {
                a.mode = UdpMode::Out {
                    remote: val()?.parse::<SocketAddr>().map_err(|e| e.to_string())?,
                }
            }
            "--udp-in" => {
                a.mode = UdpMode::In {
                    bind: val()?.parse::<SocketAddr>().map_err(|e| e.to_string())?,
                }
            }
            "--vehicle" => a.cfg.kind = VehicleKind::parse(&val()?).ok_or("unknown vehicle")?,
            "--seed" => a.cfg.seed = val()?.parse().map_err(|_| "bad seed")?,
            "--sysid" => a.cfg.sysid = val()?.parse().map_err(|_| "bad sysid")?,
            "--speedup" => a.speedup = val()?.parse().map_err(|_| "bad speedup")?,
            "--duration" => a.duration = Some(val()?.parse().map_err(|_| "bad duration")?),
            "--scenario" => a.scenario = Some(val()?),
            "--frame" => a.cfg.frame = MotorFrame::parse(&val()?).ok_or("unknown frame")?,
            "--terrain" => {
                let spec = val()?;
                if mp_sim::terrain::parse(&spec).is_none() {
                    return Err(format!("bad --terrain {spec}"));
                }
                a.terrain = Some(spec);
            }
            "--count" => {
                a.count = val()?
                    .parse::<usize>()
                    .ok()
                    .filter(|n| (1..=32).contains(n))
                    .ok_or("--count must be 1..32")?
            }
            "--home" => {
                let v: Vec<f64> = val()?
                    .split(',')
                    .map(|s| s.trim().parse::<f64>())
                    .collect::<Result<_, _>>()
                    .map_err(|_| "bad --home")?;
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
    println!(
        "mp-sim: {:?} at {:.6},{:.6} — {:?} (local {:?})",
        args.cfg.kind,
        args.cfg.home.lat,
        args.cfg.home.lon,
        args.mode,
        link.local_addr()
    );
    let mut handles = Vec::new();
    for i in 0..args.count {
        let mut cfg = args.cfg.clone();
        cfg.sysid = args
            .cfg
            .sysid
            .saturating_add(u8::try_from(i).unwrap_or(u8::MAX));
        cfg.seed = args.cfg.seed.wrapping_add(i as u64);
        cfg.home = args
            .cfg
            .home
            .offset(&nalgebra::Vector3::new(0.0, 5.0 * i as f64, 0.0));
        let mut sim = mp_sim::Sim::new(cfg);
        if let Some(t) = args.terrain.as_deref().and_then(mp_sim::terrain::parse) {
            sim.set_terrain(t);
        }
        let h = SimServer::new(sim, link.clone()).spawn();
        h.control(SimControl::SetSpeedup(args.speedup));
        if let Some(sc) = scenario.clone() {
            if i == 0 {
                println!("scenario: {}", sc.name);
            }
            h.control(SimControl::LoadScenario(sc));
        }
        handles.push(h);
    }
    if args.count > 1 {
        println!(
            "{} vehicles, sysid {}..{}",
            args.count,
            args.cfg.sysid,
            usize::from(args.cfg.sysid) + args.count - 1
        );
    }
    let Some(handle) = handles.first() else {
        return;
    };
    let start = Instant::now();
    let mut last_print = Instant::now();
    loop {
        std::thread::sleep(Duration::from_millis(200));
        let done = args
            .duration
            .is_some_and(|d| start.elapsed().as_secs_f64() >= d)
            || !handles.iter().all(|h| h.is_running());
        if !done && last_print.elapsed() < Duration::from_secs(5) {
            continue;
        }
        last_print = Instant::now();
        let s = handle.snapshot();
        println!(
            "t={:7.1}s {:>9} armed={} alt={:6.1} err={:5.2}m gps={}/{} src={} ekf_pos={:.2}",
            s.t,
            s.mode,
            s.armed,
            -s.truth_ned[2],
            s.estimate_error_m,
            s.gps_fix,
            s.gps_sats,
            s.active_source_set,
            s.ekf.pos_horiz_variance
        );
        if done {
            break;
        }
    }
    for h in handles {
        h.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn argv(s: &str) -> Vec<String> {
        s.split_whitespace().map(String::from).collect()
    }

    #[test]
    fn parses_all_flags() {
        let a = parse(&argv("--vehicle sub --frame hexa --terrain hills:20,300 --count 3 --sysid 5 --seed 9 --speedup 4 --duration 10 --home -35,149,500 --scenario urban-canyon")).unwrap();
        assert_eq!(a.cfg.kind, VehicleKind::Sub);
        assert_eq!(a.cfg.frame, MotorFrame::HexaX);
        assert_eq!(a.terrain.as_deref(), Some("hills:20,300"));
        assert_eq!((a.count, a.cfg.sysid, a.cfg.seed), (3, 5, 9));
        assert_eq!((a.speedup, a.duration), (4.0, Some(10.0)));
        assert_eq!(a.cfg.home.alt, 500.0);
        assert!(load_scenario(a.scenario.as_deref().unwrap()).is_ok());
        for bad in [
            "--frame pentagon",
            "--terrain lava:1",
            "--count 0",
            "--count 99",
            "--home 1",
            "--bogus",
            "--seed",
        ] {
            assert!(parse(&argv(bad)).is_err(), "{bad}");
        }
        assert!(
            parse(&argv("--help"))
                .unwrap_err()
                .contains("adsb-crossing-traffic")
        );
        assert!(load_scenario("/nonexistent.json").is_err());
    }
}
