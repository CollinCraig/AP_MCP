// SPDX-License-Identifier: GPL-3.0-or-later
//! Tests against real ArduPilot SITL. Ignored by default; run with
//! `cargo test -p ap_link --test sitl -- --ignored`.
//!
//! Environment:
//! - `AP_SITL_COPTER`: path to a built `arducopter` SITL binary (the test starts it).
//!   If unset, the test connects to an already-running SITL instead.
//! - `AP_SITL_DEFAULTS`: optional path to `copter.parm` passed to `--defaults`.
//! - `AP_SITL_ADDR`: connection string for an already-running SITL
//!   (default `tcpout:127.0.0.1:5760`).

use ap_link::Hub;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

struct Sitl {
    child: Option<Child>,
    _dir: Option<std::path::PathBuf>,
}

impl Drop for Sitl {
    fn drop(&mut self) {
        if let Some(c) = self.child.as_mut() {
            let _ = c.kill();
            let _ = c.wait();
        }
        if let Some(d) = &self._dir {
            let _ = std::fs::remove_dir_all(d);
        }
    }
}

/// Starts SITL if `AP_SITL_COPTER` is set. Returns the guard and the address to use.
fn start_sitl() -> (Sitl, String) {
    let Ok(bin) = std::env::var("AP_SITL_COPTER") else {
        let addr = std::env::var("AP_SITL_ADDR").unwrap_or_else(|_| "tcpout:127.0.0.1:5760".into());
        return (
            Sitl {
                child: None,
                _dir: None,
            },
            addr,
        );
    };
    // SITL writes eeprom/log files into its working directory, so give it a scratch one.
    let dir = std::env::temp_dir().join(format!("ap_mcp_sitl_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut cmd = Command::new(bin);
    cmd.current_dir(&dir)
        .args(["--model", "+", "--speedup", "1", "-I0"])
        .args(["--home", "-35.363261,149.165230,584,353"])
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    if let Ok(defaults) = std::env::var("AP_SITL_DEFAULTS") {
        cmd.args(["--defaults", &defaults]);
    }
    let child = cmd.spawn().expect("failed to start SITL");
    (
        Sitl {
            child: Some(child),
            _dir: Some(dir),
        },
        "tcpout:127.0.0.1:5760".into(),
    )
}

/// Connects, retrying while SITL is still starting up.
fn connect_with_retry(hub: &Hub, addr: &str) {
    let deadline = Instant::now() + Duration::from_secs(30);
    loop {
        match hub.connect(addr) {
            Ok(_) => return,
            Err(e) if Instant::now() > deadline => panic!("could not connect to SITL: {e}"),
            Err(_) => std::thread::sleep(Duration::from_millis(500)),
        }
    }
}

#[test]
#[ignore = "needs ArduPilot SITL; see file header"]
fn discovers_sitl_copter() {
    let (_sitl, addr) = start_sitl();
    let hub = Hub::new();
    connect_with_retry(&hub, &addr);

    let deadline = Instant::now() + Duration::from_secs(30);
    let v = loop {
        if let Some(v) = hub.vehicles().into_iter().find(|v| {
            v.latitude_deg.is_some_and(|l| l.abs() > 1.0) && v.battery_voltage_v.is_some()
        }) {
            break v;
        }
        assert!(
            Instant::now() < deadline,
            "no vehicle with a valid position within 30 s"
        );
        std::thread::sleep(Duration::from_millis(200));
    };

    assert_eq!(v.system_id, 1);
    assert_eq!(v.vehicle_type, "MAV_TYPE_QUADROTOR");
    assert_eq!(v.autopilot, "MAV_AUTOPILOT_ARDUPILOTMEGA");
    assert_eq!(v.mode, "STABILIZE");
    assert!(!v.armed);
    assert!((v.latitude_deg.unwrap() - -35.363261).abs() < 0.01);
    assert!(hub.nodes().iter().any(|n| n.kind == "vehicle"));
}
