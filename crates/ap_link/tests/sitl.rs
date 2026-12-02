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

#[test]
#[ignore = "needs ArduPilot SITL; see file header"]
fn sitl_parameter_read_set_list() {
    let (_sitl, addr) = start_sitl();
    let hub = Hub::new();
    connect_with_retry(&hub, &addr);

    let deadline = Instant::now() + Duration::from_secs(30);
    while hub.vehicles().is_empty() {
        assert!(Instant::now() < deadline, "no vehicle");
        std::thread::sleep(Duration::from_millis(200));
    }
    let v = hub.vehicle_ref(None).unwrap();

    let wait = |what: &str, cond: &dyn Fn() -> bool| {
        let deadline = Instant::now() + Duration::from_secs(30);
        while !cond() {
            assert!(Instant::now() < deadline, "timed out waiting for {what}");
            std::thread::sleep(Duration::from_millis(100));
        }
    };

    // Read, change, confirm, restore (ANGLE_MAX exists in all Copter versions).
    hub.param_request_read(v, "ANGLE_MAX").unwrap();
    wait("ANGLE_MAX", &|| hub.param(v, "ANGLE_MAX").is_some());
    let (orig, _) = hub.param(v, "ANGLE_MAX").unwrap();
    let new_value = if orig.value == 4000.0 { 3500.0 } else { 4000.0 };
    let before = hub.param_seq(v);
    hub.param_set(v, "ANGLE_MAX", new_value).unwrap();
    wait("set confirmation", &|| hub.param_seq(v) > before);
    assert_eq!(hub.param(v, "ANGLE_MAX").unwrap().0.value, new_value);

    // Whole list.
    hub.param_request_list(v).unwrap();
    wait("full list", &|| {
        let p = hub.param_progress(v);
        p.total > 0 && p.received >= p.total as usize
    });
    assert!(hub.params(v).len() > 500);
    assert_eq!(hub.param(v, "ANGLE_MAX").unwrap().0.value, new_value);
}

#[test]
#[ignore = "needs ArduPilot SITL; flies a simulated copter (takes a few minutes)"]
fn sitl_arm_takeoff_goto_rtl() {
    let (_sitl, addr) = start_sitl();
    let hub = Hub::new();
    connect_with_retry(&hub, &addr);

    let wait = |what: &str, secs: u64, cond: &dyn Fn() -> bool| {
        let deadline = Instant::now() + Duration::from_secs(secs);
        while !cond() {
            assert!(Instant::now() < deadline, "timed out waiting for {what}");
            std::thread::sleep(Duration::from_millis(200));
        }
    };
    wait("vehicle", 30, &|| !hub.vehicles().is_empty());
    let v = hub.vehicle_ref(None).unwrap();
    let state = || hub.vehicles().remove(0);

    let guided = ap_link::mode_number("MAV_TYPE_QUADROTOR", "GUIDED").unwrap();
    let rtl = ap_link::mode_number("MAV_TYPE_QUADROTOR", "RTL").unwrap();
    // GUIDED and arming are only accepted once the EKF has a position, which takes
    // a while after boot, so keep asking until both hold.
    let deadline = Instant::now() + Duration::from_secs(150);
    while !(state().armed && state().mode == "GUIDED") {
        assert!(
            Instant::now() < deadline,
            "could not arm in GUIDED: mode {}, messages {:?}",
            state().mode,
            hub.status_texts(v, 5)
        );
        if state().mode != "GUIDED" {
            hub.set_mode(v, guided).unwrap();
        } else {
            hub.arm(v, true).unwrap();
        }
        std::thread::sleep(Duration::from_secs(2));
    }

    let t = hub.takeoff(v, 10.0).unwrap();
    let deadline = Instant::now() + Duration::from_secs(60);
    while state().altitude_rel_m.unwrap_or(0.0) <= 8.0 {
        assert!(
            Instant::now() < deadline,
            "no climb: ack {:?}, mode {:?}, armed {}, messages {:?}",
            hub.command_result(v, t),
            state().mode,
            state().armed,
            hub.status_texts(v, 8)
        );
        std::thread::sleep(Duration::from_millis(200));
    }

    // Move about 40 m north-east and check we get there.
    let (lat, lon) = (
        state().latitude_deg.unwrap(),
        state().longitude_deg.unwrap(),
    );
    hub.goto(v, lat + 0.0003, lon + 0.0003, 12.0).unwrap();
    wait("goto", 60, &|| {
        let s = state();
        s.latitude_deg
            .is_some_and(|l| (l - (lat + 0.0003)).abs() < 0.00005)
            && s.longitude_deg
                .is_some_and(|l| (l - (lon + 0.0003)).abs() < 0.00005)
    });

    hub.set_mode(v, rtl).unwrap();
    wait("RTL", 10, &|| state().mode == "RTL");
    wait("landing and disarm", 120, &|| !state().armed);
}

#[test]
#[ignore = "needs ArduPilot SITL; see file header"]
fn sitl_mission_upload_download() {
    let (_sitl, addr) = start_sitl();
    let hub = Hub::new();
    connect_with_retry(&hub, &addr);
    let deadline = Instant::now() + Duration::from_secs(30);
    while hub.vehicles().is_empty() {
        assert!(Instant::now() < deadline, "no vehicle");
        std::thread::sleep(Duration::from_millis(200));
    }
    let v = hub.vehicle_ref(None).unwrap();
    let wait = |what: &str, cond: &dyn Fn() -> bool| {
        let deadline = Instant::now() + Duration::from_secs(30);
        while !cond() {
            assert!(Instant::now() < deadline, "timed out waiting for {what}");
            std::thread::sleep(Duration::from_millis(100));
        }
    };

    let item = |seq, cmd: &str, lat, lon, alt| {
        ap_link::build_item(seq, cmd, None, [0.0; 4], lat, lon, alt).unwrap()
    };
    let items = vec![
        // Home placeholder: ArduPilot expects item 0 in the GLOBAL frame.
        ap_link::build_item(
            0,
            "WAYPOINT",
            Some("GLOBAL"),
            [0.0; 4],
            -35.363261,
            149.16523,
            0.0,
        )
        .unwrap(),
        item(1, "TAKEOFF", 0.0, 0.0, 15.0),
        item(2, "WAYPOINT", -35.3629, 149.1655, 20.0),
        item(3, "RETURN_TO_LAUNCH", 0.0, 0.0, 0.0),
    ];
    // A freshly booted ArduPilot answers NO_SPACE to uploads for the first few seconds.
    std::thread::sleep(Duration::from_secs(8));
    let marker = hub.mission_upload(v, items).unwrap();
    wait("upload ack", &|| hub.mission_ack(v, marker).is_some());
    assert_eq!(hub.mission_ack(v, marker).unwrap(), "MAV_MISSION_ACCEPTED");

    hub.mission_request_download(v).unwrap();
    wait("download", &|| hub.mission_progress(v).complete);
    let got = hub.mission_items(v);
    assert_eq!(got.len(), 4);
    assert_eq!(got[1].command_name, "NAV_TAKEOFF");
    assert_eq!(got[1].altitude_m, 15.0);
    assert_eq!(got[2].command_name, "NAV_WAYPOINT");
    assert!((got[2].latitude_deg - -35.3629).abs() < 1e-6);
    assert_eq!(got[3].command_name, "NAV_RETURN_TO_LAUNCH");

    let marker = hub.mission_clear(v).unwrap();
    wait("clear ack", &|| hub.mission_ack(v, marker).is_some());
    hub.mission_request_download(v).unwrap();
    wait("empty download", &|| hub.mission_progress(v).complete);
    assert!(hub.mission_items(v).len() <= 1, "only home may remain");
}
