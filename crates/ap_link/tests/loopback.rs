// SPDX-License-Identifier: GPL-3.0-or-later
//! Fake vehicle over loopback UDP: checks discovery and telemetry tracking.

use ap_link::Hub;
use mavlink::dialects::ardupilotmega::*;
use mavlink::{MavConnection, MavHeader};
use std::time::{Duration, Instant};

#[test]
fn discovers_fake_copter() {
    let port = 14999;
    let hub = Hub::new();
    hub.connect(&format!("udpin:127.0.0.1:{port}")).unwrap();

    let veh = mavlink::connect::<MavMessage>(&format!("udpout:127.0.0.1:{port}")).unwrap();
    let hdr = MavHeader {
        system_id: 1,
        component_id: 1,
        sequence: 0,
    };
    let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 5, // LOITER
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
        system_status: MavState::MAV_STATE_ACTIVE,
        mavlink_version: 3,
    });
    let vfr = MavMessage::VFR_HUD(VFR_HUD_DATA {
        airspeed: 0.0,
        groundspeed: 3.5,
        heading: 90,
        throttle: 40,
        alt: 10.0,
        climb: 1.0,
    });

    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        veh.send(&hdr, &hb).unwrap();
        veh.send(&hdr, &vfr).unwrap();
        std::thread::sleep(Duration::from_millis(100));
        if let Some(v) = hub.vehicles().first() {
            if v.groundspeed_mps.is_some() {
                assert_eq!(v.system_id, 1);
                assert_eq!(v.mode, "LOITER");
                assert!(v.armed);
                assert_eq!(v.vehicle_type, "MAV_TYPE_QUADROTOR");
                assert_eq!(v.groundspeed_mps, Some(3.5));
                return;
            }
        }
    }
    panic!("vehicle not discovered");
}

#[test]
fn sends_configured_identity() {
    let port = 14998;
    let hub = Hub::with_identity(ap_link::Identity {
        system_id: 77,
        component_id: 190,
    });
    hub.connect(&format!("udpin:127.0.0.1:{port}")).unwrap();

    let veh = mavlink::connect::<MavMessage>(&format!("udpout:127.0.0.1:{port}")).unwrap();
    let hdr = MavHeader {
        system_id: 1,
        component_id: 1,
        sequence: 0,
    };
    // Send something so the hub learns our address, then wait for its heartbeat.
    let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
        base_mode: MavModeFlag::empty(),
        system_status: MavState::MAV_STATE_STANDBY,
        mavlink_version: 3,
    });
    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        veh.send(&hdr, &hb).unwrap();
        if let Ok((h, MavMessage::HEARTBEAT(_))) = veh.recv() {
            if h.system_id == 77 {
                assert_eq!(h.component_id, 190);
                return;
            }
        }
    }
    panic!("no heartbeat with configured sysid received");
}

fn hb(t: MavType, ap: MavAutopilot) -> MavMessage {
    MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: 0,
        mavtype: t,
        autopilot: ap,
        base_mode: MavModeFlag::empty(),
        system_status: MavState::MAV_STATE_ACTIVE,
        mavlink_version: 3,
    })
}

/// Two vehicles, a companion computer sharing a vehicle's sysid, and a radio
/// that sends only RADIO_STATUS, all on one link.
#[test]
fn multiple_nodes_on_one_link() {
    let port = 14997;
    let hub = Hub::new();
    hub.connect(&format!("udpin:127.0.0.1:{port}")).unwrap();
    let tx = mavlink::connect::<MavMessage>(&format!("udpout:127.0.0.1:{port}")).unwrap();
    let h = |sys, comp| MavHeader {
        system_id: sys,
        component_id: comp,
        sequence: 0,
    };
    let radio = MavMessage::RADIO_STATUS(RADIO_STATUS_DATA {
        rxerrors: 2,
        fixed: 0,
        rssi: 150,
        remrssi: 140,
        txbuf: 90,
        noise: 30,
        remnoise: 31,
    });

    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        tx.send(
            &h(1, 1),
            &hb(
                MavType::MAV_TYPE_QUADROTOR,
                MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            ),
        )
        .unwrap();
        tx.send(
            &h(2, 1),
            &hb(
                MavType::MAV_TYPE_FIXED_WING,
                MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            ),
        )
        .unwrap();
        tx.send(
            &h(1, 191),
            &hb(
                MavType::MAV_TYPE_ONBOARD_CONTROLLER,
                MavAutopilot::MAV_AUTOPILOT_INVALID,
            ),
        )
        .unwrap();
        tx.send(&h(51, 68), &radio).unwrap();
        std::thread::sleep(Duration::from_millis(100));
        if hub.nodes().len() == 4 {
            break;
        }
    }

    let vehicles = hub.vehicles();
    assert_eq!(vehicles.len(), 2, "companion must not count as a vehicle");
    assert_eq!(vehicles[0].vehicle_type, "MAV_TYPE_QUADROTOR");
    assert_eq!(vehicles[1].vehicle_type, "MAV_TYPE_FIXED_WING");

    let nodes = hub.nodes();
    assert_eq!(nodes.len(), 4);
    let kind = |sys, comp| {
        nodes
            .iter()
            .find(|n| n.system_id == sys && n.component_id == comp)
            .unwrap()
            .kind
            .clone()
    };
    assert_eq!(kind(1, 1), "vehicle");
    assert_eq!(kind(2, 1), "vehicle");
    assert_eq!(kind(1, 191), "companion_computer");
    assert_eq!(kind(51, 68), "radio");
    let r = nodes.iter().find(|n| n.system_id == 51).unwrap();
    assert_eq!(r.radio.as_ref().unwrap().rssi, 150);
    assert!(r.heartbeat_age_s.is_none());
}

/// Fake autopilot that serves a tiny parameter table.
#[test]
fn parameter_read_set_and_list() {
    use std::sync::{Arc, Mutex};

    let port = 14996;
    let hub = Hub::new();
    hub.connect(&format!("udpin:127.0.0.1:{port}")).unwrap();

    let fake: Arc<dyn MavConnection<MavMessage> + Send + Sync> =
        Arc::from(mavlink::connect::<MavMessage>(&format!("udpout:127.0.0.1:{port}")).unwrap());
    let hdr = MavHeader {
        system_id: 1,
        component_id: 1,
        sequence: 0,
    };
    let table: Arc<Mutex<Vec<(String, f32)>>> = Arc::new(Mutex::new(vec![
        ("WPNAV_SPEED".into(), 500.0),
        ("FS_THR_ENABLE".into(), 1.0),
        ("ATC_ANG_RLL_P".into(), 4.5),
    ]));

    // Heartbeats.
    let f = fake.clone();
    std::thread::spawn(move || loop {
        let _ = f.send(
            &hdr,
            &hb(
                MavType::MAV_TYPE_QUADROTOR,
                MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            ),
        );
        std::thread::sleep(Duration::from_millis(100));
    });
    // Request handler.
    let f = fake.clone();
    let t = table.clone();
    std::thread::spawn(move || loop {
        let Ok((_, msg)) = f.recv() else { continue };
        let reply = |tab: &Vec<(String, f32)>, i: usize| {
            let (name, value) = &tab[i];
            let _ = f.send(
                &hdr,
                &MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
                    param_value: *value,
                    param_count: tab.len() as u16,
                    param_index: i as u16,
                    param_id: name.as_str().into(),
                    param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
                }),
            );
        };
        let mut tab = t.lock().unwrap();
        match msg {
            MavMessage::PARAM_REQUEST_READ(r) => {
                let name = r.param_id.to_str().unwrap().to_string();
                if let Some(i) = tab.iter().position(|(n, _)| *n == name) {
                    reply(&tab, i);
                }
            }
            MavMessage::PARAM_SET(s) => {
                let name = s.param_id.to_str().unwrap().to_string();
                if let Some(i) = tab.iter().position(|(n, _)| *n == name) {
                    tab[i].1 = s.param_value;
                    reply(&tab, i);
                }
            }
            MavMessage::PARAM_REQUEST_LIST(_) => {
                for i in 0..tab.len() {
                    reply(&tab, i);
                }
            }
            _ => {}
        }
    });

    let wait = |what: &str, mut cond: Box<dyn FnMut() -> bool>| {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !cond() {
            assert!(Instant::now() < deadline, "timed out waiting for {what}");
            std::thread::sleep(Duration::from_millis(50));
        }
    };
    let h = hub.clone();
    wait("vehicle", Box::new(move || !h.vehicles().is_empty()));
    let v = hub.vehicle_ref(None).unwrap();

    // Read one.
    hub.param_request_read(v, "WPNAV_SPEED").unwrap();
    let (h, vv) = (hub.clone(), v);
    wait(
        "WPNAV_SPEED",
        Box::new(move || h.param(vv, "WPNAV_SPEED").is_some()),
    );
    let (pv, seq0) = hub.param(v, "WPNAV_SPEED").unwrap();
    assert_eq!(pv.value, 500.0);

    // Setting an unread parameter is refused; setting a read one is confirmed.
    assert!(hub.param_set(v, "ATC_ANG_RLL_P", 5.0).is_err());
    hub.param_set(v, "WPNAV_SPEED", 600.0).unwrap();
    let (h, vv) = (hub.clone(), v);
    wait(
        "set confirmation",
        Box::new(move || h.param(vv, "WPNAV_SPEED").is_some_and(|(_, s)| s > seq0)),
    );
    assert_eq!(hub.param(v, "WPNAV_SPEED").unwrap().0.value, 600.0);

    // Full list.
    hub.param_request_list(v).unwrap();
    let (h, vv) = (hub.clone(), v);
    wait("list", Box::new(move || h.param_progress(vv).received == 3));
    let all = hub.params(v);
    assert_eq!(all.len(), 3);
    assert_eq!(all[0].name, "ATC_ANG_RLL_P");
    assert_eq!(hub.param_progress(v).total, 3);
}
