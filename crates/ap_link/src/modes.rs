// SPDX-License-Identifier: GPL-3.0-or-later
//! Flight-mode name lookup for ArduPilot vehicles.

/// Returns the ArduPilot flight mode name for a HEARTBEAT `custom_mode`,
/// given the MAV_TYPE name (e.g. "MAV_TYPE_QUADROTOR").
pub fn mode_name(mav_type: &str, custom_mode: u32) -> String {
    let table: &[(u32, &str)] = match mav_type {
        "MAV_TYPE_FIXED_WING"
        | "MAV_TYPE_VTOL_TAILSITTER_DUOROTOR"
        | "MAV_TYPE_VTOL_TAILSITTER_QUADROTOR"
        | "MAV_TYPE_VTOL_TILTROTOR"
        | "MAV_TYPE_VTOL_FIXEDROTOR"
        | "MAV_TYPE_VTOL_TAILSITTER"
        | "MAV_TYPE_VTOL_TILT_ROTOR" => PLANE,
        "MAV_TYPE_QUADROTOR"
        | "MAV_TYPE_HEXAROTOR"
        | "MAV_TYPE_OCTOROTOR"
        | "MAV_TYPE_TRICOPTER"
        | "MAV_TYPE_COAXIAL"
        | "MAV_TYPE_HELICOPTER"
        | "MAV_TYPE_DODECAROTOR"
        | "MAV_TYPE_DECAROTOR" => COPTER,
        _ => &[],
    };
    table
        .iter()
        .find(|(n, _)| *n == custom_mode)
        .map(|(_, s)| s.to_string())
        .unwrap_or_else(|| format!("MODE_{custom_mode}"))
}

fn table_for(mav_type: &str) -> &'static [(u32, &'static str)] {
    match mav_type {
        "MAV_TYPE_FIXED_WING"
        | "MAV_TYPE_VTOL_TAILSITTER_DUOROTOR"
        | "MAV_TYPE_VTOL_TAILSITTER_QUADROTOR"
        | "MAV_TYPE_VTOL_TILTROTOR"
        | "MAV_TYPE_VTOL_FIXEDROTOR"
        | "MAV_TYPE_VTOL_TAILSITTER"
        | "MAV_TYPE_VTOL_TILT_ROTOR" => PLANE,
        "MAV_TYPE_QUADROTOR"
        | "MAV_TYPE_HEXAROTOR"
        | "MAV_TYPE_OCTOROTOR"
        | "MAV_TYPE_TRICOPTER"
        | "MAV_TYPE_COAXIAL"
        | "MAV_TYPE_HELICOPTER"
        | "MAV_TYPE_DODECAROTOR"
        | "MAV_TYPE_DECAROTOR" => COPTER,
        _ => &[],
    }
}

/// Returns the custom mode number for a mode name (case-insensitive).
pub fn mode_number(mav_type: &str, name: &str) -> Option<u32> {
    table_for(mav_type)
        .iter()
        .find(|(_, n)| n.eq_ignore_ascii_case(name.trim()))
        .map(|(num, _)| *num)
}

/// Lists the known mode names for a vehicle type.
pub fn mode_names(mav_type: &str) -> Vec<&'static str> {
    table_for(mav_type).iter().map(|(_, n)| *n).collect()
}

const COPTER: &[(u32, &str)] = &[
    (0, "STABILIZE"),
    (1, "ACRO"),
    (2, "ALT_HOLD"),
    (3, "AUTO"),
    (4, "GUIDED"),
    (5, "LOITER"),
    (6, "RTL"),
    (7, "CIRCLE"),
    (9, "LAND"),
    (11, "DRIFT"),
    (13, "SPORT"),
    (14, "FLIP"),
    (15, "AUTOTUNE"),
    (16, "POSHOLD"),
    (17, "BRAKE"),
    (18, "THROW"),
    (19, "AVOID_ADSB"),
    (20, "GUIDED_NOGPS"),
    (21, "SMART_RTL"),
    (22, "FLOWHOLD"),
    (23, "FOLLOW"),
    (24, "ZIGZAG"),
    (25, "SYSTEMID"),
    (26, "AUTOROTATE"),
    (27, "AUTO_RTL"),
];

const PLANE: &[(u32, &str)] = &[
    (0, "MANUAL"),
    (1, "CIRCLE"),
    (2, "STABILIZE"),
    (3, "TRAINING"),
    (4, "ACRO"),
    (5, "FLY_BY_WIRE_A"),
    (6, "FLY_BY_WIRE_B"),
    (7, "CRUISE"),
    (8, "AUTOTUNE"),
    (10, "AUTO"),
    (11, "RTL"),
    (12, "LOITER"),
    (13, "TAKEOFF"),
    (14, "AVOID_ADSB"),
    (15, "GUIDED"),
    (17, "QSTABILIZE"),
    (18, "QHOVER"),
    (19, "QLOITER"),
    (20, "QLAND"),
    (21, "QRTL"),
    (22, "QAUTOTUNE"),
    (23, "QACRO"),
    (24, "THERMAL"),
    (25, "LOITER_ALT_QLAND"),
];
