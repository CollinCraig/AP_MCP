// SPDX-License-Identifier: GPL-3.0-or-later
//! Mission items and the name tables that make them easy to write by hand.

use mavlink::dialects::ardupilotmega::{MavCmd, MavFrame};
use num_traits::FromPrimitive;
use serde::Serialize;
use std::collections::HashMap;
use std::sync::OnceLock;

/// One mission item (a MISSION_ITEM_INT in friendlier units).
#[derive(Debug, Clone, Serialize)]
pub struct MissionItem {
    /// Position in the mission. Item 0 is the home position on ArduPilot.
    pub seq: u16,
    /// MAV_CMD number.
    pub command: u16,
    /// MAV_CMD name without the `MAV_CMD_` prefix, e.g. `NAV_WAYPOINT`.
    pub command_name: String,
    /// MAV_FRAME name without the prefix, e.g. `GLOBAL_RELATIVE_ALT`.
    pub frame: String,
    /// Command parameter 1 (meaning depends on the command).
    pub param1: f32,
    /// Command parameter 2.
    pub param2: f32,
    /// Command parameter 3.
    pub param3: f32,
    /// Command parameter 4.
    pub param4: f32,
    /// Latitude in degrees (or the command's x value).
    pub latitude_deg: f64,
    /// Longitude in degrees (or the command's y value).
    pub longitude_deg: f64,
    /// Altitude in metres, in the item's frame (or the command's z value).
    pub altitude_m: f32,
    /// Continue to the next item automatically.
    pub autocontinue: bool,
    #[serde(skip)]
    pub(crate) cmd: Option<MavCmd>,
    #[serde(skip)]
    pub(crate) frame_enum: Option<MavFrame>,
}

fn short_cmd_name(c: MavCmd) -> String {
    format!("{c:?}").trim_start_matches("MAV_CMD_").to_string()
}

fn short_frame_name(f: MavFrame) -> String {
    format!("{f:?}")
        .trim_start_matches("MAV_FRAME_")
        .to_string()
}

fn command_table() -> &'static HashMap<String, MavCmd> {
    static T: OnceLock<HashMap<String, MavCmd>> = OnceLock::new();
    T.get_or_init(|| {
        let mut m = HashMap::new();
        for id in 0..=u16::MAX {
            if let Some(c) = MavCmd::from_u16(id) {
                let name = short_cmd_name(c);
                // Also allow "WAYPOINT" for "NAV_WAYPOINT" (the first match wins).
                if let Some(alias) = name.strip_prefix("NAV_") {
                    m.entry(alias.to_string()).or_insert(c);
                }
                m.insert(name, c);
            }
        }
        m
    })
}

fn frame_table() -> &'static HashMap<String, MavFrame> {
    static T: OnceLock<HashMap<String, MavFrame>> = OnceLock::new();
    T.get_or_init(|| {
        (0..=u8::MAX)
            .filter_map(MavFrame::from_u8)
            .map(|f| (short_frame_name(f), f))
            .collect()
    })
}

/// Looks up a command by name (`WAYPOINT`, `NAV_TAKEOFF`, `MAV_CMD_DO_CHANGE_SPEED`)
/// or number.
pub fn parse_command(s: &str) -> Result<MavCmd, String> {
    let s = s.trim();
    if let Ok(n) = s.parse::<u16>() {
        return MavCmd::from_u16(n).ok_or_else(|| format!("unknown command number {n}"));
    }
    let key = s
        .to_ascii_uppercase()
        .trim_start_matches("MAV_CMD_")
        .replace(['-', ' '], "_");
    command_table()
        .get(&key)
        .copied()
        .ok_or_else(|| format!("unknown command '{s}' (examples: WAYPOINT, TAKEOFF, LAND, RETURN_TO_LAUNCH, LOITER_TIME, DO_CHANGE_SPEED)"))
}

/// Looks up a frame by name (`GLOBAL_RELATIVE_ALT`, `GLOBAL`, `MISSION`) or number.
pub fn parse_frame(s: &str) -> Result<MavFrame, String> {
    let s = s.trim();
    if let Ok(n) = s.parse::<u8>() {
        return MavFrame::from_u8(n).ok_or_else(|| format!("unknown frame number {n}"));
    }
    let key = s
        .to_ascii_uppercase()
        .trim_start_matches("MAV_FRAME_")
        .replace(['-', ' '], "_");
    frame_table()
        .get(&key)
        .copied()
        .ok_or_else(|| format!("unknown frame '{s}' (examples: GLOBAL_RELATIVE_ALT, GLOBAL, GLOBAL_TERRAIN_ALT, MISSION)"))
}

/// Builds a mission item from user-level values.
#[allow(clippy::too_many_arguments)]
pub fn build_item(
    seq: u16,
    command: &str,
    frame: Option<&str>,
    params: [f32; 4],
    latitude_deg: f64,
    longitude_deg: f64,
    altitude_m: f32,
) -> Result<MissionItem, String> {
    let cmd = parse_command(command)?;
    // Commands that carry no position use the MISSION frame; others default to
    // altitude relative to home.
    let default_frame = if (cmd as u16) < 100 || (cmd as u16) >= 30000 {
        "GLOBAL_RELATIVE_ALT"
    } else {
        "MISSION"
    };
    let f = parse_frame(frame.unwrap_or(default_frame))?;
    Ok(MissionItem {
        seq,
        command: cmd as u16,
        command_name: short_cmd_name(cmd),
        frame: short_frame_name(f),
        param1: params[0],
        param2: params[1],
        param3: params[2],
        param4: params[3],
        latitude_deg,
        longitude_deg,
        altitude_m,
        autocontinue: true,
        cmd: Some(cmd),
        frame_enum: Some(f),
    })
}

/// Converts a received MISSION_ITEM_INT.
pub(crate) fn from_wire(
    m: &mavlink::dialects::ardupilotmega::MISSION_ITEM_INT_DATA,
) -> MissionItem {
    MissionItem {
        seq: m.seq,
        command: m.command as u16,
        command_name: short_cmd_name(m.command),
        frame: short_frame_name(m.frame),
        param1: m.param1,
        param2: m.param2,
        param3: m.param3,
        param4: m.param4,
        latitude_deg: f64::from(m.x) * 1e-7,
        longitude_deg: f64::from(m.y) * 1e-7,
        altitude_m: m.z,
        autocontinue: m.autocontinue != 0,
        cmd: Some(m.command),
        frame_enum: Some(m.frame),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names() {
        assert_eq!(
            parse_command("waypoint").unwrap(),
            MavCmd::MAV_CMD_NAV_WAYPOINT
        );
        assert_eq!(
            parse_command("NAV_TAKEOFF").unwrap(),
            MavCmd::MAV_CMD_NAV_TAKEOFF
        );
        assert_eq!(
            parse_command("MAV_CMD_DO_CHANGE_SPEED").unwrap(),
            MavCmd::MAV_CMD_DO_CHANGE_SPEED
        );
        assert_eq!(
            parse_command("20").unwrap(),
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH
        );
        assert_eq!(
            parse_command("return_to_launch").unwrap(),
            MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH
        );
        assert!(parse_command("fly_away").is_err());
        assert_eq!(
            parse_frame("global_relative_alt").unwrap(),
            MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT
        );
    }

    #[test]
    fn default_frames() {
        let w = build_item(1, "WAYPOINT", None, [0.0; 4], -35.0, 149.0, 20.0).unwrap();
        assert_eq!(w.frame, "GLOBAL_RELATIVE_ALT");
        let s = build_item(
            2,
            "DO_CHANGE_SPEED",
            None,
            [1.0, 5.0, -1.0, 0.0],
            0.0,
            0.0,
            0.0,
        )
        .unwrap();
        assert_eq!(s.frame, "MISSION");
    }
}
