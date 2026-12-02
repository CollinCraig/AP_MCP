// SPDX-License-Identifier: GPL-3.0-or-later
//! MAVLink link handling for AP_MCP: opens serial/UDP/TCP connections,
//! discovers vehicles via HEARTBEAT and tracks their latest telemetry.

mod metadata;
mod mission;
mod modes;

pub use metadata::{Metadata, ParamMeta};
pub use mission::{build_item, parse_command, parse_frame, MissionItem};
pub use modes::{mode_name, mode_names, mode_number};

#[allow(deprecated)]
use mavlink::dialects::ardupilotmega::{
    MavAutopilot, MavCmd, MavComponent, MavDataStream, MavFrame, MavMessage, MavMissionResult,
    MavModeFlag, MavParamType, MavState, MavType, COMMAND_INT_DATA, COMMAND_LONG_DATA,
    HEARTBEAT_DATA, MISSION_ACK_DATA, MISSION_CLEAR_ALL_DATA, MISSION_COUNT_DATA,
    MISSION_ITEM_INT_DATA, MISSION_REQUEST_INT_DATA, MISSION_REQUEST_LIST_DATA,
    PARAM_REQUEST_LIST_DATA, PARAM_REQUEST_READ_DATA, PARAM_SET_DATA, REQUEST_DATA_STREAM_DATA,
};
use mavlink::{MavConnection, MavHeader};
use serde::Serialize;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Errors from the link layer.
#[derive(Debug, thiserror::Error)]
pub enum LinkError {
    /// Opening the connection failed.
    #[error("could not open connection '{0}': {1}")]
    Open(String, std::io::Error),
    /// No link with that id.
    #[error("no link with id {0}")]
    NoSuchLink(u32),
    /// Sending a message failed.
    #[error("send failed: {0}")]
    Send(String),
    /// A request could not be matched to a vehicle or parameter.
    #[error("{0}")]
    Request(String),
}

/// A serial port found on this machine.
#[derive(Debug, Clone, Serialize)]
pub struct PortInfo {
    /// Port name to connect to (e.g. COM5 or /dev/ttyUSB0).
    pub name: String,
    /// Human-readable description (USB product/manufacturer when known).
    pub description: String,
}

/// Lists serial ports available on this machine.
pub fn list_serial_ports() -> Vec<PortInfo> {
    serialport::available_ports()
        .unwrap_or_default()
        .into_iter()
        .map(|p| {
            let description = match p.port_type {
                serialport::SerialPortType::UsbPort(u) => format!(
                    "USB {:04x}:{:04x} {} {}",
                    u.vid,
                    u.pid,
                    u.manufacturer.unwrap_or_default(),
                    u.product.unwrap_or_default()
                )
                .trim()
                .to_string(),
                serialport::SerialPortType::BluetoothPort => "Bluetooth".into(),
                serialport::SerialPortType::PciPort => "PCI".into(),
                serialport::SerialPortType::Unknown => "unknown".into(),
            };
            PortInfo {
                name: p.port_name,
                description,
            }
        })
        .collect()
}

/// Turns user input into a MAVLink connection string. Accepts full strings
/// (`udpin:0.0.0.0:14550`, `tcpout:127.0.0.1:5760`, `serial:COM5:57600`) or a
/// bare serial port name, in which case `baud` (default 57600) is used.
pub fn normalize_address(address: &str, baud: Option<u32>) -> String {
    const SCHEMES: [&str; 7] = [
        "tcpin:",
        "tcpout:",
        "udpin:",
        "udpout:",
        "udpbcast:",
        "serial:",
        "file:",
    ];
    if SCHEMES.iter().any(|s| address.starts_with(s)) {
        address.to_string()
    } else {
        format!("serial:{}:{}", address, baud.unwrap_or(57600))
    }
}

/// Latest known state of one vehicle (all fields optional until received).
#[derive(Debug, Clone, Default, Serialize)]
pub struct Vehicle {
    /// Link this vehicle was seen on.
    pub link_id: u32,
    /// MAVLink system id.
    pub system_id: u8,
    /// MAVLink component id of the autopilot (normally 1).
    pub component_id: u8,
    /// Vehicle type, e.g. MAV_TYPE_QUADROTOR.
    pub vehicle_type: String,
    /// Autopilot, e.g. MAV_AUTOPILOT_ARDUPILOTMEGA.
    pub autopilot: String,
    /// Flight mode name (ArduPilot Copter/Plane), else MODE_n.
    pub mode: String,
    /// True when motors are armed.
    pub armed: bool,
    /// MAV_STATE, e.g. MAV_STATE_STANDBY.
    pub system_status: String,
    /// Seconds since the last heartbeat.
    pub heartbeat_age_s: f32,
    /// Latitude in degrees.
    pub latitude_deg: Option<f64>,
    /// Longitude in degrees.
    pub longitude_deg: Option<f64>,
    /// Altitude above mean sea level, metres.
    pub altitude_msl_m: Option<f32>,
    /// Altitude above home, metres.
    pub altitude_rel_m: Option<f32>,
    /// Roll, degrees.
    pub roll_deg: Option<f32>,
    /// Pitch, degrees.
    pub pitch_deg: Option<f32>,
    /// Heading (compass), degrees.
    pub heading_deg: Option<u16>,
    /// Airspeed, m/s.
    pub airspeed_mps: Option<f32>,
    /// Ground speed, m/s.
    pub groundspeed_mps: Option<f32>,
    /// Climb rate, m/s.
    pub climb_mps: Option<f32>,
    /// Throttle, percent.
    pub throttle_pct: Option<u16>,
    /// Battery voltage, volts.
    pub battery_voltage_v: Option<f32>,
    /// Battery current, amps.
    pub battery_current_a: Option<f32>,
    /// Battery remaining, percent (-1 unknown).
    pub battery_remaining_pct: Option<i8>,
    /// GPS fix type, e.g. GPS_FIX_TYPE_3D_FIX.
    pub gps_fix: Option<String>,
    /// Number of satellites.
    pub gps_satellites: Option<u8>,
}

/// Latest RADIO_STATUS values from a telemetry radio (SiK, DroneBridge, ...).
#[derive(Debug, Clone, Default, Serialize)]
pub struct RadioStatus {
    /// Local RSSI (radio-specific units, 0-254).
    pub rssi: u8,
    /// Remote RSSI.
    pub remote_rssi: u8,
    /// Local noise level.
    pub noise: u8,
    /// Remote noise level.
    pub remote_noise: u8,
    /// Percent free transmit buffer.
    pub tx_buffer_pct: u8,
    /// Receive errors.
    pub rx_errors: u16,
}

/// Anything that sends MAVLink on a link: an autopilot, companion computer,
/// ground station, gimbal, camera, telemetry radio, etc. Identified by
/// (link, system id, component id).
#[derive(Debug, Clone, Default, Serialize)]
pub struct Node {
    /// Link this node was seen on.
    pub link_id: u32,
    /// MAVLink system id.
    pub system_id: u8,
    /// MAVLink component id.
    pub component_id: u8,
    /// One of: vehicle, ground_station, companion_computer, gimbal, camera,
    /// adsb, radio, other, unknown (no heartbeat seen).
    pub kind: String,
    /// MAV_TYPE from its heartbeat, if any.
    pub mav_type: Option<String>,
    /// MAV_AUTOPILOT from its heartbeat, if any.
    pub autopilot: Option<String>,
    /// Seconds since its last heartbeat (None if it never sent one).
    pub heartbeat_age_s: Option<f32>,
    /// Seconds since any message from it.
    pub last_seen_age_s: f32,
    /// Number of messages received from it.
    pub message_count: u64,
    /// Latest radio status, if it sends RADIO_STATUS.
    pub radio: Option<RadioStatus>,
}

struct Tracked {
    v: Vehicle,
    last_heartbeat: Instant,
}

struct TrackedNode {
    n: Node,
    last_seen: Instant,
    last_heartbeat: Option<Instant>,
}

#[derive(Default)]
struct State {
    vehicles: HashMap<(u32, u8), Tracked>,
    nodes: HashMap<(u32, u8, u8), TrackedNode>,
    params: HashMap<(u32, u8), ParamTable>,
    /// Latest COMMAND_ACK per (link, system, command id): (result, sequence).
    acks: HashMap<(u32, u8, u32), (String, u64)>,
    ack_seq: u64,
    status_texts: HashMap<(u32, u8), std::collections::VecDeque<StatusText>>,
    text_seq: u64,
    missions: HashMap<(u32, u8), MissionState>,
    mission_seq: u64,
}

#[derive(Default)]
struct MissionState {
    /// A download is in progress.
    downloading: bool,
    /// Item count announced by the vehicle for the current/last download.
    count: Option<u16>,
    items: HashMap<u16, MissionItem>,
    /// Items being uploaded; the vehicle requests them one by one.
    upload: Option<Vec<MissionItem>>,
    /// Latest MISSION_ACK result and the sequence number of that event.
    ack: Option<(String, u64)>,
    /// Item the vehicle reports as current.
    current: Option<u16>,
}

/// Progress of a mission download.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct MissionProgress {
    /// Items received so far.
    pub received: usize,
    /// Items the vehicle announced (None until it answers).
    pub count: Option<u16>,
    /// True when all items have arrived.
    pub complete: bool,
}

/// A STATUSTEXT message from the autopilot (pre-arm failures, warnings, ...).
#[derive(Debug, Clone, Serialize)]
pub struct StatusText {
    /// Increases with every message; use to see what is new.
    pub seq: u64,
    /// MAV_SEVERITY, e.g. MAV_SEVERITY_CRITICAL.
    pub severity: String,
    /// The message.
    pub text: String,
}

/// Identifies a sent command so its acknowledgement can be found.
#[derive(Debug, Clone, Copy)]
pub struct CommandTicket {
    command: u32,
    ack_seq_before: u64,
}

/// One parameter as last reported by the vehicle.
#[derive(Debug, Clone, Serialize)]
pub struct ParamValue {
    /// Parameter name.
    pub name: String,
    /// Current value (MAVLink carries all parameters as floats).
    pub value: f32,
    /// MAV_PARAM_TYPE, e.g. MAV_PARAM_TYPE_INT8.
    pub param_type: String,
    /// Index in the vehicle's parameter list.
    pub index: u16,
}

struct ParamEntry {
    pv: ParamValue,
    ty: MavParamType,
    seq: u64,
}

#[derive(Default)]
struct ParamTable {
    values: HashMap<String, ParamEntry>,
    count: u16,
    seq: u64,
}

/// Progress of a full parameter download.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct ParamProgress {
    /// Parameters received so far.
    pub received: usize,
    /// Total the vehicle reported (0 if unknown yet).
    pub total: u16,
}

/// Identifies one vehicle's autopilot for sending requests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VehicleRef {
    /// Link the vehicle is on.
    pub link_id: u32,
    /// MAVLink system id.
    pub system_id: u8,
    /// MAVLink component id of the autopilot.
    pub component_id: u8,
}

type Vehicles = Arc<Mutex<State>>;

fn classify(t: MavType, autopilot: MavAutopilot) -> &'static str {
    match t {
        MavType::MAV_TYPE_GCS => "ground_station",
        MavType::MAV_TYPE_ONBOARD_CONTROLLER => "companion_computer",
        MavType::MAV_TYPE_GIMBAL => "gimbal",
        MavType::MAV_TYPE_CAMERA => "camera",
        MavType::MAV_TYPE_ADSB => "adsb",
        MavType::MAV_TYPE_GENERIC if autopilot == MavAutopilot::MAV_AUTOPILOT_INVALID => "other",
        _ if autopilot != MavAutopilot::MAV_AUTOPILOT_INVALID => "vehicle",
        _ => "other",
    }
}

struct Link {
    address: String,
    stop: Arc<AtomicBool>,
    conn: Arc<dyn MavConnection<MavMessage> + Send + Sync>,
}

impl Drop for Link {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Summary of an open link.
#[derive(Debug, Clone, Serialize)]
pub struct LinkInfo {
    /// Link id used by disconnect.
    pub id: u32,
    /// MAVLink connection string.
    pub address: String,
}

/// The MAVLink identity this program uses when sending. Every node on a
/// MAVLink network should have a unique system id (Mission Planner and QGC
/// default to 255), so this is configurable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// MAVLink system id (1-255).
    pub system_id: u8,
    /// MAVLink component id.
    pub component_id: u8,
}

impl Default for Identity {
    fn default() -> Self {
        Self {
            system_id: 254,
            component_id: MavComponent::MAV_COMP_ID_MISSIONPLANNER as u8,
        }
    }
}

/// Owns all open links and the discovered vehicles.
#[derive(Clone, Default)]
pub struct Hub {
    identity: Identity,
    inner: Arc<Mutex<HubInner>>,
    vehicles: Vehicles,
}

#[derive(Default)]
struct HubInner {
    next_id: u32,
    links: HashMap<u32, Link>,
}

impl Hub {
    /// Creates an empty hub.
    pub fn new() -> Self {
        Self::default()
    }

    /// Creates an empty hub that sends with the given MAVLink identity.
    pub fn with_identity(identity: Identity) -> Self {
        Self {
            identity,
            ..Self::default()
        }
    }

    /// Opens a connection and starts background reader and heartbeat threads.
    pub fn connect(&self, address: &str) -> Result<u32, LinkError> {
        let conn = mavlink::connect::<MavMessage>(address)
            .map_err(|e| LinkError::Open(address.to_string(), e))?;
        let conn: Arc<dyn MavConnection<MavMessage> + Send + Sync> = Arc::from(conn);
        let stop = Arc::new(AtomicBool::new(false));
        let id = {
            let mut inner = self.inner.lock().unwrap();
            let id = inner.next_id;
            inner.next_id += 1;
            inner.links.insert(
                id,
                Link {
                    address: address.to_string(),
                    stop: stop.clone(),
                    conn: conn.clone(),
                },
            );
            id
        };
        spawn_heartbeat(conn.clone(), stop.clone(), self.identity);
        spawn_reader(id, conn, stop, self.vehicles.clone(), self.identity);
        Ok(id)
    }

    /// Closes a link and forgets its vehicles.
    pub fn disconnect(&self, id: u32) -> Result<(), LinkError> {
        self.inner
            .lock()
            .unwrap()
            .links
            .remove(&id)
            .ok_or(LinkError::NoSuchLink(id))?;
        {
            let mut st = self.vehicles.lock().unwrap();
            st.vehicles.retain(|(l, _), _| *l != id);
            st.nodes.retain(|(l, _, _), _| *l != id);
            st.params.retain(|(l, _), _| *l != id);
            st.acks.retain(|(l, _, _), _| *l != id);
            st.status_texts.retain(|(l, _), _| *l != id);
            st.missions.retain(|(l, _), _| *l != id);
        }
        Ok(())
    }

    /// Lists open links.
    pub fn links(&self) -> Vec<LinkInfo> {
        let mut v: Vec<_> = self
            .inner
            .lock()
            .unwrap()
            .links
            .iter()
            .map(|(id, l)| LinkInfo {
                id: *id,
                address: l.address.clone(),
            })
            .collect();
        v.sort_by_key(|l| l.id);
        v
    }

    /// Sends a message on a link, using our configured identity.
    pub fn send(&self, link_id: u32, msg: &MavMessage) -> Result<(), LinkError> {
        let conn = self
            .inner
            .lock()
            .unwrap()
            .links
            .get(&link_id)
            .ok_or(LinkError::NoSuchLink(link_id))?
            .conn
            .clone();
        conn.send(&gcs_header(self.identity), msg)
            .map(|_| ())
            .map_err(|e| LinkError::Send(e.to_string()))
    }

    /// Picks a vehicle: the one with `system_id`, or the only one connected.
    pub fn vehicle_ref(&self, system_id: Option<u8>) -> Result<VehicleRef, LinkError> {
        let vs = self.vehicles();
        let v = match system_id {
            Some(id) => vs
                .iter()
                .find(|v| v.system_id == id)
                .ok_or_else(|| LinkError::Request(format!("no vehicle with system_id {id}")))?,
            None if vs.len() == 1 => &vs[0],
            None if vs.is_empty() => {
                return Err(LinkError::Request(
                    "no vehicles found; use connect first and wait for a heartbeat".into(),
                ))
            }
            None => {
                return Err(LinkError::Request(
                    "multiple vehicles; specify system_id".into(),
                ))
            }
        };
        Ok(VehicleRef {
            link_id: v.link_id,
            system_id: v.system_id,
            component_id: v.component_id,
        })
    }

    /// Asks the vehicle to send its whole parameter list. Clears the cached
    /// table first so `param_progress` is meaningful.
    pub fn param_request_list(&self, v: VehicleRef) -> Result<(), LinkError> {
        self.vehicles
            .lock()
            .unwrap()
            .params
            .remove(&(v.link_id, v.system_id));
        self.send(
            v.link_id,
            &MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
                target_system: v.system_id,
                target_component: v.component_id,
            }),
        )
    }

    /// Asks the vehicle to send one parameter by name.
    pub fn param_request_read(&self, v: VehicleRef, name: &str) -> Result<(), LinkError> {
        self.send(
            v.link_id,
            &MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                param_index: -1,
                target_system: v.system_id,
                target_component: v.component_id,
                param_id: name.into(),
            }),
        )
    }

    /// Sets a parameter. The parameter must already be in the cache so its
    /// type is known (read it first). The vehicle confirms by sending
    /// PARAM_VALUE, which updates the cache; compare `param_seq` before and after.
    pub fn param_set(&self, v: VehicleRef, name: &str, value: f32) -> Result<(), LinkError> {
        let ty = self
            .vehicles
            .lock()
            .unwrap()
            .params
            .get(&(v.link_id, v.system_id))
            .and_then(|t| t.values.get(name))
            .map(|e| e.ty)
            .ok_or_else(|| {
                LinkError::Request(format!(
                    "parameter {name} has not been read yet; read it first"
                ))
            })?;
        self.send(
            v.link_id,
            &MavMessage::PARAM_SET(PARAM_SET_DATA {
                param_value: value,
                target_system: v.system_id,
                target_component: v.component_id,
                param_id: name.into(),
                param_type: ty,
            }),
        )
    }

    /// Latest cached value of a parameter and the sequence number of the update
    /// that set it (increases with every PARAM_VALUE received).
    pub fn param(&self, v: VehicleRef, name: &str) -> Option<(ParamValue, u64)> {
        self.vehicles
            .lock()
            .unwrap()
            .params
            .get(&(v.link_id, v.system_id))
            .and_then(|t| t.values.get(name))
            .map(|e| (e.pv.clone(), e.seq))
    }

    /// Sequence number of the most recent PARAM_VALUE from this vehicle.
    pub fn param_seq(&self, v: VehicleRef) -> u64 {
        self.vehicles
            .lock()
            .unwrap()
            .params
            .get(&(v.link_id, v.system_id))
            .map_or(0, |t| t.seq)
    }

    /// All cached parameters, sorted by name.
    pub fn params(&self, v: VehicleRef) -> Vec<ParamValue> {
        let mut out: Vec<_> = self
            .vehicles
            .lock()
            .unwrap()
            .params
            .get(&(v.link_id, v.system_id))
            .map(|t| t.values.values().map(|e| e.pv.clone()).collect())
            .unwrap_or_default();
        out.sort_by(|a, b| a.name.cmp(&b.name));
        out
    }

    /// How much of the parameter list has been received.
    pub fn param_progress(&self, v: VehicleRef) -> ParamProgress {
        let st = self.vehicles.lock().unwrap();
        match st.params.get(&(v.link_id, v.system_id)) {
            Some(t) => ParamProgress {
                received: t.values.len(),
                total: t.count,
            },
            None => ParamProgress {
                received: 0,
                total: 0,
            },
        }
    }

    fn command_ticket(&self, v: VehicleRef, cmd: MavCmd) -> CommandTicket {
        CommandTicket {
            command: cmd as u32,
            ack_seq_before: self
                .vehicles
                .lock()
                .unwrap()
                .acks
                .get(&(v.link_id, v.system_id, cmd as u32))
                .map_or(0, |(_, s)| *s),
        }
    }

    fn send_command_long(
        &self,
        v: VehicleRef,
        cmd: MavCmd,
        p: [f32; 7],
    ) -> Result<CommandTicket, LinkError> {
        let ticket = self.command_ticket(v, cmd);
        self.send(
            v.link_id,
            &MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
                param1: p[0],
                param2: p[1],
                param3: p[2],
                param4: p[3],
                param5: p[4],
                param6: p[5],
                param7: p[6],
                command: cmd,
                target_system: v.system_id,
                target_component: v.component_id,
                confirmation: 0,
            }),
        )?;
        Ok(ticket)
    }

    /// Arms (`true`) or disarms (`false`) the vehicle. Never forces.
    pub fn arm(&self, v: VehicleRef, arm: bool) -> Result<CommandTicket, LinkError> {
        let flag = if arm { 1.0 } else { 0.0 };
        self.send_command_long(
            v,
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            [flag, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Requests a flight mode by ArduPilot custom mode number.
    pub fn set_mode(&self, v: VehicleRef, custom_mode: u32) -> Result<CommandTicket, LinkError> {
        self.send_command_long(
            v,
            MavCmd::MAV_CMD_DO_SET_MODE,
            [1.0, custom_mode as f32, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// Copter takeoff to `altitude_m` above the home/takeoff point (vehicle must be armed in GUIDED).
    pub fn takeoff(&self, v: VehicleRef, altitude_m: f32) -> Result<CommandTicket, LinkError> {
        self.send_command_long(
            v,
            MavCmd::MAV_CMD_NAV_TAKEOFF,
            [0.0, 0.0, 0.0, f32::NAN, 0.0, 0.0, altitude_m],
        )
    }

    /// Guided-mode goto: lat/lon in degrees, altitude in metres above home.
    pub fn goto(
        &self,
        v: VehicleRef,
        lat_deg: f64,
        lon_deg: f64,
        alt_rel_m: f32,
    ) -> Result<CommandTicket, LinkError> {
        let ticket = self.command_ticket(v, MavCmd::MAV_CMD_DO_REPOSITION);
        self.send(
            v.link_id,
            &MavMessage::COMMAND_INT(COMMAND_INT_DATA {
                param1: -1.0,
                param2: 0.0,
                param3: 0.0,
                param4: f32::NAN,
                x: (lat_deg * 1e7).round() as i32,
                y: (lon_deg * 1e7).round() as i32,
                z: alt_rel_m,
                command: MavCmd::MAV_CMD_DO_REPOSITION,
                target_system: v.system_id,
                target_component: v.component_id,
                frame: MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT,
                current: 0,
                autocontinue: 0,
            }),
        )?;
        Ok(ticket)
    }

    /// The vehicle's answer to a command, if it has arrived (e.g. `MAV_RESULT_ACCEPTED`).
    pub fn command_result(&self, v: VehicleRef, t: CommandTicket) -> Option<String> {
        self.vehicles
            .lock()
            .unwrap()
            .acks
            .get(&(v.link_id, v.system_id, t.command))
            .filter(|(_, s)| *s > t.ack_seq_before)
            .map(|(r, _)| r.clone())
    }

    /// Recent STATUSTEXT messages from the vehicle, oldest first.
    pub fn status_texts(&self, v: VehicleRef, max: usize) -> Vec<StatusText> {
        let st = self.vehicles.lock().unwrap();
        let Some(q) = st.status_texts.get(&(v.link_id, v.system_id)) else {
            return Vec::new();
        };
        let skip = q.len().saturating_sub(max);
        q.iter().skip(skip).cloned().collect()
    }

    /// Sequence number of the newest STATUSTEXT (0 if none).
    pub fn status_text_seq(&self, v: VehicleRef) -> u64 {
        self.vehicles
            .lock()
            .unwrap()
            .status_texts
            .get(&(v.link_id, v.system_id))
            .and_then(|q| q.back())
            .map_or(0, |t| t.seq)
    }

    /// Starts downloading the mission from the vehicle. Follow with `mission_progress`
    /// and `mission_items`. Item 0 is the home position.
    pub fn mission_request_download(&self, v: VehicleRef) -> Result<(), LinkError> {
        {
            let mut st = self.vehicles.lock().unwrap();
            let m = st.missions.entry((v.link_id, v.system_id)).or_default();
            m.downloading = true;
            m.count = None;
            m.items.clear();
        }
        self.send(
            v.link_id,
            &MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA {
                target_system: v.system_id,
                target_component: v.component_id,
            }),
        )
    }

    /// How much of the mission download has arrived.
    pub fn mission_progress(&self, v: VehicleRef) -> MissionProgress {
        let st = self.vehicles.lock().unwrap();
        match st.missions.get(&(v.link_id, v.system_id)) {
            Some(m) => MissionProgress {
                received: m.items.len(),
                count: m.count,
                complete: !m.downloading && m.count.is_some_and(|c| m.items.len() >= c as usize),
            },
            None => MissionProgress {
                received: 0,
                count: None,
                complete: false,
            },
        }
    }

    /// Downloaded mission items, ordered by sequence number.
    pub fn mission_items(&self, v: VehicleRef) -> Vec<MissionItem> {
        let st = self.vehicles.lock().unwrap();
        let mut items: Vec<_> = st
            .missions
            .get(&(v.link_id, v.system_id))
            .map(|m| m.items.values().cloned().collect())
            .unwrap_or_default();
        items.sort_by_key(|i| i.seq);
        items
    }

    /// Uploads a mission, replacing the one on the vehicle. `items` must be in
    /// order with `seq` 0, 1, 2... where item 0 is the home position. The vehicle
    /// then requests each item; watch for the result with `mission_ack`.
    pub fn mission_upload(&self, v: VehicleRef, items: Vec<MissionItem>) -> Result<u64, LinkError> {
        let count = u16::try_from(items.len())
            .map_err(|_| LinkError::Request("mission too long".into()))?;
        let before = {
            let mut st = self.vehicles.lock().unwrap();
            let before = st.mission_seq;
            let m = st.missions.entry((v.link_id, v.system_id)).or_default();
            m.upload = Some(items);
            before
        };
        self.send(
            v.link_id,
            &MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                count,
                target_system: v.system_id,
                target_component: v.component_id,
            }),
        )?;
        Ok(before)
    }

    /// Erases the vehicle's mission. Returns a marker for `mission_ack`.
    pub fn mission_clear(&self, v: VehicleRef) -> Result<u64, LinkError> {
        let before = self.vehicles.lock().unwrap().mission_seq;
        self.send(
            v.link_id,
            &MavMessage::MISSION_CLEAR_ALL(MISSION_CLEAR_ALL_DATA {
                target_system: v.system_id,
                target_component: v.component_id,
            }),
        )?;
        Ok(before)
    }

    /// Makes `seq` the current mission item (MAV_CMD_DO_SET_MISSION_CURRENT).
    pub fn mission_set_current(&self, v: VehicleRef, seq: u16) -> Result<CommandTicket, LinkError> {
        self.send_command_long(
            v,
            MavCmd::MAV_CMD_DO_SET_MISSION_CURRENT,
            [f32::from(seq), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
    }

    /// The vehicle's MISSION_ACK result (e.g. `MAV_MISSION_ACCEPTED`) if one arrived
    /// after the marker returned by `mission_upload` or `mission_clear`.
    pub fn mission_ack(&self, v: VehicleRef, since: u64) -> Option<String> {
        self.vehicles
            .lock()
            .unwrap()
            .missions
            .get(&(v.link_id, v.system_id))
            .and_then(|m| m.ack.clone())
            .filter(|(_, s)| *s > since)
            .map(|(r, _)| r)
    }

    /// The mission item the vehicle reports as current.
    pub fn mission_current(&self, v: VehicleRef) -> Option<u16> {
        self.vehicles
            .lock()
            .unwrap()
            .missions
            .get(&(v.link_id, v.system_id))
            .and_then(|m| m.current)
    }

    /// Returns a snapshot of all known vehicles (autopilots seen via heartbeat).
    pub fn vehicles(&self) -> Vec<Vehicle> {
        let mut v: Vec<_> = self
            .vehicles
            .lock()
            .unwrap()
            .vehicles
            .values()
            .map(|t| {
                let mut v = t.v.clone();
                v.heartbeat_age_s = t.last_heartbeat.elapsed().as_secs_f32();
                v
            })
            .collect();
        v.sort_by_key(|v| (v.link_id, v.system_id));
        v
    }

    /// Returns a snapshot of every node (autopilot, companion computer,
    /// ground station, radio, ...) seen on any link.
    pub fn nodes(&self) -> Vec<Node> {
        let mut v: Vec<_> = self
            .vehicles
            .lock()
            .unwrap()
            .nodes
            .values()
            .map(|t| {
                let mut n = t.n.clone();
                n.heartbeat_age_s = t.last_heartbeat.map(|h| h.elapsed().as_secs_f32());
                n.last_seen_age_s = t.last_seen.elapsed().as_secs_f32();
                n
            })
            .collect();
        v.sort_by_key(|n| (n.link_id, n.system_id, n.component_id));
        v
    }
}

fn gcs_header(id: Identity) -> MavHeader {
    MavHeader {
        sequence: 0,
        system_id: id.system_id as u32,
        component_id: id.component_id,
    }
}

fn spawn_heartbeat(
    conn: Arc<dyn MavConnection<MavMessage> + Send + Sync>,
    stop: Arc<AtomicBool>,
    me: Identity,
) {
    std::thread::spawn(move || {
        let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_GCS,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: MavModeFlag::empty(),
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        });
        while !stop.load(Ordering::Relaxed) {
            if let Err(e) = conn.send(&gcs_header(me), &hb) {
                tracing::debug!("heartbeat send failed: {e}");
            }
            std::thread::sleep(Duration::from_secs(1));
        }
    });
}

#[allow(deprecated)] // REQUEST_DATA_STREAM is superseded but still the simplest way to get ArduPilot streaming.
fn request_streams(
    conn: &(dyn MavConnection<MavMessage> + Send + Sync),
    me: Identity,
    sysid: u8,
    compid: u8,
) {
    let req = MavMessage::REQUEST_DATA_STREAM(REQUEST_DATA_STREAM_DATA {
        req_message_rate: 4,
        target_system: sysid,
        target_component: compid,
        req_stream_id: MavDataStream::MAV_DATA_STREAM_ALL,
        start_stop: 1,
    });
    let _ = conn.send(&gcs_header(me), &req);
}

fn mission_request(sys: u8, comp: u8, seq: u16) -> MavMessage {
    MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA {
        seq,
        target_system: sys,
        target_component: comp,
    })
}

fn mission_ack(sys: u8, comp: u8) -> MavMessage {
    MavMessage::MISSION_ACK(MISSION_ACK_DATA {
        target_system: sys,
        target_component: comp,
        mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
    })
}

fn mission_item_msg(i: &MissionItem, sys: u8, comp: u8) -> MavMessage {
    MavMessage::MISSION_ITEM_INT(MISSION_ITEM_INT_DATA {
        param1: i.param1,
        param2: i.param2,
        param3: i.param3,
        param4: i.param4,
        x: (i.latitude_deg * 1e7).round() as i32,
        y: (i.longitude_deg * 1e7).round() as i32,
        z: i.altitude_m,
        seq: i.seq,
        command: i.cmd.unwrap_or(MavCmd::MAV_CMD_NAV_WAYPOINT),
        target_system: sys,
        target_component: comp,
        frame: i
            .frame_enum
            .unwrap_or(MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT),
        current: 0,
        autocontinue: u8::from(i.autocontinue),
    })
}

#[allow(deprecated)] // legacy MISSION_REQUEST must still be answered
fn spawn_reader(
    link_id: u32,
    conn: Arc<dyn MavConnection<MavMessage> + Send + Sync>,
    stop: Arc<AtomicBool>,
    vehicles: Vehicles,
    me: Identity,
) {
    std::thread::spawn(move || {
        let mut warned_conflict = false;
        while !stop.load(Ordering::Relaxed) {
            let (hdr, msg) = match conn.recv() {
                Ok(m) => m,
                Err(e) => {
                    tracing::debug!("recv error on link {link_id}: {e}");
                    std::thread::sleep(Duration::from_millis(100));
                    continue;
                }
            };
            // Vehicles with system ids above 255 (MAVLink 2 extension) are not supported.
            let Ok(sysid) = u8::try_from(hdr.system_id) else {
                continue;
            };
            if sysid == me.system_id && hdr.component_id == me.component_id && !warned_conflict {
                warned_conflict = true;
                tracing::warn!(
                    "another node on link {link_id} uses our MAVLink id {}:{}; pick a different --sysid",
                    me.system_id,
                    me.component_id
                );
            }
            let mut new_vehicle = false;
            let mut replies: Vec<MavMessage> = Vec::new();
            {
                let mut st = vehicles.lock().unwrap();
                // Record every sender, not only vehicles.
                let node = st
                    .nodes
                    .entry((link_id, sysid, hdr.component_id))
                    .or_insert_with(|| TrackedNode {
                        n: Node {
                            link_id,
                            system_id: sysid,
                            component_id: hdr.component_id,
                            kind: "unknown".into(),
                            ..Default::default()
                        },
                        last_seen: Instant::now(),
                        last_heartbeat: None,
                    });
                node.last_seen = Instant::now();
                node.n.message_count += 1;
                match &msg {
                    MavMessage::HEARTBEAT(h) => {
                        node.n.kind = classify(h.mavtype, h.autopilot).into();
                        node.n.mav_type = Some(format!("{:?}", h.mavtype));
                        node.n.autopilot = Some(format!("{:?}", h.autopilot));
                        node.last_heartbeat = Some(Instant::now());
                    }
                    MavMessage::RADIO_STATUS(r) => {
                        if node.n.kind == "unknown" {
                            node.n.kind = "radio".into();
                        }
                        node.n.radio = Some(RadioStatus {
                            rssi: r.rssi,
                            remote_rssi: r.remrssi,
                            noise: r.noise,
                            remote_noise: r.remnoise,
                            tx_buffer_pct: r.txbuf,
                            rx_errors: r.rxerrors,
                        });
                    }
                    _ => {}
                }
                let is_vehicle = node.n.kind == "vehicle";

                let from_autopilot = st
                    .vehicles
                    .get(&(link_id, sysid))
                    .is_some_and(|t| t.v.component_id == hdr.component_id);
                if let (MavMessage::COMMAND_ACK(a), true) = (&msg, from_autopilot) {
                    st.ack_seq += 1;
                    let seq = st.ack_seq;
                    st.acks.insert(
                        (link_id, sysid, a.command as u32),
                        (format!("{:?}", a.result), seq),
                    );
                }
                if let (MavMessage::STATUSTEXT(t), true) = (&msg, from_autopilot) {
                    let text = t.text.to_str().unwrap_or_default().to_string();
                    st.text_seq += 1;
                    let seq = st.text_seq;
                    let q = st.status_texts.entry((link_id, sysid)).or_default();
                    q.push_back(StatusText {
                        seq,
                        severity: format!("{:?}", t.severity),
                        text,
                    });
                    while q.len() > 100 {
                        q.pop_front();
                    }
                }
                if from_autopilot {
                    let (tsys, tcomp) = (sysid, hdr.component_id);
                    match &msg {
                        MavMessage::MISSION_COUNT(c) => {
                            let m = st.missions.entry((link_id, sysid)).or_default();
                            if m.downloading {
                                m.count = Some(c.count);
                                m.items.clear();
                                if c.count == 0 {
                                    m.downloading = false;
                                    replies.push(mission_ack(tsys, tcomp));
                                } else {
                                    replies.push(mission_request(tsys, tcomp, 0));
                                }
                            }
                        }
                        MavMessage::MISSION_ITEM_INT(i) => {
                            let m = st.missions.entry((link_id, sysid)).or_default();
                            if let (true, Some(count)) = (m.downloading, m.count) {
                                if i.seq < count {
                                    m.items.insert(i.seq, mission::from_wire(i));
                                }
                                if m.items.len() >= count as usize {
                                    m.downloading = false;
                                    replies.push(mission_ack(tsys, tcomp));
                                } else if let Some(next) =
                                    (0..count).find(|n| !m.items.contains_key(n))
                                {
                                    replies.push(mission_request(tsys, tcomp, next));
                                }
                            }
                        }
                        // ArduPilot asks with the legacy MISSION_REQUEST until it has seen
                        // an INT message from us; answering with an INT item is accepted.
                        MavMessage::MISSION_REQUEST(r) => {
                            if let Some(item) = st
                                .missions
                                .get(&(link_id, sysid))
                                .and_then(|m| m.upload.as_ref())
                                .and_then(|u| u.get(r.seq as usize))
                            {
                                replies.push(mission_item_msg(item, tsys, tcomp));
                            }
                        }
                        MavMessage::MISSION_REQUEST_INT(r) => {
                            if let Some(item) = st
                                .missions
                                .get(&(link_id, sysid))
                                .and_then(|m| m.upload.as_ref())
                                .and_then(|u| u.get(r.seq as usize))
                            {
                                replies.push(mission_item_msg(item, tsys, tcomp));
                            }
                        }
                        MavMessage::MISSION_ACK(a) => {
                            st.mission_seq += 1;
                            let seq = st.mission_seq;
                            let m = st.missions.entry((link_id, sysid)).or_default();
                            // Only an ack during an upload is a result; the vehicle also
                            // acks messages we send while clearing.
                            m.ack = Some((format!("{:?}", a.mavtype), seq));
                            m.upload = None;
                        }
                        MavMessage::MISSION_CURRENT(c) => {
                            st.missions.entry((link_id, sysid)).or_default().current = Some(c.seq);
                        }
                        _ => {}
                    }
                }
                if let MavMessage::PARAM_VALUE(p) = &msg {
                    if st
                        .vehicles
                        .get(&(link_id, sysid))
                        .is_some_and(|t| t.v.component_id == hdr.component_id)
                    {
                        let name = p.param_id.to_str().unwrap_or_default().to_string();
                        let table = st.params.entry((link_id, sysid)).or_default();
                        table.seq += 1;
                        table.count = p.param_count;
                        let seq = table.seq;
                        table.values.insert(
                            name.clone(),
                            ParamEntry {
                                pv: ParamValue {
                                    name,
                                    value: p.param_value,
                                    param_type: format!("{:?}", p.param_type),
                                    index: p.param_index,
                                },
                                ty: p.param_type,
                                seq,
                            },
                        );
                    }
                }
                if let MavMessage::HEARTBEAT(h) = &msg {
                    if is_vehicle {
                        let t = st.vehicles.entry((link_id, sysid)).or_insert_with(|| {
                            new_vehicle = true;
                            Tracked {
                                v: Vehicle {
                                    link_id,
                                    system_id: sysid,
                                    component_id: hdr.component_id,
                                    ..Default::default()
                                },
                                last_heartbeat: Instant::now(),
                            }
                        });
                        let ty = format!("{:?}", h.mavtype);
                        t.v.mode = modes::mode_name(&ty, h.custom_mode);
                        t.v.vehicle_type = ty;
                        t.v.autopilot = format!("{:?}", h.autopilot);
                        t.v.armed = h
                            .base_mode
                            .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
                        t.v.system_status = format!("{:?}", h.system_status);
                        t.last_heartbeat = Instant::now();
                    }
                } else if let Some(t) = st.vehicles.get_mut(&(link_id, sysid)) {
                    // Telemetry only from the autopilot component, so a companion
                    // computer with the same system id cannot overwrite it.
                    if t.v.component_id == hdr.component_id {
                        update_telemetry(&mut t.v, &msg);
                    }
                }
            }
            for r in &replies {
                let _ = conn.send(&gcs_header(me), r);
            }
            if new_vehicle {
                tracing::info!("discovered vehicle sysid {} on link {link_id}", sysid);
                request_streams(conn.as_ref(), me, sysid, hdr.component_id);
            }
        }
    });
}

fn update_telemetry(v: &mut Vehicle, msg: &MavMessage) {
    match msg {
        MavMessage::GLOBAL_POSITION_INT(m) => {
            v.latitude_deg = Some(m.lat as f64 * 1e-7);
            v.longitude_deg = Some(m.lon as f64 * 1e-7);
            v.altitude_msl_m = Some(m.alt as f32 * 1e-3);
            v.altitude_rel_m = Some(m.relative_alt as f32 * 1e-3);
            v.heading_deg = Some(m.hdg / 100);
        }
        MavMessage::ATTITUDE(m) => {
            v.roll_deg = Some(m.roll.to_degrees());
            v.pitch_deg = Some(m.pitch.to_degrees());
        }
        MavMessage::VFR_HUD(m) => {
            v.airspeed_mps = Some(m.airspeed);
            v.groundspeed_mps = Some(m.groundspeed);
            v.climb_mps = Some(m.climb);
            v.throttle_pct = Some(m.throttle);
        }
        MavMessage::SYS_STATUS(m) => {
            v.battery_voltage_v =
                (m.voltage_battery != u16::MAX).then_some(m.voltage_battery as f32 * 1e-3);
            v.battery_current_a =
                (m.current_battery >= 0).then_some(m.current_battery as f32 * 1e-2);
            v.battery_remaining_pct = Some(m.battery_remaining);
        }
        MavMessage::GPS_RAW_INT(m) => {
            v.gps_fix = Some(format!("{:?}", m.fix_type));
            v.gps_satellites = (m.satellites_visible != u8::MAX).then_some(m.satellites_visible);
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize() {
        assert_eq!(normalize_address("COM5", None), "serial:COM5:57600");
        assert_eq!(
            normalize_address("/dev/ttyUSB0", Some(115200)),
            "serial:/dev/ttyUSB0:115200"
        );
        assert_eq!(
            normalize_address("udpin:0.0.0.0:14550", None),
            "udpin:0.0.0.0:14550"
        );
    }

    #[test]
    fn modes() {
        assert_eq!(modes::mode_name("MAV_TYPE_QUADROTOR", 5), "LOITER");
        assert_eq!(modes::mode_name("MAV_TYPE_FIXED_WING", 10), "AUTO");
        assert_eq!(modes::mode_name("MAV_TYPE_QUADROTOR", 99), "MODE_99");
    }
}
