// SPDX-License-Identifier: GPL-3.0-or-later
//! AP_MCP: an MCP server that lets an AI assistant monitor ArduPilot vehicles.

mod meta_store;

use ap_link::{Hub, ParamMeta, ParamValue, VehicleRef};
use clap::{Parser, Subcommand};
use meta_store::MetaStore;
use rmcp::{
    handler::server::{router::tool::ToolRouter, wrapper::Parameters},
    model::{Implementation, ServerCapabilities, ServerConfig},
    tool, tool_handler, tool_router, ServerHandler, ServiceExt,
};
use schemars::JsonSchema;
use serde::Deserialize;
use std::sync::Arc;
use std::time::Duration;

#[derive(Parser)]
#[command(version, about = "MCP server for ArduPilot vehicles")]
struct Cli {
    /// Connect at startup. Either a serial port name (COM5, /dev/ttyUSB0) or a
    /// MAVLink connection string (udpin:0.0.0.0:14550, tcpout:127.0.0.1:5760).
    /// May be given more than once.
    #[arg(short, long, global = true)]
    connect: Vec<String>,
    /// Baud rate used when --connect names a serial port.
    #[arg(short, long, default_value_t = 57600, global = true)]
    baud: u32,
    /// MAVLink system id this program sends as (1-255). Must be unique on the
    /// network: Mission Planner and QGroundControl normally use 255.
    #[arg(long, default_value_t = 254, global = true, value_parser = clap::value_parser!(u8).range(1..))]
    sysid: u8,
    /// MAVLink component id this program sends as (default 190, a GCS).
    #[arg(long, default_value_t = 190, global = true)]
    compid: u8,
    /// Parameter metadata (apm.pdef.json) file, or a directory containing
    /// `<Firmware>.apm.pdef.json` (e.g. ArduCopter.apm.pdef.json). By default it is
    /// downloaded from autotest.ardupilot.org and cached for a week.
    #[arg(long, global = true)]
    param_metadata: Option<std::path::PathBuf>,
    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Subcommand)]
enum Command {
    /// Run the MCP server on stdin/stdout (default).
    Serve,
    /// List serial ports on this machine and exit.
    Ports,
}

#[derive(Deserialize, JsonSchema)]
struct ConnectArgs {
    /// Serial port name (e.g. COM5, /dev/ttyUSB0) or a MAVLink connection
    /// string such as udpin:0.0.0.0:14550 or tcpout:127.0.0.1:5760.
    address: String,
    /// Baud rate for serial ports (default 57600). Ignored for UDP/TCP.
    baud: Option<u32>,
}

#[derive(Deserialize, JsonSchema)]
struct DisconnectArgs {
    /// Link id returned by connect / list_links.
    link_id: u32,
}

#[derive(Deserialize, JsonSchema)]
struct StatusArgs {
    /// MAVLink system id of the vehicle. Optional when only one vehicle is connected.
    system_id: Option<u8>,
}

#[derive(Deserialize, JsonSchema)]
struct GetParamArgs {
    /// Parameter name, e.g. ATC_ANG_RLL_P.
    name: String,
    /// MAVLink system id of the vehicle. Optional when only one vehicle is connected.
    system_id: Option<u8>,
}

#[derive(Deserialize, JsonSchema)]
struct SetParamArgs {
    /// Parameter name, e.g. WPNAV_SPEED.
    name: String,
    /// New value.
    value: f64,
    /// MAVLink system id of the vehicle. Optional when only one vehicle is connected.
    system_id: Option<u8>,
    /// Set the value even if it is outside the documented range or not one of the
    /// documented choices. Only use if the user explicitly asked for such a value.
    force: Option<bool>,
}

#[derive(Deserialize, JsonSchema)]
struct SearchParamArgs {
    /// Words to look for in parameter names and descriptions, e.g. "battery failsafe".
    query: String,
    /// Maximum number of results (default 10).
    limit: Option<usize>,
    /// MAVLink system id of the vehicle whose firmware to search. Optional.
    system_id: Option<u8>,
    /// Firmware to search when no vehicle is connected: copter, plane, rover, sub, tracker or blimp.
    firmware: Option<String>,
}

#[derive(Deserialize, JsonSchema)]
struct ListParamArgs {
    /// Only parameters whose name starts with this prefix, e.g. "BATT_".
    prefix: Option<String>,
    /// MAVLink system id of the vehicle. Optional when only one vehicle is connected.
    system_id: Option<u8>,
}

#[derive(Clone)]
struct ApMcp {
    hub: Hub,
    meta: Arc<MetaStore>,
    tool_router: ToolRouter<Self>,
}

impl ApMcp {
    fn new(hub: Hub, meta: MetaStore) -> Self {
        Self {
            hub,
            meta: Arc::new(meta),
            tool_router: Self::tool_router(),
        }
    }

    /// Resolves a vehicle and the firmware name used for its metadata.
    fn target(&self, system_id: Option<u8>) -> Result<(VehicleRef, Option<&'static str>), String> {
        let vr = self
            .hub
            .vehicle_ref(system_id)
            .map_err(|e| format!("Error: {e}"))?;
        let fw = self
            .hub
            .vehicles()
            .iter()
            .find(|v| v.link_id == vr.link_id && v.system_id == vr.system_id)
            .and_then(|v| meta_store::firmware_for_mav_type(&v.vehicle_type));
        Ok((vr, fw))
    }

    /// Metadata for a firmware, or None (with the reason) if unavailable.
    async fn meta_for(
        &self,
        fw: Option<&'static str>,
    ) -> (Option<Arc<ap_link::Metadata>>, Option<String>) {
        match fw {
            None => (
                None,
                Some("no parameter metadata available for this vehicle type".into()),
            ),
            Some(fw) => match self.meta.get(fw).await {
                Ok(m) => (Some(m), None),
                Err(e) => (None, Some(e)),
            },
        }
    }
}

const NOT_DOCUMENTED: &str = "No documentation found for this parameter. The documentation is for the latest ArduPilot release and may not match the firmware on the vehicle (parameters get renamed or removed between versions).";

/// Polls `f` until it returns true or `timeout` passes.
async fn wait_until(timeout: Duration, mut f: impl FnMut() -> bool) -> bool {
    let deadline = tokio::time::Instant::now() + timeout;
    loop {
        if f() {
            return true;
        }
        if tokio::time::Instant::now() >= deadline {
            return false;
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
}

/// Integer-typed parameters are shown as integers.
fn display_value(p: &ParamValue) -> serde_json::Value {
    if p.param_type.contains("INT") {
        serde_json::json!(p.value.round() as i64)
    } else {
        serde_json::json!(p.value)
    }
}

fn param_json(p: &ParamValue, meta: Option<&ParamMeta>) -> serde_json::Value {
    let mut v = serde_json::json!({
        "name": p.name,
        "value": display_value(p),
        "type": p.param_type,
    });
    if let Some(m) = meta {
        v["metadata"] = serde_json::to_value(m).unwrap_or_default();
    }
    v
}

/// Reads one parameter fresh from the vehicle. Returns the value and update sequence.
async fn read_param_fresh(
    hub: &Hub,
    vr: VehicleRef,
    name: &str,
) -> Result<(ParamValue, u64), String> {
    let prior = hub.param(vr, name).map_or(0, |(_, s)| s);
    for _ in 0..3 {
        hub.param_request_read(vr, name)
            .map_err(|e| e.to_string())?;
        let h = hub.clone();
        let n = name.to_string();
        if wait_until(Duration::from_millis(1500), move || {
            h.param(vr, &n).is_some_and(|(_, s)| s > prior)
        })
        .await
        {
            return hub
                .param(vr, name)
                .ok_or_else(|| "parameter vanished".to_string());
        }
    }
    Err(format!(
        "no response for parameter {name}; it may not exist on this vehicle"
    ))
}

fn json<T: serde::Serialize>(v: &T) -> String {
    serde_json::to_string_pretty(v).unwrap_or_else(|e| format!("Error: {e}"))
}

#[tool_router(router = tool_router)]
impl ApMcp {
    /// List serial/COM ports on the user's computer (e.g. telemetry radios).
    #[tool(
        description = "List serial/COM ports available on the user's computer, e.g. SiK telemetry radios or USB-connected autopilots.",
        annotations(read_only_hint = true)
    )]
    async fn list_serial_ports(&self) -> String {
        json(&ap_link::list_serial_ports())
    }

    /// Open a MAVLink connection.
    #[tool(
        description = "Open a MAVLink connection to a vehicle via a serial port, UDP or TCP. Returns a link id. Vehicles appear in list_vehicles once their heartbeat is received (usually within a few seconds)."
    )]
    async fn connect(&self, Parameters(a): Parameters<ConnectArgs>) -> String {
        let addr = ap_link::normalize_address(&a.address, a.baud);
        match self.hub.connect(&addr) {
            Ok(id) => json(&serde_json::json!({ "link_id": id, "address": addr })),
            Err(e) => format!("Error: {e}"),
        }
    }

    /// Close a connection.
    #[tool(description = "Close a MAVLink connection previously opened with connect.")]
    async fn disconnect(&self, Parameters(a): Parameters<DisconnectArgs>) -> String {
        match self.hub.disconnect(a.link_id) {
            Ok(()) => "ok".into(),
            Err(e) => format!("Error: {e}"),
        }
    }

    /// List open links.
    #[tool(
        description = "List the currently open MAVLink connections.",
        annotations(read_only_hint = true)
    )]
    async fn list_links(&self) -> String {
        json(&self.hub.links())
    }

    /// List every MAVLink node seen.
    #[tool(
        description = "List every MAVLink node seen on the open connections, not just vehicles: autopilots, companion computers, ground stations, gimbals, cameras and telemetry radios (e.g. RSSI from SiK or DroneBridge radios). Each has a kind, system id, component id and link id. Several nodes can share a system id (e.g. an autopilot and its companion computer).",
        annotations(read_only_hint = true)
    )]
    async fn list_nodes(&self) -> String {
        json(&self.hub.nodes())
    }

    /// List discovered vehicles with their latest state.
    #[tool(
        description = "List all vehicles discovered on the open connections, with type, flight mode, armed state, position, speed, attitude, battery and GPS status.",
        annotations(read_only_hint = true)
    )]
    async fn list_vehicles(&self) -> String {
        json(&self.hub.vehicles())
    }

    /// Status of one vehicle.
    #[tool(
        description = "Get the latest status of one vehicle (read-only). system_id may be omitted if exactly one vehicle is connected.",
        annotations(read_only_hint = true)
    )]
    async fn get_status(&self, Parameters(a): Parameters<StatusArgs>) -> String {
        let vs = self.hub.vehicles();
        match a.system_id {
            Some(id) => match vs.iter().find(|v| v.system_id == id) {
                Some(v) => json(v),
                None => format!("Error: no vehicle with system_id {id}"),
            },
            None if vs.len() == 1 => json(&vs[0]),
            None if vs.is_empty() => {
                "Error: no vehicles found; use connect first and wait for a heartbeat".into()
            }
            None => "Error: multiple vehicles; specify system_id".into(),
        }
    }

    /// Read a parameter.
    #[tool(
        description = "Read one parameter from the vehicle, with its documentation (description, units, range, allowed values) when available. Parameter names are case-insensitive.",
        annotations(read_only_hint = true)
    )]
    async fn get_parameter(&self, Parameters(a): Parameters<GetParamArgs>) -> String {
        let (vr, fw) = match self.target(a.system_id) {
            Ok(t) => t,
            Err(e) => return e,
        };
        let name = a.name.trim().to_ascii_uppercase();
        let (p, _) = match read_param_fresh(&self.hub, vr, &name).await {
            Ok(p) => p,
            Err(e) => return format!("Error: {e}"),
        };
        let (meta, note) = self.meta_for(fw).await;
        let mut out = param_json(&p, meta.as_ref().and_then(|m| m.get(&name)));
        if meta.is_none() {
            out["metadata_note"] = note.unwrap_or_default().into();
        } else if meta.as_ref().and_then(|m| m.get(&name)).is_none() {
            out["metadata_note"] = NOT_DOCUMENTED.into();
        }
        json(&out)
    }

    /// Change a parameter.
    #[tool(
        description = "Change one parameter on the vehicle. ALWAYS ask the user to confirm the parameter and new value before calling this. Checks the value against the documented range and allowed values and refuses unless force is true. Returns the old and new (confirmed) value and whether a reboot is needed.",
        annotations(
            read_only_hint = false,
            destructive_hint = true,
            idempotent_hint = true
        )
    )]
    async fn set_parameter(&self, Parameters(a): Parameters<SetParamArgs>) -> String {
        let (vr, fw) = match self.target(a.system_id) {
            Ok(t) => t,
            Err(e) => return e,
        };
        let name = a.name.trim().to_ascii_uppercase();
        let (old, _) = match read_param_fresh(&self.hub, vr, &name).await {
            Ok(p) => p,
            Err(e) => return format!("Error: {e}"),
        };
        let (meta, _) = self.meta_for(fw).await;
        let mut warning = None;
        if let Some(m) = &meta {
            warning = m.check_value(&name, a.value);
            if let (Some(w), false) = (&warning, a.force.unwrap_or(false)) {
                return format!("Not set: {w}. If the user really wants this value, call again with force=true.");
            }
        }
        let before = self.hub.param_seq(vr);
        if let Err(e) = self.hub.param_set(vr, &name, a.value as f32) {
            return format!("Error: {e}");
        }
        let h = self.hub.clone();
        let n = name.clone();
        let confirmed = wait_until(Duration::from_secs(3), move || {
            h.param(vr, &n).is_some_and(|(_, s)| s > before)
        })
        .await;
        if !confirmed {
            return "Error: the vehicle did not confirm the change; read the parameter to check its value".into();
        }
        let (new, _) = self.hub.param(vr, &name).expect("just confirmed");
        let mut out = serde_json::json!({
            "name": name,
            "old_value": display_value(&old),
            "new_value": display_value(&new),
            "requested_value": a.value,
        });
        if (f64::from(new.value) - a.value).abs() > 1e-4 * a.value.abs().max(1.0) {
            out["note"] =
                "the vehicle stored a different value than requested (rounding or limits)".into();
        }
        match meta.as_ref().map(|m| m.get(&name)) {
            Some(Some(m)) if m.reboot_required => out["reboot_required"] = true.into(),
            Some(None) => out["metadata_note"] = NOT_DOCUMENTED.into(),
            _ => {}
        }
        if let Some(w) = warning {
            out["warning"] = w.into();
        }
        json(&out)
    }

    /// Search parameter documentation.
    #[tool(
        description = "Search the ArduPilot parameter documentation by words in the name or description (e.g. 'battery failsafe', 'roll tuning'). Works for the connected vehicle's firmware, or pass firmware (copter, plane, rover, sub, tracker, blimp). Returns documentation plus the current value if it has been read.",
        annotations(read_only_hint = true)
    )]
    async fn search_parameters(&self, Parameters(a): Parameters<SearchParamArgs>) -> String {
        let mut vr = None;
        let fw = match a.firmware.as_deref() {
            Some(f) => match meta_store::normalize_firmware(f) {
                Some(fw) => Some(fw),
                None => return format!("Error: unknown firmware '{f}'"),
            },
            None => match self.target(a.system_id) {
                Ok((v, fw)) => {
                    vr = Some(v);
                    fw
                }
                Err(e) => return format!("{e} (or pass firmware, e.g. copter)"),
            },
        };
        let (meta, note) = self.meta_for(fw).await;
        let Some(meta) = meta else {
            return format!("Error: {}", note.unwrap_or_default());
        };
        let hits = meta.search(&a.query, a.limit.unwrap_or(10).clamp(1, 50));
        let out: Vec<_> = hits
            .iter()
            .map(|m| {
                let mut v = serde_json::to_value(m).unwrap_or_default();
                if let Some((p, _)) = vr.and_then(|vr| self.hub.param(vr, &m.name)) {
                    v["current_value"] = display_value(&p);
                }
                v
            })
            .collect();
        json(&out)
    }

    /// List parameter values.
    #[tool(
        description = "List parameter names and current values from the vehicle, optionally only those starting with a prefix (e.g. 'BATT_'). The first call downloads the whole list, which can take a minute over a radio link; if it is not finished the result says so and you should call again.",
        annotations(read_only_hint = true)
    )]
    async fn list_parameters(&self, Parameters(a): Parameters<ListParamArgs>) -> String {
        let (vr, _) = match self.target(a.system_id) {
            Ok(t) => t,
            Err(e) => return e,
        };
        let progress = self.hub.param_progress(vr);
        let complete = |p: ap_link::ParamProgress| p.total > 0 && p.received >= p.total as usize;
        if !complete(progress) {
            // Start a download unless one is already making progress.
            if progress.received == 0 {
                if let Err(e) = self.hub.param_request_list(vr) {
                    return format!("Error: {e}");
                }
            }
            let h = self.hub.clone();
            wait_until(Duration::from_secs(40), move || {
                let p = h.param_progress(vr);
                p.total > 0 && p.received >= p.total as usize
            })
            .await;
        }
        let progress = self.hub.param_progress(vr);
        let prefix = a.prefix.unwrap_or_default().to_ascii_uppercase();
        let all = self.hub.params(vr);
        let matching: Vec<_> = all.iter().filter(|p| p.name.starts_with(&prefix)).collect();
        let shown: Vec<_> = matching
            .iter()
            .take(300)
            .map(|p| serde_json::json!({"name": p.name, "value": display_value(p)}))
            .collect();
        let mut out = serde_json::json!({
            "downloaded": progress.received,
            "total": progress.total,
            "complete": complete(progress),
            "matching": matching.len(),
            "parameters": shown,
        });
        if !complete(progress) {
            out["note"] = "download still in progress; call again to see more".into();
        }
        if matching.len() > 300 {
            out["truncated"] = "only the first 300 are shown; use a longer prefix".into();
        }
        json(&out)
    }
}

#[tool_handler(router = self.tool_router)]
impl ServerHandler for ApMcp {
    fn get_info(&self) -> ServerConfig {
        let mut info = Implementation::default();
        info.name = "ap_mcp".into();
        info.title = Some("ArduPilot MCP".into());
        info.version = env!("CARGO_PKG_VERSION").into();
        ServerConfig::new(ServerCapabilities::builder().enable_tools().build())
            .with_server_info(info)
            .with_instructions(
                "Monitors and configures ArduPilot vehicles (Copter, Plane) over MAVLink. \
                 First use list_serial_ports if the user has a telemetry radio, then connect, \
                 wait a few seconds, then list_vehicles / get_status. Use list_nodes to see \
                 other devices (companion computers, radios). Several links and several \
                 vehicles per link are supported. Parameters: search_parameters finds \
                 documented parameters, get_parameter and list_parameters read values, \
                 set_parameter changes one. Changes affect a real aircraft: ALWAYS confirm \
                 the parameter and new value with the user before set_parameter (and before \
                 any future arm or mode-change tool), prefer documented ranges, and explain \
                 the effect. No tool can arm or move a vehicle yet.",
            )
    }
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    // Logs must go to stderr: stdout carries the MCP protocol.
    tracing_subscriber::fmt()
        .with_writer(std::io::stderr)
        .with_env_filter(tracing_subscriber::EnvFilter::from_default_env())
        .init();

    if let Some(Command::Ports) = cli.command {
        for p in ap_link::list_serial_ports() {
            println!("{}\t{}", p.name, p.description);
        }
        return Ok(());
    }

    let meta = MetaStore::new(cli.param_metadata.clone());
    let hub = Hub::with_identity(ap_link::Identity {
        system_id: cli.sysid,
        component_id: cli.compid,
    });
    tracing::info!(
        "sending as MAVLink sysid {} compid {}",
        cli.sysid,
        cli.compid
    );
    for addr in &cli.connect {
        let addr = ap_link::normalize_address(addr, Some(cli.baud));
        let id = hub.connect(&addr)?;
        tracing::info!("opened link {id}: {addr}");
    }
    let service = ApMcp::new(hub, meta)
        .serve(rmcp::transport::stdio())
        .await?;
    service.waiting().await?;
    Ok(())
}
