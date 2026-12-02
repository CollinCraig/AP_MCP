// SPDX-License-Identifier: GPL-3.0-or-later
//! AP_MCP: an MCP server that lets an AI assistant monitor ArduPilot vehicles.

use ap_link::Hub;
use clap::{Parser, Subcommand};
use rmcp::{
    handler::server::{router::tool::ToolRouter, wrapper::Parameters},
    model::{Implementation, ServerCapabilities, ServerConfig},
    tool, tool_handler, tool_router, ServerHandler, ServiceExt,
};
use schemars::JsonSchema;
use serde::Deserialize;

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

#[derive(Clone)]
struct ApMcp {
    hub: Hub,
    tool_router: ToolRouter<Self>,
}

impl ApMcp {
    fn new(hub: Hub) -> Self {
        Self {
            hub,
            tool_router: Self::tool_router(),
        }
    }
}

fn json<T: serde::Serialize>(v: &T) -> String {
    serde_json::to_string_pretty(v).unwrap_or_else(|e| format!("Error: {e}"))
}

#[tool_router(router = tool_router)]
impl ApMcp {
    /// List serial/COM ports on the user's computer (e.g. telemetry radios).
    #[tool(
        description = "List serial/COM ports available on the user's computer, e.g. SiK telemetry radios or USB-connected autopilots."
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
    #[tool(description = "List the currently open MAVLink connections.")]
    async fn list_links(&self) -> String {
        json(&self.hub.links())
    }

    /// List every MAVLink node seen.
    #[tool(
        description = "List every MAVLink node seen on the open connections, not just vehicles: autopilots, companion computers, ground stations, gimbals, cameras and telemetry radios (e.g. RSSI from SiK or DroneBridge radios). Each has a kind, system id, component id and link id. Several nodes can share a system id (e.g. an autopilot and its companion computer)."
    )]
    async fn list_nodes(&self) -> String {
        json(&self.hub.nodes())
    }

    /// List discovered vehicles with their latest state.
    #[tool(
        description = "List all vehicles discovered on the open connections, with type, flight mode, armed state, position, speed, attitude, battery and GPS status."
    )]
    async fn list_vehicles(&self) -> String {
        json(&self.hub.vehicles())
    }

    /// Status of one vehicle.
    #[tool(
        description = "Get the latest status of one vehicle (read-only). system_id may be omitted if exactly one vehicle is connected."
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
                "Monitors ArduPilot vehicles (Copter, Plane) over MAVLink. First use \
                 list_serial_ports if the user has a telemetry radio, then connect, wait a \
                 few seconds, then list_vehicles / get_status. Use list_nodes to see other devices (companion computers, radios). Several links and several vehicles per link are supported. Currently read-only: no tool \
                 can arm, move or reconfigure a vehicle.",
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
    let service = ApMcp::new(hub).serve(rmcp::transport::stdio()).await?;
    service.waiting().await?;
    Ok(())
}
