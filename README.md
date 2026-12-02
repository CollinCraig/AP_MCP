# AP_MCP

An [MCP](https://modelcontextprotocol.io) server, written in Rust, that lets an AI
assistant (Claude, ChatGPT, local LLMs) monitor and, in later stages, control and
configure ArduPilot vehicles. Runs on the user's own machine (Windows, Linux, macOS).

**Status:** early development. Stage 1 is MAVLink over serial/UDP/TCP. The current
tools are:

- Connections and discovery: `list_serial_ports`, `connect`, `disconnect`, `list_links`,
  `list_nodes`, `list_vehicles`, `get_status`, `get_messages`.
- Parameters: `search_parameters`, `get_parameter`, `list_parameters`, `set_parameter`.
- Flight (multicopter first): `set_mode`, `arm`, `disarm`, `takeoff`, `goto`.
- Missions: `get_mission`, `set_mission`, `clear_mission`, `set_current_mission_item`.

Tools that change the vehicle (`set_parameter`, `set_mode`, `arm`, `disarm`, `takeoff`,
`goto`, `set_mission`, `clear_mission`, `set_current_mission_item`) are marked as destructive so MCP clients can ask the user to approve each call,
and the AI is told to confirm with the user first. Arming never forces; if the autopilot
refuses, its reasons (pre-arm messages) are returned. Start the server with `--read-only`
to disable all of them.

Parameter documentation (`apm.pdef.json`) is downloaded from autotest.ardupilot.org on
first use and cached for a week. It describes the latest ArduPilot release, which may
not match the firmware on the vehicle. Use `--param-metadata <file-or-dir>` to supply
your own (for example one generated from your firmware's source).

See [docs/SETUP.md](docs/SETUP.md) for connection options, assistant setup and safety notes.

## Build

```
cargo build --release
cargo test
```

Binary: `target/release/ap_mcp`. Try `ap_mcp ports` to list serial ports.

## Test

`cargo test` runs the local tests only (unit tests and a fake vehicle over loopback UDP).

Tests against real ArduPilot SITL are marked `#[ignore]`. Build SITL for Copter
(`./waf configure --board sitl && ./waf copter` in the ardupilot repo), then:

```
AP_SITL_COPTER=/path/to/ardupilot/build/sitl/bin/arducopter \
AP_SITL_DEFAULTS=/path/to/ardupilot/Tools/autotest/default_params/copter.parm \
cargo test -p ap_link --test sitl -- --ignored
```

To use an already-running SITL instead, leave `AP_SITL_COPTER` unset (default
address `tcpout:127.0.0.1:5760`, override with `AP_SITL_ADDR`).

## Use with Claude Code

```
claude mcp add ap_mcp -- /path/to/ap_mcp --connect udpin:0.0.0.0:14550
```

## Use with Claude Desktop

Add to `claude_desktop_config.json`:

```json
{ "mcpServers": { "ap_mcp": { "command": "/path/to/ap_mcp", "args": ["--connect", "COM5", "--baud", "57600"] } } }
```

`--connect` takes a serial port name or a MAVLink connection string such as
`udpin:0.0.0.0:14550` or `tcpout:127.0.0.1:5760` (SITL). It can be omitted; the
assistant can then call the `connect` tool itself.

## Layout

- `crates/ap_link`: MAVLink connections, vehicle discovery and telemetry tracking.
- `crates/ap_mcp`: the MCP server binary.

## License

GPLv3. See [LICENSE](LICENSE).
