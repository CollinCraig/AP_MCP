# AP_MCP

An [MCP](https://modelcontextprotocol.io) server, written in Rust, that lets an AI
assistant (Claude, ChatGPT, local LLMs) monitor and, in later stages, control and
configure ArduPilot vehicles. Runs on the user's own machine (Windows, Linux, macOS).

**Status:** early development. Stage 1 is MAVLink over serial/UDP/TCP. The current
tools are read-only: `list_serial_ports`, `connect`, `disconnect`, `list_links`,
`list_vehicles`, `get_status`.

## Build

```
cargo build --release
cargo test
```

Binary: `target/release/ap_mcp`. Try `ap_mcp ports` to list serial ports.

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
