# Setting up AP_MCP

AP_MCP is a program your AI assistant starts and talks to. It connects to your
ArduPilot vehicle (real or simulated) and gives the assistant tools to read its
status, change parameters and fly it.

> Status: early development. There is no installer yet, so these instructions
> build it from source. Only Linux has been tested so far.

## 1. Build it

Install Rust from <https://rustup.rs> (Windows, macOS and Linux), then:

```
git clone https://github.com/ArduPilot/AP_MCP    # or your copy of the repository
cd AP_MCP
cargo build --release
```

The program is `target/release/ap_mcp` (`ap_mcp.exe` on Windows). Check it runs:

```
target/release/ap_mcp --help
target/release/ap_mcp ports        # lists serial/COM ports
```

## 2. Choose how to connect to the vehicle

You can give the connection when starting the server (`--connect`), or leave it
out and ask the assistant to connect (it has a `connect` tool).

| Connection | Use `--connect` |
|---|---|
| Telemetry radio or USB cable | the port name, e.g. `COM5` or `/dev/ttyUSB0` (add `--baud 57600`; 57600 is the default, USB links usually want 115200) |
| UDP, we listen (e.g. a ground station or SITL sends to us) | `udpin:0.0.0.0:14550` |
| UDP, we send | `udpout:HOST:PORT` |
| TCP to SITL or a networked autopilot | `tcpout:127.0.0.1:5760` |
| TCP, we listen | `tcpin:0.0.0.0:5760` |

`ap_mcp ports` shows which serial ports exist. On Windows, radios appear as
`COMn` in Device Manager under "Ports (COM & LPT)".

You can connect to more than one thing at once (repeat `--connect`), and each
connection can have several vehicles or other devices on it.

### Sharing the link with a ground station

A serial port can only be opened by one program. To use AP_MCP and a ground
station together, let the ground station own the port and forward MAVLink to a
UDP port, then connect AP_MCP to that UDP port.

- **Mission Planner:** SETUP > Advanced > *Mavlink Mirror*. Choose the connection
  type (usually UDP Client), press connect, and have AP_MCP listen on the matching
  port, e.g. `--connect udpin:0.0.0.0:14550`. (We have not yet verified which port
  Mission Planner defaults to; use whatever port you enter there.)
- **MAVProxy:** `output add 127.0.0.1:14550`, then `--connect udpin:0.0.0.0:14550`.

### MAVLink system id

Every device on a MAVLink network should have a unique system id. AP_MCP uses
**254** by default, so it will not clash with Mission Planner or QGroundControl
(normally 255). Change it with `--sysid` (and `--compid`) if something else on your
network already uses 254. AP_MCP logs a warning if it sees another device using
its own id.

## 3. Add it to your AI assistant

### Claude Code

```
claude mcp add ap_mcp -- /full/path/to/ap_mcp --connect udpin:0.0.0.0:14550
```

### Claude Desktop

Edit `claude_desktop_config.json` (macOS: `~/Library/Application Support/Claude/`,
Windows: `%APPDATA%\Claude\`) and restart Claude Desktop:

```json
{
  "mcpServers": {
    "ap_mcp": {
      "command": "C:\\path\\to\\ap_mcp.exe",
      "args": ["--connect", "COM5", "--baud", "57600"]
    }
  }
}
```

ChatGPT and local-LLM clients are not yet tested.

## 4. Try it without a vehicle

Build ArduPilot SITL (see the ArduPilot developer docs), start Copter, and connect
to it:

```
ap_mcp --connect tcpout:127.0.0.1:5760
```

Then ask the assistant: "Connect to the vehicle, tell me its status, then arm it,
take off to 10 m and return to launch." SITL needs a minute or so after starting
before arming is allowed; if arming is refused the assistant is shown the reasons.

## Safety

- The assistant is told to confirm with you before changing parameters, flight mode,
  arming, takeoff or goto, and these tools are marked so that clients such as Claude
  can ask you to approve each call. Read the approval prompts.
- Arming never forces: the autopilot's pre-arm checks always apply.
- Start with `--read-only` to disable every tool that changes the vehicle.
- Do not test with propellers fitted. Keep a transmitter or other manual override
  within reach for any real flight.

## Parameter documentation

Parameter descriptions, ranges and allowed values come from ArduPilot's published
`apm.pdef.json`, downloaded from autotest.ardupilot.org on first use and cached for a
week. That is the latest ArduPilot release, so it may not match older firmware (a
parameter can be renamed or removed). Use `--param-metadata FILE_OR_DIR` to supply
your own copy.

## Troubleshooting

- **No vehicle appears:** wait 5-10 seconds after connecting. Check the baud rate and
  that no other program (a ground station) has the serial port open. Ask the
  assistant for `list_nodes` to see whether anything on the link is talking at all.
- **"Connection refused" to SITL:** SITL's TCP port 5760 accepts one connection at a
  time; close the other ground station or use MAVProxy forwarding.
- **Set parameter refused:** the value is outside the documented range or not an
  allowed choice; the message says so. Only the user should decide to override it.
- **Logs:** run with `RUST_LOG=info` (or `debug`); logs go to stderr, never stdout.
