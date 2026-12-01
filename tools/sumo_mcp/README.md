# Eclipse SUMO MCP Server (`tools/sumo_mcp`)

A zero-dependency Python **Model Context Protocol (MCP)** server for **Eclipse SUMO**, exposing SUMO's network builders (`netgenerate`, `netconvert`), `sumolib` graph/topology APIs, demand & routing tools (`randomTrips.py`, `duarouter`), batch simulation & XML analytics (`sumo`, `tripinfo`, `edgedata`), and stateful interactive `TraCI` control over JSON-RPC 2.0 (`stdio`).

## Quick Check

```bash
python3 tools/sumo_mcp/sumo_mcp.py --check
python3 tools/sumo_mcp/sumo_mcp.py --list-tools
```

`tools/sumo_mcp/binaries.py` automatically detects `SUMO_HOME`, standard `bin/` builds, `SUMO_BIN_DIR`, and isolated CMake developer builds (`build/src/...`).

## Client Configuration (`mcpServers`)

Add the following entry to your MCP client configuration (e.g. Antigravity, Claude Desktop, Claude Code, Cursor, or VS Code):

```json
{
  "mcpServers": {
    "sumo": {
      "command": "python3",
      "args": ["/path/to/sumo/tools/sumo_mcp/sumo_mcp.py"],
      "env": {
        "SUMO_HOME": "/path/to/sumo"
      }
    }
  }
}
```

## Available Tools (28)

### Environment & CLI Introspection
- `sumo_env_info` — Inspect SUMO version, `SUMO_HOME`, compiled CLI binaries, and Python modules.
- `get_binary_options` — Search official CLI options, types, defaults, and help text for any SUMO binary via `--save-template -`.

### Network Generation, Conversion, Topology & Routing
- `generate_network` — Build synthetic `grid`, `spider`, or `random` `.net.xml` road networks via `netgenerate`.
- `convert_network` — Convert OSM (`.osm.xml`), OpenDRIVE (`.xodr`), SUMO `.net.xml`, or plain XML files via `netconvert`.
- `inspect_network` — Summarize edges, lanes, total road/lane km, speed limits, junctions, traffic lights, and bounding boxes.
- `query_edges` — Filter and inspect road edges by ID, `vClass`, speed, lanes, fringe status, name, or spatial coordinates.
- `query_junctions` — Inspect junctions/nodes and traffic light signal programs/phases.
- `find_optimal_route` — Compute fastest or shortest path between two edges via `sumolib.net` Dijkstra routing.
- `convert_coordinates` — Convert `(lon, lat) <-> (x, y)` and snap coordinates to the nearest lane/edge.
- `check_network_connectivity` — Analyze weak graph connectivity components and directed reachability.

### Demand Modeling & Routing
- `generate_random_trips` — Generate random vehicle or pedestrian trips and routed `.rou.xml` via `randomTrips.py` + `duarouter`.
- `create_route_file` — Author valid, chronologically sorted `.rou.xml` files from structured `vtypes`, `routes`, `vehicles`, `trips`, `flows`, and `persons` (including stops and params).
- `run_duarouter` — Compute complete routes from trips/flows via `duarouter`.

### Batch Simulation & Output Analytics
- `create_sumo_config` — Author schema-compliant `.sumocfg` files.
- `run_simulation` — Run headless `sumo` (microscopic or `--mesosim`) and return aggregate performance & safety metrics.
- `analyze_tripinfo` — Compute statistical distributions (`mean`, `std`, `min`, `p50`, `p95`, `max`), `vType` breakdowns, and emissions totals from `tripinfo` XML or CSV.
- `analyze_edgedata` — Rank congested/bottleneck road edges from `edgedata` XML or CSV outputs.

### Live Stateful TraCI Control
Pass `--save-state.transportables` in `extra_args` of `traci_start_session` if states with persons or containers (e.g. taxi customers) shall be saved and reloaded.

- `traci_start_session` — Launch a named live `sumo` or `sumo-gui` TraCI session.
- `traci_list_sessions` — List active TraCI sessions and current simulation times.
- `traci_close_session` — Gracefully close one or all active TraCI sessions.
- `traci_step` — Advance simulation by `num_steps` or up to `target_time` and return live KPIs.
- `traci_get_vehicles` — Query real-time vehicle positions, lanes, speeds, waiting times, CO2, and leader gaps.
- `traci_control_vehicle` — Add, reroute, change speed/lane, stop, resume, or remove vehicles online.
- `traci_traffic_lights` — Inspect or control live traffic light programs, phases, durations, and RYG states.
- `traci_network_metrics` — Query live congestion, halting counts, speeds, and travel times across edges or lanes.

### Generic Access
- `run_application` — Run any of the 14 SUMO applications with raw command line arguments.
- `run_tool` — Run (or list) the python tools in `tools/`. Scripts executing caller-supplied code are excluded and `tool_guard.py` only lets tools launch SUMO applications and other allowed tools. This is not a sandbox: tools can read and write files and access the network.
- `traci_call` — Call (or list) any method of any TraCI domain in a live session.

Arguments of all tools are validated against their input schema; unknown arguments are rejected.

## MCP Resources & Prompts
- Resources: `sumo://env/info`, `sumo://reference/vclasses`, `sumo://schemas/xsd`, `sumo://options/{binary}`
- Prompts: `build_and_simulate_scenario`, `adaptive_tls_experiment`
