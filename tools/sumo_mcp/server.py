# Eclipse SUMO, Simulation of Urban MObility; see https://eclipse.dev/sumo
# Copyright (C) 2026-2026 German Aerospace Center (DLR) and others.
# This program and the accompanying materials are made available under the
# terms of the Eclipse Public License 2.0 which is available at
# https://www.eclipse.org/legal/epl-2.0/
# This Source Code may also be made available under the following Secondary
# Licenses when the conditions for such availability set forth in the Eclipse
# Public License 2.0 are satisfied: GNU General Public License, version 2
# or later which is available at
# https://www.gnu.org/licenses/old-licenses/gpl-2.0-standalone.html
# SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later

# @file    server.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
Assembles and configures the Eclipse SUMO MCP server with tools, resources,
resource templates, and workflow prompts.
"""

import os

from .binaries import SUMO_APPLICATIONS
from .binaries import begin_request
from .binaries import cancel_request
from .binaries import configure_environment
from .binaries import get_repo_root
from .binaries import get_sumo_version_info
from .binaries import inspect_binary_options
from .demand import create_route_file
from .demand import generate_random_trips
from .demand import run_duarouter
from .generic import run_application
from .generic import run_tool
from .network import check_network_connectivity
from .network import convert_coordinates
from .network import convert_network
from .network import find_optimal_route
from .network import generate_network
from .network import inspect_network
from .network import query_edges
from .network import query_junctions
from .protocol import MCPServer
from .simulation import analyze_edgedata
from .simulation import analyze_tripinfo
from .simulation import create_sumo_config
from .simulation import run_simulation
from .traci_manager import list_traci_domains
from .traci_manager import traci_call
from .traci_manager import traci_close_session
from .traci_manager import traci_control_vehicle
from .traci_manager import traci_get_vehicles
from .traci_manager import traci_list_sessions
from .traci_manager import traci_network_metrics
from .traci_manager import traci_start_session
from .traci_manager import traci_step
from .traci_manager import traci_traffic_lights

configure_environment()

from sumolib.net.lane import SUMO_VEHICLE_CLASSES  # noqa
try:
    from sumolib.net.lane import SUMO_ROAD_MOTOR_CLASSES  # noqa
except ImportError:
    SUMO_ROAD_MOTOR_CLASSES = set([
        "passenger", "hov", "taxi", "bus", "coach", "delivery", "truck", "trailer",
        "motorcycle", "moped", "evehicle",
    ])
try:
    from sumolib.net.lane import SUMO_VEHICLE_CLASSES_DEPRECATED  # noqa
except ImportError:
    SUMO_VEHICLE_CLASSES_DEPRECATED = set()

READ_ONLY_ANNOTATIONS = {
    "readOnlyHint": True,
    "destructiveHint": False,
    "openWorldHint": False,
}

WRITE_ANNOTATIONS = {
    "readOnlyHint": False,
    "destructiveHint": False,
    "openWorldHint": False,
}

# may overwrite arbitrary files and (for run_tool) access the network
GENERIC_ANNOTATIONS = {
    "readOnlyHint": False,
    "destructiveHint": True,
    "openWorldHint": True,
}

STATEFUL_ANNOTATIONS = {
    "readOnlyHint": False,
    "destructiveHint": False,
    "openWorldHint": False,
}


def _list_xsd_schemas(_uri):
    xsd_dir = os.path.join(get_repo_root(), "data", "xsd")
    if not os.path.isdir(xsd_dir):
        return {"xsd_dir": xsd_dir, "schemas": []}
    files = sorted(f for f in os.listdir(xsd_dir) if f.endswith(".xsd"))
    return {"xsd_dir": xsd_dir, "count": len(files), "schemas": files}


def _vclasses_reference(_uri):
    active = sorted(SUMO_VEHICLE_CLASSES - SUMO_VEHICLE_CLASSES_DEPRECATED)
    return {
        "active_vclasses": active,
        "road_motor_vclasses": sorted(SUMO_ROAD_MOTOR_CLASSES),
        "deprecated_vclasses": sorted(SUMO_VEHICLE_CLASSES_DEPRECATED),
    }


def create_server():
    """Instantiate and populate the Eclipse SUMO MCP server."""
    ver_info = get_sumo_version_info()
    instructions = (
        "Eclipse SUMO Model Context Protocol (MCP) server. "
        "Use network tools (generate_network, convert_network, inspect_network, query_edges, "
        "query_junctions, find_optimal_route) to build and inspect .net.xml road networks; "
        "demand tools (generate_random_trips, create_route_file, run_duarouter) to generate traffic; "
        "simulation tools (create_sumo_config, run_simulation, analyze_tripinfo, analyze_edgedata) "
        "for batch runs and KPIs; and TraCI tools (traci_start_session, traci_step, traci_get_vehicles, "
        "traci_control_vehicle, traci_traffic_lights, traci_network_metrics, traci_close_session) "
        "for interactive closed-loop traffic control. "
        "Everything without a dedicated tool is available via run_application (all SUMO applications), "
        "run_tool (python tools) and traci_call (all TraCI domains)."
    )
    server = MCPServer(
        name="eclipse-sumo-mcp",
        version=str(ver_info.get("sumo_version", "1.0.0")),
        instructions=instructions,
    )

    server.set_cancel_hooks(begin_request, cancel_request)

    # ------------------------------------------------------------------
    # 1. Environment & Binary Option Introspection Tools
    # ------------------------------------------------------------------
    server.add_tool(
        name="sumo_env_info",
        description=(
            "Inspect the local Eclipse SUMO environment, version, SUMO_HOME, available "
            "compiled CLI binaries (sumo, netconvert, netgenerate, duarouter, etc.), and "
            "Python libraries (sumolib, traci, libsumo, pyproj, lxml)."
        ),
        input_schema={
            "type": "object",
            "properties": {},
            "additionalProperties": False,
        },
        handler=lambda _args: get_sumo_version_info(),
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="get_binary_options",
        description=(
            "Search official command-line flags, types, defaults, and descriptions for any "
            "SUMO executable (sumo, netconvert, netgenerate, duarouter, marouter, jtrrouter, "
            "od2trips, polyconvert, ...) via `--save-template -`."
        ),
        input_schema={
            "type": "object",
            "properties": {
                "binary_name": {
                    "type": "string",
                    "enum": list(SUMO_APPLICATIONS),
                    "default": "sumo",
                    "description": "SUMO binary name (e.g. 'sumo', 'netconvert', 'netgenerate', 'duarouter').",
                },
                "search": {
                    "type": "string",
                    "description": "Optional substring filter matching option name, category, or help text.",
                },
                "category": {
                    "type": "string",
                    "description": "Optional option category filter (e.g. 'input', 'output', 'processing', 'tls_building').",  # noqa
                },
                "limit": {
                    "type": "integer",
                    "default": 50,
                    "description": "Maximum number of matching options to return.",
                },
            },
            "additionalProperties": False,
        },
        handler=lambda args: inspect_binary_options(
            binary_name=args.get("binary_name", "sumo"),
            search=args.get("search"),
            category=args.get("category"),
            limit=int(args.get("limit", 50)),
        ),
        annotations=READ_ONLY_ANNOTATIONS,
    )

    # ------------------------------------------------------------------
    # 2. Network Generation, Conversion, Inspection & Routing Tools
    # ------------------------------------------------------------------
    server.add_tool(
        name="generate_network",
        description=(
            "Generate a synthetic SUMO road network (.net.xml) of type 'grid', 'spider', "
            "or 'random' using netgenerate, and return its structural summary."
        ),
        input_schema={
            "type": "object",
            "required": ["output_file"],
            "properties": {
                "output_file": {
                    "type": "string",
                    "description": "Destination path for the generated .net.xml file.",
                },
                "network_type": {
                    "type": "string",
                    "enum": ["grid", "spider", "random"],
                    "default": "grid",
                    "description": "Synthetic network topology type.",
                },
                "grid_x_number": {"type": "integer", "description": "Number of junctions in X direction (grid)."},
                "grid_y_number": {"type": "integer", "description": "Number of junctions in Y direction (grid)."},
                "grid_length": {"type": "number", "description": "Edge length in meters between grid junctions."},
                "attach_length": {"type": "number", "description": "Length of fringe boundary edges attached to grid."},
                "spider_arm_number": {"type": "integer", "description": "Number of radial arms (spider)."},
                "spider_circle_number": {"type": "integer", "description": "Number of concentric rings (spider)."},
                "spider_space_radius": {"type": "number", "description": "Spacing between rings in meters (spider)."},
                "rand_iterations": {"type": "integer", "description": "Number of random growth iterations (random)."},
                "num_lanes": {"type": "integer", "description": "Default number of lanes per edge."},
                "speed": {"type": "number", "description": "Default speed limit in m/s (e.g. 13.89 for 50 km/h)."},
                "junction_type": {
                    "type": "string",
                    "description": "Default junction control type (e.g. 'traffic_light', 'priority', 'right_before_left').",  # noqa
                },
                "tls_guess": {"type": "boolean", "description": "Guess traffic light signals at intersections."},
                "no_turnarounds": {"type": "boolean", "description": "Disable turnaround connections."},
                "sidewalks": {"type": "boolean", "description": "Guess pedestrian sidewalks."},
                "bikelanes": {"type": "boolean", "description": "Guess bicycle lanes."},
                "seed": {"type": "integer", "description": "Random seed for reproducibility."},
                "extra_args": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Additional raw CLI flags passed to netgenerate.",
                },
            },
            "additionalProperties": False,
        },
        handler=generate_network,
        annotations=WRITE_ANNOTATIONS,
    )

    server.add_tool(
        name="convert_network",
        description=(
            "Convert OpenStreetMap (.osm.xml), OpenDRIVE (.xodr), existing SUMO .net.xml, "
            "or plain XML node/edge/connection files into a compiled SUMO .net.xml via netconvert."
        ),
        input_schema={
            "type": "object",
            "required": ["output_file"],
            "properties": {
                "output_file": {"type": "string", "description": "Output .net.xml file path."},
                "osm_file": {"type": "string", "description": "Input OpenStreetMap XML file (.osm / .osm.xml)."},
                "sumo_net_file": {"type": "string", "description": "Existing SUMO .net.xml to modify/re-export."},
                "opendrive_file": {"type": "string", "description": "Input OpenDRIVE (.xodr) file."},
                "node_file": {"type": "string", "description": "Plain SUMO nodes XML (.nod.xml)."},
                "edge_file": {"type": "string", "description": "Plain SUMO edges XML (.edg.xml)."},
                "connection_file": {"type": "string", "description": "Plain SUMO connections XML (.con.xml)."},
                "tllogic_file": {"type": "string", "description": "Plain SUMO traffic light logic XML (.tll.xml)."},
                "type_file": {"type": "string", "description": "Edge type definitions XML (.typ.xml)."},
                "geometry_remove": {"type": "boolean", "description": "Simplify geometry nodes without topology change."},  # noqa
                "ramps_guess": {"type": "boolean", "description": "Guess highway on/off-ramps."},
                "junctions_join": {"type": "boolean", "description": "Join close junctions automatically."},
                "tls_guess_signals": {"type": "boolean", "description": "Guess traffic light clusters."},
                "tls_discard_simple": {"type": "boolean", "description": "Discard simple pedestrian/uncontrolled TLS."},
                "no_turnarounds": {"type": "boolean", "description": "Disable turnaround connections."},
                "extra_args": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Additional raw CLI flags passed to netconvert.",
                },
            },
            "additionalProperties": False,
        },
        handler=convert_network,
        annotations=WRITE_ANNOTATIONS,
    )

    server.add_tool(
        name="inspect_network",
        description=(
            "Read a SUMO .net.xml file with sumolib and return edge/lane counts, road length (km), "
            "speed statistics, junction types, traffic light IDs, bounding boxes, and geo-projection info."
        ),
        input_schema={
            "type": "object",
            "required": ["net_file"],
            "properties": {
                "net_file": {"type": "string", "description": "Path to the SUMO .net.xml file."},
            },
            "additionalProperties": False,
        },
        handler=inspect_network,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="query_edges",
        description=(
            "Search and inspect edges in a SUMO .net.xml by ID list, allowed vClass, street/ID "
            "substring, minimum lanes/speed, fringe status, or spatial proximity to (x, y) / (lon, lat)."
        ),
        input_schema={
            "type": "object",
            "required": ["net_file"],
            "properties": {
                "net_file": {"type": "string", "description": "Path to .net.xml."},
                "edge_ids": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Specific edge IDs to retrieve.",
                },
                "vclass": {"type": "string", "description": "Require edge to allow this vClass (e.g. 'passenger', 'bus', 'pedestrian')."},  # noqa
                "name_contains": {"type": "string", "description": "Case-insensitive substring matched against street name or edge ID."},  # noqa
                "min_lanes": {"type": "integer", "description": "Minimum number of lanes."},
                "min_speed": {"type": "number", "description": "Minimum speed limit in m/s."},
                "only_fringe": {"type": "boolean", "description": "Return only network boundary (fringe) edges."},
                "near_x": {"type": "number", "description": "Network X coordinate for spatial radius search."},
                "near_y": {"type": "number", "description": "Network Y coordinate for spatial radius search."},
                "near_lon": {"type": "number", "description": "Longitude for spatial radius search (requires geo-projected net)."},  # noqa
                "near_lat": {"type": "number", "description": "Latitude for spatial radius search (requires geo-projected net)."},  # noqa
                "radius_m": {"type": "number", "default": 100.0, "description": "Search radius in meters for spatial search."},  # noqa
                "limit": {"type": "integer", "default": 50, "description": "Maximum number of edges to return."},
            },
            "additionalProperties": False,
        },
        handler=query_edges,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="query_junctions",
        description=(
            "Inspect junctions (nodes) and traffic light signal programs/phases in a SUMO .net.xml."
        ),
        input_schema={
            "type": "object",
            "required": ["net_file"],
            "properties": {
                "net_file": {"type": "string", "description": "Path to .net.xml."},
                "junction_ids": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Optional list of specific junction IDs.",
                },
                "junction_type": {"type": "string", "description": "Filter by junction type (e.g. 'traffic_light', 'priority')."},  # noqa
                "only_traffic_lights": {"type": "boolean", "description": "Return only signalized intersections."},
                "limit": {"type": "integer", "default": 50, "description": "Maximum number of junctions to return."},
            },
            "additionalProperties": False,
        },
        handler=query_junctions,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="find_optimal_route",
        description=(
            "Compute the fastest or shortest path between two edges in a SUMO .net.xml "
            "using sumolib's in-memory Dijkstra router, returning edge sequence, length, and travel time."
        ),
        input_schema={
            "type": "object",
            "required": ["net_file", "from_edge", "to_edge"],
            "properties": {
                "net_file": {"type": "string", "description": "Path to .net.xml."},
                "from_edge": {"type": "string", "description": "Origin edge ID."},
                "to_edge": {"type": "string", "description": "Destination edge ID."},
                "mode": {
                    "type": "string",
                    "enum": ["fastest", "shortest"],
                    "default": "fastest",
                    "description": "Optimization objective ('fastest' travel time or 'shortest' distance).",
                },
                "vclass": {
                    "type": "string",
                    "description": "Optional vehicle class permission filter (e.g. 'passenger', 'bus', 'bicycle').",
                },
            },
            "additionalProperties": False,
        },
        handler=find_optimal_route,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="convert_coordinates",
        description=(
            "Convert between geographic (lon, lat) and SUMO local (x, y) coordinates and "
            "snap to the closest road lane/edge."
        ),
        input_schema={
            "type": "object",
            "required": ["net_file"],
            "properties": {
                "net_file": {"type": "string", "description": "Path to .net.xml."},
                "lon": {"type": "number", "description": "Longitude (WGS84)."},
                "lat": {"type": "number", "description": "Latitude (WGS84)."},
                "x": {"type": "number", "description": "SUMO network X coordinate (meters)."},
                "y": {"type": "number", "description": "SUMO network Y coordinate (meters)."},
                "search_radius_m": {"type": "number", "default": 200.0, "description": "Max snap distance in meters."},
                "vclass": {"type": "string", "description": "Optional vClass filter for lane snapping."},
            },
            "additionalProperties": False,
        },
        handler=convert_coordinates,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="check_network_connectivity",
        description=(
            "Check weak graph connectivity components of a SUMO .net.xml and optionally "
            "compute downstream reachability from a specific source edge."
        ),
        input_schema={
            "type": "object",
            "required": ["net_file"],
            "properties": {
                "net_file": {"type": "string", "description": "Path to .net.xml."},
                "vclass": {"type": "string", "description": "Optional vClass filter (e.g. 'passenger', 'bus')."},
                "source_edge": {"type": "string", "description": "Optional edge ID to test directed reachability from."},  # noqa
            },
            "additionalProperties": False,
        },
        handler=check_network_connectivity,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    # ------------------------------------------------------------------
    # 3. Demand Generation & Route Authoring Tools
    # ------------------------------------------------------------------
    server.add_tool(
        name="generate_random_trips",
        description=(
            "Generate random vehicle or pedestrian trips (.trips.xml) and optionally "
            "compute routed vehicles (.rou.xml) on a SUMO network via randomTrips.py and duarouter."
        ),
        input_schema={
            "type": "object",
            "required": ["net_file"],
            "properties": {
                "net_file": {"type": "string", "description": "Path to .net.xml."},
                "output_trip_file": {"type": "string", "description": "Output .trips.xml file path."},
                "route_file": {"type": "string", "description": "Optional output .rou.xml file path (runs duarouter)."},
                "begin": {"type": "number", "default": 0.0, "description": "Demand start time in seconds."},
                "end": {"type": "number", "default": 3600.0, "description": "Demand end time in seconds."},
                "period": {"type": "number", "default": 1.0, "description": "Inter-departure period in seconds (smaller = higher traffic)."},  # noqa
                "flows": {"type": "integer", "description": "Generate continuous <flow> definitions instead of discrete trips."},  # noqa
                "fringe_factor": {"type": "number", "description": "Probability multiplier for trips starting/ending at network boundary."},  # noqa
                "min_distance": {"type": "number", "description": "Minimum Euclidean distance (m) between origin and destination."},  # noqa
                "vclass": {"type": "string", "description": "Vehicle class (e.g. 'passenger', 'bus', 'truck', 'bicycle')."},  # noqa
                "prefix": {"type": "string", "description": "ID prefix for generated trips/vehicles."},
                "trip_attributes": {"type": "string", "description": "Extra XML attributes for trips (e.g. 'departLane=\"best\" departSpeed=\"max\"')."},  # noqa
                "pedestrians": {"type": "boolean", "description": "Generate pedestrian personTrips/walks instead of vehicles."},  # noqa
                "validate": {"type": "boolean", "description": "Discard unroutable trips via duarouter validation."},
                "length_weighted": {"type": "boolean", "description": "Weight edge selection probability by edge length."},  # noqa
                "lanes_weighted": {"type": "boolean", "description": "Weight edge selection probability by lane count."},  # noqa
                "seed": {"type": "integer", "description": "Random seed for reproducibility."},
                "extra_args": {"type": "array", "items": {"type": "string"}},
            },
            "additionalProperties": False,
        },
        handler=generate_random_trips,
        annotations=WRITE_ANNOTATIONS,
    )

    server.add_tool(
        name="create_route_file",
        description=(
            "Write a schema-compliant SUMO .rou.xml file from structured vTypes, routes, "
            "vehicles, trips, flows, and persons (automatically sorted chronologically by depart/begin time)."
        ),
        input_schema={
            "type": "object",
            "required": ["output_file"],
            "properties": {
                "output_file": {"type": "string", "description": "Destination .rou.xml file path."},
                "vtypes": {
                    "type": "array",
                    "items": {"type": "object"},
                    "description": "List of <vType> attribute dicts (e.g. {'id': 'car', 'accel': 2.6, 'maxSpeed': 30}).",  # noqa
                },
                "routes": {
                    "type": "array",
                    "items": {"type": "object"},
                    "description": "List of <route> dicts requiring 'id' and 'edges' (list or space-separated string).",
                },
                "vehicles": {
                    "type": "array",
                    "items": {"type": "object"},
                    "description": (
                        "List of <vehicle> dicts ('id', 'depart', and 'route' or inline 'edges'). Vehicles, trips, flows "
                        "and routes may have 'stops' (list of <stop> dicts), all elements may have 'params' "
                        "(dict or list of {'key', 'value'})."
                    ),
                },
                "trips": {
                    "type": "array",
                    "items": {"type": "object"},
                    "description": "List of <trip> dicts ('id', 'depart', 'from', 'to', optional 'type'/'via').",
                },
                "flows": {
                    "type": "array",
                    "items": {"type": "object"},
                    "description": "List of <flow> dicts ('id', 'begin', 'end', 'vehsPerHour'/'period'/'number', 'from'+'to' or 'route'/'edges').",  # noqa
                },
                "persons": {
                    "type": "array",
                    "items": {"type": "object"},
                    "description": (
                        "List of <person> dicts ('id', 'depart') with a 'plan' (list of dicts with 'type' being walk, "
                        "ride, personTrip or stop). A 'walk', 'ride' or 'personTrip' dict may be given directly."
                    ),
                },
            },
            "additionalProperties": False,
        },
        handler=create_route_file,
        annotations=WRITE_ANNOTATIONS,
    )

    server.add_tool(
        name="run_duarouter",
        description=(
            "Convert SUMO trips or flows into complete edge-by-edge routes (.rou.xml) "
            "using duarouter (supports dijkstra, astar, CH, CHWrapper)."
        ),
        input_schema={
            "type": "object",
            "required": ["net_file", "route_files", "output_file"],
            "properties": {
                "net_file": {"type": "string", "description": "Path to .net.xml."},
                "route_files": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                    "description": "Input trip/flow/route XML file(s).",
                },
                "output_file": {"type": "string", "description": "Output routed .rou.xml file path."},
                "additional_files": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                    "description": "Optional additional XML file(s) (vTypes, stops, weights).",
                },
                "routing_algorithm": {
                    "type": "string",
                    "enum": ["dijkstra", "astar", "CH", "CHWrapper"],
                },
                "begin": {"type": "number"},
                "end": {"type": "number"},
                "ignore_errors": {"type": "boolean", "description": "Continue despite unroutable trips."},
                "repair": {"type": "boolean", "description": "Attempt to repair broken routes."},
                "remove_loops": {"type": "boolean", "description": "Remove route loops."},
                "seed": {"type": "integer"},
                "extra_args": {"type": "array", "items": {"type": "string"}},
            },
            "additionalProperties": False,
        },
        handler=run_duarouter,
        annotations=WRITE_ANNOTATIONS,
    )

    # ------------------------------------------------------------------
    # 4. Batch Simulation & Output Analytics Tools
    # ------------------------------------------------------------------
    server.add_tool(
        name="create_sumo_config",
        description=(
            "Create a valid SUMO configuration file (.sumocfg) linking network, routes, "
            "additionals, simulation horizon, and output files."
        ),
        input_schema={
            "type": "object",
            "required": ["output_file", "net_file"],
            "properties": {
                "output_file": {"type": "string", "description": "Output .sumocfg file path."},
                "net_file": {"type": "string", "description": "Path to .net.xml."},
                "route_files": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                },
                "additional_files": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                },
                "begin": {"type": "number"},
                "end": {"type": "number"},
                "step_length": {"type": "number"},
                "tripinfo_output": {"type": "string"},
                "summary_output": {"type": "string"},
                "statistic_output": {"type": "string"},
                "fcd_output": {"type": "string"},
                "edgedata_output": {"type": "string"},
                "queue_output": {"type": "string"},
                "emission_output": {"type": "string"},
                "time_to_teleport": {"type": "number"},
                "seed": {"type": "integer"},
            },
            "additionalProperties": False,
        },
        handler=create_sumo_config,
        annotations=WRITE_ANNOTATIONS,
    )

    server.add_tool(
        name="run_simulation",
        description=(
            "Run a headless SUMO batch simulation from a .sumocfg or (net_file + route_files) "
            "and return aggregate vehicle, trip duration, waiting time, time loss, teleport, "
            "and safety statistics."
        ),
        input_schema={
            "type": "object",
            "properties": {
                "config_file": {"type": "string", "description": "Path to .sumocfg file."},
                "net_file": {"type": "string", "description": "Path to .net.xml (if config_file is omitted)."},
                "route_files": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                },
                "additional_files": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                },
                "begin": {"type": "number"},
                "end": {"type": "number"},
                "step_length": {"type": "number"},
                "seed": {"type": "integer"},
                "mesosim": {"type": "boolean", "description": "Run mesoscopic simulation (--mesosim)."},
                "tripinfo_output": {"type": "string", "description": "Write per-vehicle tripinfo XML to this path."},
                "summary_output": {"type": "string", "description": "Write per-step summary XML to this path."},
                "statistic_output": {"type": "string", "description": "Persist overall statistic XML to this path."},
                "fcd_output": {"type": "string", "description": "Write Floating Car Data (FCD) trajectories XML."},
                "edgedata_output": {"type": "string", "description": "Write aggregated edge traffic metrics XML."},
                "queue_output": {"type": "string", "description": "Write per-step queue length XML."},
                "emission_output": {"type": "string", "description": "Write vehicle emissions XML."},
                "timeout_seconds": {"type": "integer", "default": 300},
                "extra_args": {"type": "array", "items": {"type": "string"}},
            },
            "additionalProperties": False,
        },
        handler=run_simulation,
        annotations=WRITE_ANNOTATIONS,
    )

    server.add_tool(
        name="analyze_tripinfo",
        description=(
            "Parse a SUMO tripinfo XML (.xml or .xml.gz) and compute distributions (mean, std, "
            "min, p50, p95, max) for duration, route length, waiting time, time loss, depart delay, "
            "speed, vType breakdown, persons, containers, and emissions. Unfinished and vaporized "
            "trips are counted separately and only contribute to the emissions."
        ),
        input_schema={
            "type": "object",
            "required": ["tripinfo_file"],
            "properties": {
                "tripinfo_file": {"type": "string", "description": "Path to tripinfo XML file."},
            },
            "additionalProperties": False,
        },
        handler=analyze_tripinfo,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="analyze_edgedata",
        description=(
            "Parse a SUMO edgedata XML file and rank top congested/bottleneck road edges "
            "by waitingTime, timeLoss, density, occupancy, entered vehicles, or lowest_speed."
        ),
        input_schema={
            "type": "object",
            "required": ["edgedata_file"],
            "properties": {
                "edgedata_file": {"type": "string", "description": "Path to edgedata XML file."},
                "sort_by": {
                    "type": "string",
                    "enum": ["waitingTime", "timeLoss", "density", "occupancy", "entered", "lowest_speed"],
                    "default": "waitingTime",
                },
                "top_n": {"type": "integer", "default": 20},
            },
            "additionalProperties": False,
        },
        handler=analyze_edgedata,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    # ------------------------------------------------------------------
    # 5. Live Interactive TraCI Simulation Control Tools
    # ------------------------------------------------------------------
    server.add_tool(
        name="traci_start_session",
        description=(
            "Start a live stateful SUMO (or sumo-gui) simulation controlled via TraCI "
            "under a named session_id."
        ),
        input_schema={
            "type": "object",
            "properties": {
                "session_id": {"type": "string", "default": "default", "description": "Unique session label."},
                "config_file": {"type": "string", "description": "Path to .sumocfg file."},
                "net_file": {"type": "string", "description": "Path to .net.xml (if config_file is omitted)."},
                "route_files": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                },
                "additional_files": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                },
                "gui": {"type": "boolean", "default": False, "description": "Launch sumo-gui instead of headless sumo."},  # noqa
                "auto_start": {"type": "boolean", "default": True, "description": "Pass --start when gui=True."},
                "step_length": {"type": "number", "description": "Simulation step length in seconds (e.g. 0.1 or 1.0)."},  # noqa
                "seed": {"type": "integer"},
                "extra_args": {"type": "array", "items": {"type": "string"}},
            },
            "additionalProperties": False,
        },
        handler=traci_start_session,
        annotations=STATEFUL_ANNOTATIONS,
    )

    server.add_tool(
        name="traci_list_sessions",
        description="List all active live TraCI simulation sessions and their current times and vehicle counts.",
        input_schema={
            "type": "object",
            "properties": {},
            "additionalProperties": False,
        },
        handler=traci_list_sessions,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="traci_close_session",
        description="Close a live TraCI simulation session (or all sessions with close_all=true).",
        input_schema={
            "type": "object",
            "properties": {
                "session_id": {"type": "string", "default": "default"},
                "close_all": {"type": "boolean", "default": False},
            },
            "additionalProperties": False,
        },
        handler=traci_close_session,
        annotations=STATEFUL_ANNOTATIONS,
    )

    server.add_tool(
        name="traci_step",
        description=(
            "Advance a live TraCI simulation by 'num_steps' or until 'target_time' (s), "
            "returning live vehicle, halting, speed, arrival, teleport, and collision KPIs."
        ),
        input_schema={
            "type": "object",
            "properties": {
                "session_id": {"type": "string", "default": "default"},
                "num_steps": {"type": "integer", "default": 1, "description": "Number of simulation steps to advance."},
                "target_time": {"type": "number", "description": "Advance simulation until sim time reaches this second."},  # noqa
            },
            "additionalProperties": False,
        },
        handler=traci_step,
        annotations=STATEFUL_ANNOTATIONS,
    )

    server.add_tool(
        name="traci_get_vehicles",
        description=(
            "Query active vehicles in a live TraCI session, returning position, road/lane, "
            "speed, acceleration, waiting time, time loss, CO2 emissions, and leader gap."
        ),
        input_schema={
            "type": "object",
            "properties": {
                "session_id": {"type": "string", "default": "default"},
                "vehicle_ids": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Optional specific vehicle IDs to inspect.",
                },
                "edge_id": {"type": "string", "description": "Filter vehicles currently on this edge."},
                "limit": {"type": "integer", "default": 50},
            },
            "additionalProperties": False,
        },
        handler=traci_get_vehicles,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    server.add_tool(
        name="traci_control_vehicle",
        description=(
            "Dynamically add or control a vehicle in a live TraCI session: add, set_speed, "
            "slow_down, change_target, reroute_traveltime, change_lane, stop, resume, or remove."
        ),
        input_schema={
            "type": "object",
            "required": ["action", "vehicle_id"],
            "properties": {
                "session_id": {"type": "string", "default": "default"},
                "action": {
                    "type": "string",
                    "enum": [
                        "add",
                        "set_speed",
                        "slow_down",
                        "change_target",
                        "reroute_traveltime",
                        "change_lane",
                        "stop",
                        "resume",
                        "remove",
                    ],
                },
                "vehicle_id": {"type": "string"},
                "route_id": {"type": "string", "description": "Existing route ID (for action='add')."},
                "edges": {
                    "oneOf": [
                        {"type": "string"},
                        {"type": "array", "items": {"type": "string"}},
                    ],
                    "description": "Edge sequence when adding a vehicle without an existing route_id.",
                },
                "type_id": {"type": "string", "description": "Vehicle type ID (for action='add')."},
                "depart": {"type": "string", "description": "Departure time or 'now' (for action='add')."},
                "depart_lane": {"type": "string"},
                "depart_speed": {"type": "string"},
                "speed": {"type": "number", "description": "Target speed in m/s (-1 restores car-following)."},
                "duration": {
                    "type": "number",
                    "description": "Duration in seconds (for slow_down, change_lane, stop).",
                },
                "target_edge": {"type": "string", "description": "New destination edge ID (for change_target)."},
                "lane_index": {"type": "integer", "description": "Target lane index (0 = rightmost). Default for stop: current or first allowed lane."},
                "edge_id": {"type": "string", "description": "Stop edge ID (for action='stop')."},
                "pos": {"type": "number", "description": "Stop position along lane in meters. Default: first reachable position, at least 10m."},
            },
            "additionalProperties": False,
        },
        handler=traci_control_vehicle,
        annotations=STATEFUL_ANNOTATIONS,
    )

    server.add_tool(
        name="traci_traffic_lights",
        description=(
            "Inspect or control traffic light signals in a live TraCI session "
            "(inspect, set_phase, set_phase_duration, set_ryg_state, set_program)."
        ),
        input_schema={
            "type": "object",
            "properties": {
                "session_id": {"type": "string", "default": "default"},
                "action": {
                    "type": "string",
                    "enum": ["inspect", "set_phase", "set_phase_duration", "set_ryg_state", "set_program"],
                    "default": "inspect",
                },
                "tls_id": {"type": "string", "description": "Traffic light ID (optional for inspect, required for control)."},  # noqa
                "phase_index": {"type": "integer", "description": "Target phase index (for set_phase)."},
                "duration": {"type": "number", "description": "Remaining phase duration in seconds (for set_phase_duration)."},  # noqa
                "ryg_state": {"type": "string", "description": "Signal state string e.g. 'GrGr' (for set_ryg_state)."},
                "program_id": {"type": "string", "description": "Program ID e.g. '0' or 'off' (for set_program)."},
            },
            "additionalProperties": False,
        },
        handler=traci_traffic_lights,
        annotations=STATEFUL_ANNOTATIONS,
    )

    server.add_tool(
        name="traci_network_metrics",
        description=(
            "Query live edge or lane traffic metrics (vehicle_count, halting_vehicles, "
            "mean_speed_mps, occupancy_pct, waiting_time_s, travel_time_s, co2_mg_per_s) "
            "in an active TraCI session."
        ),
        input_schema={
            "type": "object",
            "properties": {
                "session_id": {"type": "string", "default": "default"},
                "domain": {"type": "string", "enum": ["edge", "lane"], "default": "edge"},
                "ids": {"type": "array", "items": {"type": "string"}, "description": "Specific edge or lane IDs."},
                "only_occupied": {"type": "boolean", "default": True},
                "sort_by": {
                    "type": "string",
                    "enum": ["halting_vehicles", "vehicle_count", "occupancy_pct", "waiting_time_s", "lowest_speed"],
                    "default": "halting_vehicles",
                },
                "limit": {"type": "integer", "default": 30},
            },
            "additionalProperties": False,
        },
        handler=traci_network_metrics,
        annotations=READ_ONLY_ANNOTATIONS,
    )

    # ------------------------------------------------------------------
    # 6. Generic access to applications, python tools and TraCI
    # ------------------------------------------------------------------
    server.add_tool(
        name="run_application",
        description=(
            "Run any SUMO application (including jtrrouter, dfrouter, marouter, od2trips, polyconvert, "
            "activitygen, emissionsMap) with raw command line arguments. Use get_binary_options to find options."
        ),
        input_schema={
            "type": "object",
            "required": ["application"],
            "properties": {
                "application": {"type": "string", "enum": list(SUMO_APPLICATIONS)},
                "args": {
                    "type": "array",
                    "items": {"oneOf": [{"type": "string"}, {"type": "number"}]},
                    "description": "Command line arguments, one entry per option or value.",
                },
                "cwd": {"type": "string", "description": "Working directory, relative paths are resolved against it."},
                "timeout_seconds": {"type": "number", "default": 300},
            },
            "additionalProperties": False,
        },
        handler=run_application,
        annotations=GENERIC_ANNOTATIONS,
    )

    server.add_tool(
        name="run_tool",
        description=(
            "Run a python tool from SUMO_HOME/tools (e.g. 'assign/duaIterate.py', 'routeSampler.py', "
            "'import/gtfs/gtfs2pt.py', 'osmGet.py') or list the allowed tools if 'script' is omitted. "
            "Tools can only launch SUMO applications and other allowed tools."
        ),
        input_schema={
            "type": "object",
            "properties": {
                "script": {"type": "string", "description": "Path of the script relative to SUMO_HOME/tools."},
                "args": {
                    "type": "array",
                    "items": {"oneOf": [{"type": "string"}, {"type": "number"}]},
                    "description": "Command line arguments, use ['--help'] to show the options of the tool.",
                },
                "search": {"type": "string", "description": "Substring filter when listing the tools."},
                "cwd": {"type": "string", "description": "Working directory, relative paths are resolved against it."},
                "timeout_seconds": {"type": "number", "default": 300},
            },
            "additionalProperties": False,
        },
        handler=run_tool,
        annotations=GENERIC_ANNOTATIONS,
    )

    server.add_tool(
        name="traci_call",
        description=(
            "Call any method of any TraCI domain in a live session, e.g. domain 'inductionloop', method "
            "'getLastStepVehicleNumber', args ['det0']. Lists the methods of the domain if 'method' is omitted. "
            "The domain 'connection' provides load and simulationStep. Objects such as traffic light logics "
            "are passed in the form in which they are returned."
        ),
        input_schema={
            "type": "object",
            "required": ["domain"],
            "properties": {
                "session_id": {"type": "string", "default": "default"},
                "domain": {"type": "string", "enum": list_traci_domains()},
                "method": {"type": "string"},
                "args": {"type": "array", "description": "Positional arguments."},
                "kwargs": {"type": "object", "description": "Keyword arguments."},
            },
            "additionalProperties": False,
        },
        handler=traci_call,
        annotations=GENERIC_ANNOTATIONS,
    )

    # ------------------------------------------------------------------
    # 7. MCP Resources & Resource Templates
    # ------------------------------------------------------------------
    server.add_resource(
        uri="sumo://env/info",
        name="SUMO Environment & Binary Status",
        description="SUMO version, SUMO_HOME, available compiled binaries, and Python module status.",
        reader=lambda _uri: get_sumo_version_info(),
    )
    server.add_resource(
        uri="sumo://reference/vclasses",
        name="SUMO Vehicle Classes Reference",
        description="Official list of active, road-motor, and deprecated SUMO vehicle classes (vClass).",
        reader=_vclasses_reference,
    )
    server.add_resource(
        uri="sumo://schemas/xsd",
        name="SUMO XML Schema Catalog",
        description="List of official XSD schemas in SUMO_HOME/data/xsd for validating SUMO XML files.",
        reader=_list_xsd_schemas,
    )
    server.add_resource_template(
        uri_template="sumo://options/{binary}",
        name="SUMO Binary CLI Options Summary",
        description="Option categories and top flags for a SUMO executable (e.g. sumo://options/sumo).",
        pattern=r"^sumo://options/(?P<binary>[a-zA-Z0-9_-]+)$",
        reader=lambda _uri, binary: inspect_binary_options(binary_name=binary, limit=200),
    )

    # ------------------------------------------------------------------
    # 8. MCP Workflow Prompts
    # ------------------------------------------------------------------
    server.add_prompt(
        name="build_and_simulate_scenario",
        description="Step-by-step workflow to build a SUMO network, generate traffic demand, run simulation, and analyze KPIs.",  # noqa
        arguments=[
            {"name": "workspace_dir", "description": "Directory where scenario files should be created.", "required": True},  # noqa
            {"name": "scenario_description", "description": "Natural-language description of network and traffic demand.", "required": True},  # noqa
        ],
        renderer=lambda args: {
            "description": "Build, run, and analyze a complete SUMO traffic scenario.",
            "messages": [
                {
                    "role": "user",
                    "content": {
                        "type": "text",
                        "text": (
                            "Create and evaluate a SUMO traffic scenario in '%s'.\n"
                            "Scenario goal: %s\n\n"
                            "Recommended tool workflow:\n"
                            "1. Generate or convert the road network (.net.xml) with `generate_network` or `convert_network`, "  # noqa
                            "then verify connectivity via `check_network_connectivity`.\n"
                            "2. Generate demand (.rou.xml) using `generate_random_trips` (with `route_file` set) or `create_route_file` + `run_duarouter`.\n"  # noqa
                            "3. Save a `.sumocfg` with `create_sumo_config` and execute `run_simulation` with `tripinfo_output` and `edgedata_output`.\n"  # noqa
                            "4. Summarize travel time, waiting time, time loss, and top bottleneck edges via `analyze_tripinfo` and `analyze_edgedata`."  # noqa
                        ) % (args.get("workspace_dir", "."), args.get("scenario_description", "urban grid simulation")),
                    },
                }
            ],
        },
    )

    server.add_prompt(
        name="adaptive_tls_experiment",
        description="Interactive TraCI workflow for inspecting congestion and optimizing traffic light phases online.",
        arguments=[
            {"name": "config_file", "description": "Path to the .sumocfg file to launch in TraCI.", "required": True},
        ],
        renderer=lambda args: {
            "description": "Interactive TraCI traffic light control experiment.",
            "messages": [
                {
                    "role": "user",
                    "content": {
                        "type": "text",
                        "text": (
                            "Run an interactive TraCI traffic signal control analysis on '%s':\n"
                            "1. Start a live session with `traci_start_session`.\n"
                            "2. Inspect signalized junctions and phase definitions with `traci_traffic_lights` (action='inspect').\n"  # noqa
                            "3. Advance the simulation in intervals with `traci_step`, monitoring queues via `traci_network_metrics`.\n"  # noqa
                            "4. Adjust phase durations or switch phases dynamically using `traci_traffic_lights` to reduce halting vehicles.\n"  # noqa
                            "5. Close the session cleanly with `traci_close_session` and report before/after performance."  # noqa
                        ) % args.get("config_file", "scenario.sumocfg"),
                    },
                }
            ],
        },
    )

    return server
