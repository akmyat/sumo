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

# @file    network.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
MCP tools for SUMO road network generation (netgenerate), conversion (netconvert),
topology & traffic light inspection, spatial queries, connectivity checks, and
optimal path routing via sumolib.net.
"""

from collections import Counter
from collections import OrderedDict
import os
import subprocess
import tempfile
from xml.sax.saxutils import quoteattr

from .binaries import configure_environment
from .binaries import resolve_binary
from .binaries import run_application_binary

configure_environment()

import sumolib  # noqa
from sumolib.net.lane import SUMO_VEHICLE_CLASSES  # noqa
try:
    from sumolib.net.lane import SUMO_VEHICLE_CLASSES_DEPRECATED  # noqa
except ImportError:
    SUMO_VEHICLE_CLASSES_DEPRECATED = set()

_NET_CACHE = OrderedDict()
_MAX_NET_CACHE = 8


def load_net_cached(net_file, with_internal=False):
    """Load a SUMO .net.xml file with mtime-aware LRU caching and TLS programs enabled."""
    abs_path = os.path.abspath(net_file)
    if not os.path.isfile(abs_path):
        raise FileNotFoundError("Network file does not exist: %s" % abs_path)
    mtime = os.path.getmtime(abs_path)
    cache_key = (abs_path, bool(with_internal))
    if cache_key in _NET_CACHE:
        cached_mtime, cached_net = _NET_CACHE[cache_key]
        if cached_mtime == mtime:
            _NET_CACHE.move_to_end(cache_key)
            return cached_net

    net = sumolib.net.readNet(
        abs_path,
        withPrograms=True,
        withInternal=bool(with_internal),
    )
    _NET_CACHE[cache_key] = (mtime, net)
    if len(_NET_CACHE) > _MAX_NET_CACHE:
        _NET_CACHE.popitem(last=False)
    return net


def _convert_geo(net, x, y, from_geo):
    """Convert coordinates with pyproj or (if it is not installed) the projection code of SUMO itself."""
    if not net.hasGeoProj():
        raise ValueError("The network has no geo projection.")
    try:
        return net.convertLonLat2XY(x, y) if from_geo else net.convertXY2LonLat(x, y)
    except RuntimeError:
        # raised by sumolib if pyproj is missing
        pass
    from .traci_manager import connect, getFreeSocketPort
    with tempfile.TemporaryDirectory(prefix="sumo_mcp_") as tmp_dir:
        net_file = os.path.join(tmp_dir, "location.net.xml")
        with open(net_file, "w", encoding="utf-8") as outf:
            outf.write("<net version=\"%s.%s\"><location %s/></net>\n" % (
                net.getVersion()[0], int(net.getVersion()[1]), " ".join("%s=%s" % (k, quoteattr(v)) for k, v in net._location.items())))
        # the connection is not switched to and does not interfere with running sessions
        port = getFreeSocketPort()
        proc = subprocess.Popen([resolve_binary("sumo"), "-n", net_file, "--no-step-log", "--remote-port", str(port)],
                                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            con = connect(port, proc)
            result = con.simulation.convertGeo(x, y, from_geo)
            con.close()
        finally:
            if proc.poll() is None:
                proc.kill()
            proc.wait()
    if not all(abs(v) < float("inf") for v in result):
        raise ValueError("The coordinates cannot be converted with the projection of the network.")
    return result


def generate_network(args):
    """Generate a synthetic grid, spider, or random SUMO road network using netgenerate."""
    output_file = os.path.abspath(args["output_file"])
    out_dir = os.path.dirname(output_file)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    net_type = args.get("network_type", "grid").lower()
    cli_args = ["-o", output_file]

    if net_type == "grid":
        cli_args.append("--grid")
        if args.get("grid_x_number") is not None:
            cli_args.extend(["--grid.x-number", str(int(args["grid_x_number"]))])
        if args.get("grid_y_number") is not None:
            cli_args.extend(["--grid.y-number", str(int(args["grid_y_number"]))])
        if args.get("grid_length") is not None:
            cli_args.extend(["--grid.length", str(float(args["grid_length"]))])
        if args.get("attach_length") is not None:
            cli_args.extend(["--grid.attach-length", str(float(args["attach_length"]))])
    elif net_type == "spider":
        cli_args.append("--spider")
        if args.get("spider_arm_number") is not None:
            cli_args.extend(["--spider.arm-number", str(int(args["spider_arm_number"]))])
        if args.get("spider_circle_number") is not None:
            cli_args.extend(["--spider.circle-number", str(int(args["spider_circle_number"]))])
        if args.get("spider_space_radius") is not None:
            cli_args.extend(["--spider.space-radius", str(float(args["spider_space_radius"]))])
    elif net_type == "random":
        cli_args.append("--rand")
        if args.get("rand_iterations") is not None:
            cli_args.extend(["--rand.iterations", str(int(args["rand_iterations"]))])
    else:
        raise ValueError("Unsupported network_type '%s'. Choose 'grid', 'spider', or 'random'." % net_type)

    if args.get("num_lanes") is not None:
        cli_args.extend(["--default.lanenumber", str(int(args["num_lanes"]))])
    if args.get("speed") is not None:
        cli_args.extend(["--default.speed", str(float(args["speed"]))])
    if args.get("junction_type"):
        cli_args.extend(["--default-junction-type", str(args["junction_type"])])
    if args.get("tls_guess"):
        cli_args.append("--tls.guess")
    if args.get("no_turnarounds"):
        cli_args.append("--no-turnarounds")
    if args.get("sidewalks"):
        cli_args.append("--sidewalks.guess")
    if args.get("bikelanes"):
        cli_args.append("--bikelanes.guess")
    if args.get("seed") is not None:
        cli_args.extend(["--seed", str(int(args["seed"]))])

    extra_args = args.get("extra_args") or []
    cli_args.extend([str(x) for x in extra_args])

    res = run_application_binary("netgenerate", cli_args, timeout=120)
    if res["returncode"] != 0:
        raise RuntimeError("netgenerate failed (exit %d): %s" % (res["returncode"], res["stderr"]))

    summary = inspect_network({"net_file": output_file})
    return {
        "output_file": output_file,
        "command": res["command"],
        "warnings": res["stderr"] if res["stderr"] else None,
        "network_summary": summary,
    }


def convert_network(args):
    """Convert OSM, OpenDRIVE, MATSim, or plain XML inputs into a SUMO .net.xml via netconvert."""
    output_file = os.path.abspath(args["output_file"])
    out_dir = os.path.dirname(output_file)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    cli_args = ["-o", output_file]
    input_mappings = (
        ("osm_file", "--osm-files"),
        ("sumo_net_file", "--sumo-net-file"),
        ("opendrive_file", "--opendrive-files"),
        ("node_file", "--node-files"),
        ("edge_file", "--edge-files"),
        ("connection_file", "--connection-files"),
        ("tllogic_file", "--tllogic-files"),
        ("type_file", "--type-files"),
    )
    has_input = False
    for key, flag in input_mappings:
        val = args.get(key)
        if val:
            has_input = True
            cli_args.extend([flag, os.path.abspath(val)])

    extra_args = args.get("extra_args") or []
    if not has_input and not extra_args:
        raise ValueError(
            "Provide at least one input file (osm_file, sumo_net_file, opendrive_file, "
            "node_file/edge_file) or extra_args."
        )

    if args.get("geometry_remove"):
        cli_args.append("--geometry.remove")
    if args.get("ramps_guess"):
        cli_args.append("--ramps.guess")
    if args.get("junctions_join"):
        cli_args.append("--junctions.join")
    if args.get("tls_guess_signals"):
        cli_args.append("--tls.guess-signals")
    if args.get("tls_discard_simple"):
        cli_args.append("--tls.discard-simple")
    if args.get("no_turnarounds"):
        cli_args.append("--no-turnarounds")

    cli_args.extend([str(x) for x in extra_args])
    res = run_application_binary("netconvert", cli_args, timeout=180)
    if res["returncode"] != 0:
        raise RuntimeError("netconvert failed (exit %d): %s" % (res["returncode"], res["stderr"]))

    summary = inspect_network({"net_file": output_file})
    return {
        "output_file": output_file,
        "command": res["command"],
        "warnings": res["stderr"] if res["stderr"] else None,
        "network_summary": summary,
    }


def inspect_network(args):
    """Return comprehensive structural, geometric, and traffic-light statistics for a .net.xml."""
    raw_net_file = args["net_file"]
    net_file = os.path.abspath(raw_net_file)
    net = load_net_cached(net_file, with_internal=True)

    all_edges = net.getEdges(withInternal=True)
    normal_edges = net.getEdges(withInternal=False)
    internal_edge_count = len(all_edges) - len(normal_edges)

    total_edge_length_m = 0.0
    total_lane_length_m = 0.0
    total_lanes = 0
    speeds = []
    lanes_hist = Counter()

    for edge in normal_edges:
        length = edge.getLength()
        num_lanes = edge.getLaneNumber()
        total_edge_length_m += length
        total_lane_length_m += length * num_lanes
        total_lanes += num_lanes
        speeds.append(edge.getSpeed())
        lanes_hist[str(num_lanes)] += 1

    nodes = net.getNodes()
    node_types = Counter(n.getType() or "unknown" for n in nodes)

    tls_list = net.getTrafficLights()
    tls_ids = sorted(t.getID() for t in tls_list)

    bbox_xy = net.getBBoxXY()
    has_geo = net.hasGeoProj()
    bbox_lonlat = None
    if has_geo:
        try:
            bl_lon, bl_lat = _convert_geo(net, bbox_xy[0][0], bbox_xy[0][1], False)
            tr_lon, tr_lat = _convert_geo(net, bbox_xy[1][0], bbox_xy[1][1], False)
            bbox_lonlat = {
                "min_lon": round(bl_lon, 7),
                "min_lat": round(bl_lat, 7),
                "max_lon": round(tr_lon, 7),
                "max_lat": round(tr_lat, 7),
            }
        except Exception:
            bbox_lonlat = None

    return {
        "net_file": raw_net_file,
        "version": net.getVersion(),
        "edge_count": len(normal_edges),
        "internal_edge_count": internal_edge_count,
        "lane_count": total_lanes,
        "total_road_length_km": round(total_edge_length_m / 1000.0, 4),
        "total_lane_length_km": round(total_lane_length_m / 1000.0, 4),
        "speed_mps": {
            "min": round(min(speeds), 2) if speeds else 0.0,
            "max": round(max(speeds), 2) if speeds else 0.0,
            "mean": round(sum(speeds) / len(speeds), 2) if speeds else 0.0,
        },
        "edges_by_lane_count": dict(sorted(lanes_hist.items())),
        "junction_count": len(nodes),
        "junction_types": dict(sorted(node_types.items())),
        "traffic_light_count": len(tls_ids),
        "traffic_light_ids": tls_ids[:50],
        "roundabout_count": len(net.getRoundabouts()),
        "has_geo_projection": has_geo,
        "bbox_xy": {
            "min_x": round(bbox_xy[0][0], 2),
            "min_y": round(bbox_xy[0][1], 2),
            "max_x": round(bbox_xy[1][0], 2),
            "max_y": round(bbox_xy[1][1], 2),
        } if normal_edges else None,
        "bbox_lonlat": bbox_lonlat,
    }


def _serialize_edge(edge, distance_m=None):
    all_vclasses = SUMO_VEHICLE_CLASSES - SUMO_VEHICLE_CLASSES_DEPRECATED
    perms = set(edge.getPermissions()) & all_vclasses
    allows_all = len(perms) >= len(all_vclasses)
    tls_obj = edge.getTLS()
    item = {
        "id": edge.getID(),
        "name": edge.getName() or "",
        "from_node": edge.getFromNode().getID() if edge.getFromNode() else None,
        "to_node": edge.getToNode().getID() if edge.getToNode() else None,
        "num_lanes": edge.getLaneNumber(),
        "length_m": round(edge.getLength(), 2),
        "speed_mps": round(edge.getSpeed(), 2),
        "priority": edge.getPriority(),
        "type": edge.getType() or "",
        "tls_id": tls_obj.getID() if tls_obj else None,
        "is_fringe": edge.is_fringe(),
        "incoming_edges": sorted(e.getID() for e in edge.getIncoming().keys() if e.getFunction() == ""),
        "outgoing_edges": sorted(e.getID() for e in edge.getOutgoing().keys() if e.getFunction() == ""),
        "allowed_vclasses": ["all"] if allows_all else sorted(perms),
        "lanes": [
            {
                "id": ln.getID(),
                "index": ln.getIndex(),
                "speed_mps": round(ln.getSpeed(), 2),
                "length_m": round(ln.getLength(), 2),
                "width_m": round(ln.getWidth(), 2),
            }
            for ln in edge.getLanes()
        ],
    }
    if distance_m is not None:
        item["distance_m"] = round(distance_m, 2)
    return item


def query_edges(args):
    """Filter and inspect road edges in a SUMO network by ID, attributes, vClass, or coordinates."""
    net = load_net_cached(args["net_file"], with_internal=False)
    edge_ids = args.get("edge_ids")
    vclass = args.get("vclass")
    name_contains = (args.get("name_contains") or "").lower().strip()
    min_lanes = args.get("min_lanes")
    min_speed = args.get("min_speed")
    only_fringe = bool(args.get("only_fringe", False))
    limit = int(args.get("limit", 50))

    near_x = args.get("near_x")
    near_y = args.get("near_y")
    near_lon = args.get("near_lon")
    near_lat = args.get("near_lat")
    radius_m = float(args.get("radius_m", 100.0))

    distances = {}
    if near_lon is not None and near_lat is not None:
        near_x, near_y = _convert_geo(net, float(near_lon), float(near_lat), True)

    if near_x is not None and near_y is not None:
        neighbors = net.getNeighboringEdges(
            float(near_x), float(near_y), r=radius_m, includeJunctions=False, allowFallback=True
        )
        neighbors.sort(key=lambda pair: pair[1])
        candidates = []
        for e, dist in neighbors:
            if e.getFunction() == "":
                candidates.append(e)
                distances[e.getID()] = dist
    elif edge_ids:
        candidates = []
        for eid in edge_ids:
            if net.hasEdge(eid):
                candidates.append(net.getEdge(eid))
    else:
        candidates = net.getEdges(withInternal=False)

    matched = []
    for edge in candidates:
        if vclass and not edge.allows(vclass):
            continue
        if name_contains and name_contains not in (edge.getName() or "").lower() and name_contains not in edge.getID().lower():  # noqa
            continue
        if min_lanes is not None and edge.getLaneNumber() < int(min_lanes):
            continue
        if min_speed is not None and edge.getSpeed() < float(min_speed):
            continue
        if only_fringe and not edge.is_fringe():
            continue
        matched.append(edge)

    total_matched = len(matched)
    sliced = matched[:limit] if limit > 0 else matched
    return {
        "total_matched": total_matched,
        "returned": len(sliced),
        "edges": [_serialize_edge(e, distances.get(e.getID())) for e in sliced],
    }


def query_junctions(args):
    """Inspect junctions (nodes) and traffic light signal programs in a SUMO .net.xml."""
    net = load_net_cached(args["net_file"], with_internal=False)
    junction_ids = args.get("junction_ids")
    junction_type = args.get("junction_type")
    only_tls = bool(args.get("only_traffic_lights", False))
    limit = int(args.get("limit", 50))

    if junction_ids:
        nodes = [net.getNode(jid) for jid in junction_ids if net.hasNode(jid)]
    else:
        nodes = net.getNodes()

    matched = []
    for node in nodes:
        ntype = node.getType() or ""
        if ntype == "internal":
            continue
        tls_id = node.getTLSID()
        if only_tls and not tls_id and "traffic_light" not in ntype:
            continue
        if junction_type and junction_type.lower() not in ntype.lower():
            continue
        matched.append(node)

    total_matched = len(matched)
    sliced = matched[:limit] if limit > 0 else matched

    results = []
    for node in sliced:
        coord = node.getCoord()
        tls_id = node.getTLSID()
        programs_out = []
        if tls_id and tls_id in net._id2tls:
            tls_obj = net.getTLS(tls_id)
            for prog_id, prog in tls_obj.getPrograms().items():
                programs_out.append({
                    "program_id": prog_id,
                    "type": prog.getType(),
                    "offset": prog.getOffset(),
                    "phases": [
                        {
                            "duration": ph.duration,
                            "state": ph.state,
                            "min_dur": ph.minDur,
                            "max_dur": ph.maxDur,
                            "name": ph.name,
                        }
                        for ph in prog.getPhases()
                    ],
                })
        results.append({
            "id": node.getID(),
            "type": node.getType(),
            "coord_xy": [round(coord[0], 2), round(coord[1], 2)],
            "tls_id": tls_id,
            "incoming_edges": sorted(e.getID() for e in node.getIncoming() if e.getFunction() == ""),
            "outgoing_edges": sorted(e.getID() for e in node.getOutgoing() if e.getFunction() == ""),
            "tls_programs": programs_out,
        })

    return {
        "total_matched": total_matched,
        "returned": len(results),
        "junctions": results,
    }


def find_optimal_route(args):
    """Compute the shortest or fastest route between two edges using sumolib's Dijkstra router."""
    net = load_net_cached(args["net_file"], with_internal=False)
    from_edge_id = args["from_edge"]
    to_edge_id = args["to_edge"]
    mode = args.get("mode", "fastest").lower()
    vclass = args.get("vclass")

    if not net.hasEdge(from_edge_id):
        raise ValueError("Origin edge '%s' does not exist in network." % from_edge_id)
    if not net.hasEdge(to_edge_id):
        raise ValueError("Destination edge '%s' does not exist in network." % to_edge_id)

    from_edge = net.getEdge(from_edge_id)
    to_edge = net.getEdge(to_edge_id)
    fastest = mode != "shortest"

    path, cost = net.getOptimalPath(from_edge, to_edge, fastest=fastest, vClass=vclass)
    if not path:
        return {
            "found": False,
            "from_edge": from_edge_id,
            "to_edge": to_edge_id,
            "mode": mode,
            "vclass": vclass,
            "edges": [],
        }

    edge_ids = [e.getID() for e in path]
    total_length = sum(e.getLength() for e in path)
    free_flow_time = sum(e.getLength() / max(e.getSpeed(), 0.001) for e in path)

    return {
        "found": True,
        "from_edge": from_edge_id,
        "to_edge": to_edge_id,
        "mode": mode,
        "vclass": vclass,
        "edge_count": len(edge_ids),
        "edges": edge_ids,
        "edges_attr": " ".join(edge_ids),
        "cost": round(cost, 3),
        "total_length_m": round(total_length, 2),
        "free_flow_travel_time_s": round(free_flow_time, 2),
    }


def convert_coordinates(args):
    """Convert between (lon, lat) and SUMO (x, y) coordinates and snap to the nearest lane."""
    net = load_net_cached(args["net_file"], with_internal=False)
    lon = args.get("lon")
    lat = args.get("lat")
    x = args.get("x")
    y = args.get("y")
    radius_m = float(args.get("search_radius_m", 200.0))
    vclass = args.get("vclass")

    if lon is not None and lat is not None:
        x_val, y_val = _convert_geo(net, float(lon), float(lat), True)
        lon_val, lat_val = float(lon), float(lat)
    elif x is not None and y is not None:
        x_val, y_val = float(x), float(y)
        if net.hasGeoProj():
            lon_val, lat_val = _convert_geo(net, x_val, y_val, False)
        else:
            lon_val, lat_val = None, None
    else:
        raise ValueError("Provide either (lon, lat) or (x, y).")

    nearest = net.getNearestLane(x_val, y_val, r=radius_m, vClass=vclass, isGeo=False, allowFallback=True)
    snap_info = None
    if nearest is not None:
        lane_obj, lane_pos, dist = nearest
        snap_info = {
            "lane_id": lane_obj.getID(),
            "edge_id": lane_obj.getEdge().getID(),
            "lane_pos_m": round(lane_pos, 2),
            "distance_m": round(dist, 2),
        }

    return {
        "x": round(x_val, 3),
        "y": round(y_val, 3),
        "lon": round(lon_val, 7) if lon_val is not None else None,
        "lat": round(lat_val, 7) if lat_val is not None else None,
        "nearest_lane": snap_info,
    }


def check_network_connectivity(args):
    """Analyze weak connectivity components and optional source reachability of a SUMO network."""
    net = load_net_cached(args["net_file"], with_internal=False)
    vclass = args.get("vclass")
    source_edge_id = args.get("source_edge")

    normal_edges = [e for e in net.getEdges(withInternal=False) if vclass is None or e.allows(vclass)]
    edges_left = set(normal_edges)
    components = []

    while edges_left:
        comp = set()
        queue = [edges_left.pop()]
        while queue:
            curr = queue.pop(0)
            comp.add(curr.getID())
            neighbors = list(curr.getOutgoing().keys()) + list(curr.getIncoming().keys())
            for nxt in neighbors:
                if nxt in edges_left and nxt.getFunction() == "":
                    if vclass is None or nxt.allows(vclass):
                        edges_left.remove(nxt)
                        queue.append(nxt)
        components.append(sorted(comp))

    components.sort(key=len, reverse=True)
    largest = len(components[0]) if components else 0
    total = len(normal_edges)

    reachability = None
    if source_edge_id:
        if not net.hasEdge(source_edge_id):
            raise ValueError("Edge '%s' does not exist in network." % source_edge_id)
        src = net.getEdge(source_edge_id)
        visited = set([src])
        queue = [src]
        while queue:
            curr = queue.pop(0)
            allowed_out = curr.getAllowedOutgoing(vclass)
            for nxt in allowed_out.keys():
                if nxt.getFunction() == "" and nxt not in visited:
                    visited.add(nxt)
                    queue.append(nxt)
        reachability = {
            "source_edge": source_edge_id,
            "reachable_edge_count": len(visited),
            "reachable_ratio": round(len(visited) / float(total), 4) if total > 0 else 0.0,
            "unreachable_sample": sorted(
                e.getID() for e in set(normal_edges) - visited
            )[:30],
        }

    return {
        "total_edges_checked": total,
        "vclass": vclass,
        "is_fully_weakly_connected": len(components) <= 1,
        "component_count": len(components),
        "largest_component_size": largest,
        "largest_component_ratio": round(largest / float(total), 4) if total > 0 else 1.0,
        "disconnected_components": [
            {"size": len(c), "sample_edges": c[:15]}
            for c in components[1:11]
        ],
        "reachability": reachability,
    }
