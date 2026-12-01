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

# @file    traci_manager.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
Stateful multi-session TraCI controller for SUMO MCP.

Allows AI agents to launch live SUMO/SUMO-GUI sessions, advance simulation steps,
inspect and control individual vehicles, switch or tune traffic light phases, and
query real-time edge/lane congestion metrics safely over MCP stdio.
"""

import atexit
import functools
import inspect
import math
import os
import subprocess
import sys
import tempfile
import time

from .binaries import cancellable
from .binaries import check_cancelled
from .binaries import configure_environment
from .binaries import resolve_binary

configure_environment()

from sumolib.miscutils import getFreeSocketPort  # noqa
import traci  # noqa
from traci import connection as traci_connection  # noqa
from traci.domain import DOMAINS  # noqa
from traci.exceptions import FatalTraCIError, TraCIException  # noqa
from traci._simulation import Stage  # noqa
from traci._trafficlight import Logic  # noqa

# methods of the connection itself which are available via traci_call
_CONNECTION_METHODS = ("getVersion", "hasGUI", "load", "simulationStep")

_SESSIONS = {}


def _read_log(log):
    """Return the last messages of SUMO."""
    try:
        log.seek(0)
        return log.read().decode("utf-8", "replace").strip()[-4000:]
    except (OSError, ValueError):
        return ""


def _discard_session(sid):
    """Forget about a session which cannot be used any more and return a description of what happened to it."""
    con = traci_connection._connections.pop(sid, None)
    if con is not None:
        if traci_connection._connections.get("") is con:
            del traci_connection._connections[""]
        if con._socket is not None:
            con._socket.close()
    meta = _SESSIONS.pop(sid, None)
    if meta is None:
        return ""
    proc = meta["process"]
    try:
        # SUMO may still be writing its last message
        proc.wait(10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
    message = "exit code %s" % proc.returncode
    log = _read_log(meta["log"])
    meta["log"].close()
    return message + (": " + log if log else "")


def _cleanup_all_sessions():
    for sid in list(_SESSIONS.keys()):
        try:
            con = traci_connection.get(sid)
            # at exit a call may still be in progress
            if con._lock.acquire(timeout=1):
                con._lock.release()
                con.close(wait=True)
            else:
                _SESSIONS[sid]["process"].kill()
        except Exception:
            pass
        _discard_session(sid)


atexit.register(_cleanup_all_sessions)


def _get_session_conn(session_id="default"):
    sid = session_id or "default"
    if sid not in _SESSIONS or not traci_connection.has(sid):
        _discard_session(sid)
        raise RuntimeError(
            "TraCI session '%s' is not active. Call 'traci_start_session' first." % sid
        )
    return sid, traci_connection.get(sid)


def _session_tool(func):
    """Discard the session if SUMO terminates while executing the tool."""
    @functools.wraps(func)
    def wrapper(args):
        try:
            return func(args)
        except (FatalTraCIError, OSError) as exc:
            sid = args.get("session_id") or "default"
            if sid not in _SESSIONS:
                raise
            if isinstance(exc, OSError) and _SESSIONS[sid]["process"].poll() is None:
                raise
            raise RuntimeError("TraCI session '%s' ended, SUMO terminated (%s)." % (sid, _discard_session(sid)))
    return wrapper


def _snapshot_simulation(con, sid):
    sim = con.simulation
    veh_ids = con.vehicle.getIDList()
    halting = 0
    speed_sum = 0.0
    for vid in veh_ids:
        spd = con.vehicle.getSpeed(vid)
        speed_sum += spd
        if spd < 0.1:
            halting += 1

    return {
        "session_id": sid,
        "sim_time_s": round(sim.getTime(), 3),
        "min_expected_vehicles": sim.getMinExpectedNumber(),
        "active_vehicle_count": len(veh_ids),
        "halting_vehicle_count": halting,
        "mean_vehicle_speed_mps": round(speed_sum / len(veh_ids), 3) if veh_ids else 0.0,
        "departed_this_step": sim.getDepartedNumber(),
        "arrived_this_step": sim.getArrivedNumber(),
        "starting_teleports_this_step": sim.getStartingTeleportNumber(),
        "collisions_this_step": sim.getCollidingVehiclesNumber(),
    }


def connect(port, proc, label=None):
    """Connect to SUMO which may need a while for loading the network."""
    while True:
        check_cancelled()
        try:
            return traci_connection.Connection("localhost", port, proc, None, True, label)
        except OSError:
            if proc.poll() is not None:
                raise FatalTraCIError("SUMO terminated.")
            time.sleep(0.1)


def traci_start_session(args):
    """Launch a live SUMO (or sumo-gui) TraCI session under a named session_id."""
    session_id = str(args.get("session_id") or "default")
    if session_id in _SESSIONS and _SESSIONS[session_id]["process"].poll() is not None:
        _discard_session(session_id)
    if traci_connection.has(session_id):
        raise RuntimeError(
            "TraCI session '%s' is already active. Close it first or choose another session_id."
            % session_id
        )

    use_gui = bool(args.get("gui", False))
    binary_name = "sumo-gui" if use_gui else "sumo"
    binary_path = resolve_binary(binary_name, required=True)

    config_file = args.get("config_file")
    net_file = args.get("net_file")
    if not config_file and not net_file:
        raise ValueError("Provide either 'config_file' (.sumocfg) or 'net_file'.")

    cmd = [binary_path, "--no-step-log"]
    if config_file:
        cmd.extend(["-c", os.path.abspath(config_file)])
    else:
        cmd.extend(["-n", os.path.abspath(net_file)])
        route_files = args.get("route_files")
        if route_files:
            if isinstance(route_files, (list, tuple)):
                cmd.extend(["-r", ",".join(os.path.abspath(p) for p in route_files)])
            else:
                cmd.extend(["-r", ",".join(os.path.abspath(p.strip()) for p in str(route_files).split(","))])
        additional_files = args.get("additional_files")
        if additional_files:
            if isinstance(additional_files, (list, tuple)):
                cmd.extend(["-a", ",".join(os.path.abspath(p) for p in additional_files)])
            else:
                cmd.extend(["-a", ",".join(os.path.abspath(p.strip()) for p in str(additional_files).split(","))])

    if args.get("step_length") is not None:
        cmd.extend(["--step-length", str(float(args["step_length"]))])
    if args.get("seed") is not None:
        cmd.extend(["--seed", str(int(args["seed"]))])
    if use_gui and args.get("auto_start", True):
        cmd.append("--start")

    extra_args = args.get("extra_args") or []
    cmd.extend([str(x) for x in extra_args])

    port = getFreeSocketPort()
    log = tempfile.TemporaryFile()
    # SUMO must neither read the stdin nor write to the stdout used by MCP
    kwargs = {} if os.name == "nt" else {"start_new_session": True}
    proc = subprocess.Popen(cmd + ["--remote-port", str(port)], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                            stderr=log, **kwargs)
    _SESSIONS[session_id] = {
        "binary": binary_path,
        "gui": use_gui,
        "command": cmd,
        "process": proc,
        "log": log,
    }
    try:
        with cancellable(proc):
            con = connect(port, proc, session_id)
            version_info = con.getVersion()
    except BaseException as exc:
        if proc.poll() is None and not isinstance(exc, FatalTraCIError):
            proc.kill()
        reason = _discard_session(session_id)
        check_cancelled()
        if isinstance(exc, (TraCIException, FatalTraCIError, OSError)):
            raise RuntimeError("Could not start TraCI session '%s' (%s)." % (session_id, reason))
        raise
    _SESSIONS[session_id]["traci_api_version"] = version_info[0]
    _SESSIONS[session_id]["sumo_version"] = version_info[1]

    state = _snapshot_simulation(con, session_id)
    state["traci_api_version"] = version_info[0]
    state["sumo_version"] = version_info[1]
    state["traffic_light_ids"] = list(con.trafficlight.getIDList())
    return state


def traci_list_sessions(_args):
    """List all active TraCI simulation sessions and their current simulation times."""
    active = []
    ended = []
    for sid in list(_SESSIONS.keys()):
        if traci_connection.has(sid):
            con = traci_connection.get(sid)
            meta = _SESSIONS[sid]
            try:
                con.simulation.getTime()
            except (FatalTraCIError, OSError):
                ended.append({"session_id": sid, "reason": _discard_session(sid)})
                continue
            active.append({
                "session_id": sid,
                "sim_time_s": round(con.simulation.getTime(), 3),
                "active_vehicles": con.vehicle.getIDCount(),
                "min_expected_vehicles": con.simulation.getMinExpectedNumber(),
                "gui": meta["gui"],
                "sumo_version": meta["sumo_version"],
            })
        else:
            ended.append({"session_id": sid, "reason": _discard_session(sid)})
    result = {"active_session_count": len(active), "sessions": active}
    if ended:
        result["ended_sessions"] = ended
    return result


@_session_tool
def traci_close_session(args):
    """Gracefully close a running TraCI simulation session (or all sessions if close_all=True)."""
    if args.get("close_all"):
        closed = list(_SESSIONS.keys())
        _cleanup_all_sessions()
        return {"closed_sessions": closed}

    sid, con = _get_session_conn(args.get("session_id"))
    con.close(wait=True)
    _discard_session(sid)
    return {"closed_session": sid}


@_session_tool
def traci_step(args):
    """Advance a live TraCI simulation by N steps or up to target_time and return KPIs."""
    sid, con = _get_session_conn(args.get("session_id"))
    target_time = args.get("target_time")
    num_steps = int(args.get("num_steps", 1))

    total_departed = 0
    total_arrived = 0
    total_teleports = 0
    total_collisions = 0
    steps_executed = 0

    if target_time is not None:
        target_f = float(target_time)
        while con.simulation.getTime() < target_f:
            check_cancelled()
            con.simulationStep()
            steps_executed += 1
            total_departed += con.simulation.getDepartedNumber()
            total_arrived += con.simulation.getArrivedNumber()
            total_teleports += con.simulation.getStartingTeleportNumber()
            total_collisions += con.simulation.getCollidingVehiclesNumber()
    else:
        if num_steps < 1:
            raise ValueError("num_steps must be >= 1.")
        for _ in range(num_steps):
            check_cancelled()
            con.simulationStep()
            steps_executed += 1
            total_departed += con.simulation.getDepartedNumber()
            total_arrived += con.simulation.getArrivedNumber()
            total_teleports += con.simulation.getStartingTeleportNumber()
            total_collisions += con.simulation.getCollidingVehiclesNumber()

    snap = _snapshot_simulation(con, sid)
    snap["steps_executed"] = steps_executed
    snap["interval_totals"] = {
        "departed": total_departed,
        "arrived": total_arrived,
        "teleports": total_teleports,
        "collisions": total_collisions,
    }
    return snap


@_session_tool
def traci_get_vehicles(args):
    """Query active vehicles in a live TraCI session with detailed kinematics and route states."""
    sid, con = _get_session_conn(args.get("session_id"))
    requested_ids = args.get("vehicle_ids")
    road_filter = args.get("edge_id")
    limit = int(args.get("limit", 50))

    all_ids = con.vehicle.getIDList()
    if requested_ids:
        all_set = set(all_ids)
        target_ids = [vid for vid in requested_ids if vid in all_set]
    else:
        target_ids = list(all_ids)

    vehicles_out = []
    for vid in target_ids:
        road_id = con.vehicle.getRoadID(vid)
        if road_filter and road_id != road_filter:
            continue
        pos = con.vehicle.getPosition(vid)
        leader = con.vehicle.getLeader(vid, 100.0)
        leader_info = None
        if leader is not None and leader[0] != "":
            leader_info = {"leader_id": leader[0], "gap_m": round(leader[1], 2)}

        vehicles_out.append({
            "vehicle_id": vid,
            "type_id": con.vehicle.getTypeID(vid),
            "road_id": road_id,
            "lane_id": con.vehicle.getLaneID(vid),
            "lane_index": con.vehicle.getLaneIndex(vid),
            "lane_position_m": round(con.vehicle.getLanePosition(vid), 2),
            "position_xy": [round(pos[0], 2), round(pos[1], 2)],
            "speed_mps": round(con.vehicle.getSpeed(vid), 3),
            "acceleration_mps2": round(con.vehicle.getAcceleration(vid), 3),
            "waiting_time_s": round(con.vehicle.getWaitingTime(vid), 2),
            "accumulated_waiting_time_s": round(con.vehicle.getAccumulatedWaitingTime(vid), 2),
            "time_loss_s": round(con.vehicle.getTimeLoss(vid), 2),
            "route_id": con.vehicle.getRouteID(vid),
            "route_index": con.vehicle.getRouteIndex(vid),
            "co2_mg_per_s": round(con.vehicle.getCO2Emission(vid), 2),
            "leader": leader_info,
        })
        if limit > 0 and len(vehicles_out) >= limit:
            break

    return {
        "session_id": sid,
        "sim_time_s": round(con.simulation.getTime(), 3),
        "total_active_vehicles": len(all_ids),
        "returned": len(vehicles_out),
        "vehicles": vehicles_out,
    }


def _default_stop_place(con, vid, edge_id, lane_index, pos):
    """Choose the lane and position of a stop if they are not given."""
    on_edge = con.vehicle.getRoadID(vid) == edge_id
    if lane_index is None:
        vclass = con.vehicle.getVehicleClass(vid)
        usable = []
        for index in range(con.edge.getLaneNumber(edge_id)):
            lane_id = "%s_%d" % (edge_id, index)
            allowed = con.lane.getAllowed(lane_id)
            if (not allowed or vclass in allowed) and vclass not in con.lane.getDisallowed(lane_id):
                usable.append(index)
        if not usable:
            raise ValueError("Vehicle '%s' is not allowed on any lane of edge '%s'." % (vid, edge_id))
        current = con.vehicle.getLaneIndex(vid)
        lane_index = current if on_edge and current in usable else usable[0]
    if pos is None:
        pos = min(10.0, con.lane.getLength("%s_%d" % (edge_id, int(lane_index))))
        if on_edge and con.vehicle.getRouteIndex(vid) >= 0:
            speed = con.vehicle.getSpeed(vid)
            # the braking distance plus some reaction time
            brake_gap = speed * speed / (2 * con.vehicle.getDecel(vid))
            reachable = con.vehicle.getLanePosition(vid) + brake_gap + 2 * speed + 1
            pos = min(max(pos, reachable), con.lane.getLength("%s_%d" % (edge_id, int(lane_index))))
    return int(lane_index), float(pos)


@_session_tool
def traci_control_vehicle(args):
    """Add, reroute, change speed/lane, stop, resume, or remove a vehicle in a live TraCI session."""
    sid, con = _get_session_conn(args.get("session_id"))
    action = args["action"]
    vid = str(args["vehicle_id"])

    if action == "add":
        route_id = args.get("route_id")
        edges = args.get("edges")
        if not route_id:
            if not edges:
                raise ValueError("Action 'add' requires either 'route_id' or 'edges'.")
            route_id = "mcp_route_%s_%d" % (vid, int(con.simulation.getTime() * 1000))
            edge_list = edges if isinstance(edges, (list, tuple)) else str(edges).split()
            con.route.add(route_id, edge_list)
        type_id = str(args.get("type_id") or "DEFAULT_VEHTYPE")
        depart = str(args.get("depart") or "now")
        depart_lane = str(args.get("depart_lane") or "first")
        depart_speed = str(args.get("depart_speed") or "0")
        con.vehicle.add(
            vid,
            route_id,
            typeID=type_id,
            depart=depart,
            departLane=depart_lane,
            departSpeed=depart_speed,
        )
    elif action == "set_speed":
        if args.get("speed") is None:
            raise ValueError("Action 'set_speed' requires 'speed' (m/s, or -1 to restore car-following).")
        con.vehicle.setSpeed(vid, float(args["speed"]))
    elif action == "slow_down":
        if args.get("speed") is None or args.get("duration") is None:
            raise ValueError("Action 'slow_down' requires 'speed' and 'duration'.")
        con.vehicle.slowDown(vid, float(args["speed"]), float(args["duration"]))
    elif action == "change_target":
        if not args.get("target_edge"):
            raise ValueError("Action 'change_target' requires 'target_edge'.")
        con.vehicle.changeTarget(vid, str(args["target_edge"]))
    elif action == "reroute_traveltime":
        con.vehicle.rerouteTraveltime(vid, currentTravelTimes=True)
    elif action == "change_lane":
        if args.get("lane_index") is None or args.get("duration") is None:
            raise ValueError("Action 'change_lane' requires 'lane_index' and 'duration'.")
        con.vehicle.changeLane(vid, int(args["lane_index"]), float(args["duration"]))
    elif action == "stop":
        edge_id = str(args.get("edge_id") or con.vehicle.getRoadID(vid))
        lane_index, pos = _default_stop_place(con, vid, edge_id, args.get("lane_index"), args.get("pos"))
        duration = float(args.get("duration", 30.0))
        con.vehicle.setStop(vid, edge_id, pos=pos, laneIndex=lane_index, duration=duration)
    elif action == "resume":
        con.vehicle.resume(vid)
    elif action == "remove":
        con.vehicle.remove(vid)
    else:
        raise ValueError(
            "Unsupported vehicle action '%s'. Valid actions: add, set_speed, slow_down, "
            "change_target, reroute_traveltime, change_lane, stop, resume, remove." % action
        )

    return {
        "session_id": sid,
        "sim_time_s": round(con.simulation.getTime(), 3),
        "vehicle_id": vid,
        "action": action,
        "status": "applied",
    }


@_session_tool
def traci_traffic_lights(args):
    """Inspect or control traffic lights (phases, durations, RYG states, programs) in a live TraCI session."""
    sid, con = _get_session_conn(args.get("session_id"))
    action = args.get("action", "inspect")
    tls_id = args.get("tls_id")

    if action == "inspect":
        all_tls = list(con.trafficlight.getIDList())
        target_ids = [tls_id] if tls_id else all_tls
        sim_time = con.simulation.getTime()
        items = []
        for tid in target_ids:
            logics = con.trafficlight.getAllProgramLogics(tid)
            programs = []
            for lg in logics:
                programs.append({
                    "program_id": lg.programID,
                    "type": lg.type,
                    "current_phase_index": lg.currentPhaseIndex,
                    "phases": [
                        {
                            "index": idx,
                            "duration": ph.duration,
                            "state": ph.state,
                            "min_dur": ph.minDur,
                            "max_dur": ph.maxDur,
                            "name": ph.name,
                        }
                        for idx, ph in enumerate(lg.phases)
                    ],
                })
            next_sw = con.trafficlight.getNextSwitch(tid)
            items.append({
                "tls_id": tid,
                "program_id": con.trafficlight.getProgram(tid),
                "phase_index": con.trafficlight.getPhase(tid),
                "phase_name": con.trafficlight.getPhaseName(tid),
                "ryg_state": con.trafficlight.getRedYellowGreenState(tid),
                "phase_duration_s": round(con.trafficlight.getPhaseDuration(tid), 2),
                "spent_duration_s": round(con.trafficlight.getSpentDuration(tid), 2),
                "remaining_s": round(max(0.0, next_sw - sim_time), 2),
                "controlled_lanes": list(dict.fromkeys(con.trafficlight.getControlledLanes(tid))),
                "programs": programs,
            })
        return {
            "session_id": sid,
            "sim_time_s": round(sim_time, 3),
            "traffic_light_count": len(items),
            "traffic_lights": items,
        }

    if not tls_id:
        raise ValueError("Controlling a traffic light requires 'tls_id'.")

    if action == "set_phase":
        if args.get("phase_index") is None:
            raise ValueError("Action 'set_phase' requires 'phase_index'.")
        con.trafficlight.setPhase(tls_id, int(args["phase_index"]))
    elif action == "set_phase_duration":
        if args.get("duration") is None:
            raise ValueError("Action 'set_phase_duration' requires 'duration' (remaining seconds).")
        con.trafficlight.setPhaseDuration(tls_id, float(args["duration"]))
    elif action == "set_ryg_state":
        if not args.get("ryg_state"):
            raise ValueError("Action 'set_ryg_state' requires 'ryg_state'.")
        con.trafficlight.setRedYellowGreenState(tls_id, str(args["ryg_state"]))
    elif action == "set_program":
        if args.get("program_id") is None:
            raise ValueError("Action 'set_program' requires 'program_id'.")
        con.trafficlight.setProgram(tls_id, str(args["program_id"]))
    else:
        raise ValueError(
            "Unsupported action '%s'. Valid actions: inspect, set_phase, set_phase_duration, "
            "set_ryg_state, set_program." % action
        )

    return {
        "session_id": sid,
        "sim_time_s": round(con.simulation.getTime(), 3),
        "tls_id": tls_id,
        "action": action,
        "current_program": con.trafficlight.getProgram(tls_id),
        "current_phase_index": con.trafficlight.getPhase(tls_id),
        "current_ryg_state": con.trafficlight.getRedYellowGreenState(tls_id),
    }


@_session_tool
def traci_network_metrics(args):
    """Query live congestion, occupancy, waiting time, and speed metrics across edges or lanes."""
    sid, con = _get_session_conn(args.get("session_id"))
    domain_type = args.get("domain", "edge").lower()
    ids = args.get("ids")
    only_occupied = bool(args.get("only_occupied", True))
    sort_by = args.get("sort_by", "halting_vehicles")
    limit = int(args.get("limit", 30))

    dom = con.lane if domain_type == "lane" else con.edge
    candidate_ids = ids if ids else [x for x in dom.getIDList() if not x.startswith(":")]

    rows = []
    for item_id in candidate_ids:
        veh_num = dom.getLastStepVehicleNumber(item_id)
        if only_occupied and not ids and veh_num == 0:
            continue
        rows.append({
            "id": item_id,
            "vehicle_count": veh_num,
            "halting_vehicles": dom.getLastStepHaltingNumber(item_id),
            "mean_speed_mps": round(dom.getLastStepMeanSpeed(item_id), 3),
            "occupancy_pct": round(dom.getLastStepOccupancy(item_id), 2),
            "waiting_time_s": round(dom.getWaitingTime(item_id), 2),
            "travel_time_s": round(dom.getTraveltime(item_id), 2),
            "co2_mg_per_s": round(dom.getCO2Emission(item_id), 2),
        })

    if sort_by in ("vehicle_count", "halting_vehicles", "occupancy_pct", "waiting_time_s"):
        rows.sort(key=lambda r: r[sort_by], reverse=True)
    elif sort_by == "lowest_speed":
        rows.sort(key=lambda r: r["mean_speed_mps"])

    return {
        "session_id": sid,
        "sim_time_s": round(con.simulation.getTime(), 3),
        "domain": domain_type,
        "matched_count": len(rows),
        "returned": min(len(rows), limit) if limit > 0 else len(rows),
        "items": rows[:limit] if limit > 0 else rows,
    }


def _to_json(value):
    """Convert a TraCI result to plain JSON types."""
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else str(value)
    if isinstance(value, dict):
        return {str(k): _to_json(v) for k, v in value.items()}
    if hasattr(value, "_fields"):
        return {k: _to_json(getattr(value, k)) for k in value._fields}
    if isinstance(value, (list, tuple)):
        return [_to_json(v) for v in value]
    if isinstance(value, (set, frozenset)):
        return sorted(_to_json(v) for v in value)
    if isinstance(value, bytes):
        return value.decode("utf-8", "replace")
    if hasattr(value, "__dict__"):
        return {k: _to_json(v) for k, v in vars(value).items() if not k.startswith("_")}
    return str(value)


def _make_logic(desc):
    """Build a traffic light Logic from the dict returned for getAllProgramLogics."""
    if not isinstance(desc, dict):
        return desc
    desc = dict(desc)
    desc["phases"] = [traci.trafficlight.Phase(**p) if isinstance(p, dict) else traci.trafficlight.Phase(*p)
                      for p in desc.get("phases", [])]
    return Logic(**desc)


def _make_stage(desc):
    return Stage(**desc) if isinstance(desc, dict) else desc


def _make_subscription_parameters(desc):
    """JSON has neither integer keys nor tuples."""
    if not isinstance(desc, dict):
        return desc
    return {int(k): tuple(v) if isinstance(v, list) else v for k, v in desc.items()}


# parameters which need an object instead of plain JSON
_PARAMETER_FACTORIES = {
    "logic": _make_logic,
    "stage": _make_stage,
    "parameters": _make_subscription_parameters,
}


def _callable_methods(con, domain):
    """Return the public methods of a TraCI domain by name."""
    if domain == "connection":
        owner, names = (con or traci_connection.Connection), _CONNECTION_METHODS
    else:
        owner = getattr(con, domain) if con else getattr(traci, domain)
        names = [n for n in dir(type(owner)) if not n.startswith("_")]
    return {n: getattr(owner, n) for n in names if inspect.isroutine(getattr(owner, n))}


@_session_tool
def traci_call(args):
    """Call any public method of any TraCI domain or list the methods if none is given."""
    domain = args["domain"]
    if domain not in list_traci_domains():
        raise ValueError("Unknown TraCI domain '%s'." % domain)
    method = args.get("method")
    if not method:
        result = []
        for name, func in sorted(_callable_methods(None, domain).items()):
            params = [str(p) for p in inspect.signature(func).parameters.values() if p.name != "self"]
            result.append("%s(%s)" % (name, ", ".join(params)))
        return {"domain": domain, "methods": result}

    sid, con = _get_session_conn(args.get("session_id"))
    methods = _callable_methods(con, domain)
    if method not in methods:
        raise ValueError("TraCI domain '%s' has no method '%s'." % (domain, method))
    func = methods[method]
    try:
        bound = inspect.signature(func).bind(*(args.get("args") or []), **(args.get("kwargs") or {}))
    except TypeError as exc:
        raise ValueError("%s.%s%s: %s" % (domain, method, inspect.signature(func), exc))
    for name, value in list(bound.arguments.items()):
        if name in _PARAMETER_FACTORIES:
            bound.arguments[name] = _PARAMETER_FACTORIES[name](value)
    value = func(*bound.args, **bound.kwargs)
    return {"session_id": sid, "domain": domain, "method": method, "result": _to_json(value)}


def list_traci_domains():
    """Return the names of the domains available via traci_call."""
    return sorted(set(d._name for d in DOMAINS)) + ["connection"]
