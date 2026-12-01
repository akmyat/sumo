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

# @file    demand.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
MCP tools for SUMO traffic demand modeling: random trip/route generation via
randomTrips.py, structured .rou.xml authoring (chronologically sorted), and
dynamic user assignment / shortest-path routing via duarouter.
"""

import os
import sys
import xml.etree.ElementTree as ET
from xml.sax.saxutils import quoteattr

from .binaries import configure_environment
from .binaries import get_repo_root
from .binaries import run_application_binary
from .binaries import run_process

configure_environment()

import sumolib  # noqa
from sumolib.miscutils import openz, parseTime  # noqa


def _count_route_elements(xml_file):
    counts = {"vType": 0, "route": 0, "trip": 0, "vehicle": 0, "flow": 0, "person": 0}
    if not xml_file or not os.path.isfile(xml_file):
        return counts
    with openz(xml_file, "rb") as stream:
        for _event, elem in ET.iterparse(stream, events=("end",)):
            if elem.tag in counts:
                counts[elem.tag] += 1
            elem.clear()
    return counts


def generate_random_trips(args):
    """Generate random trips (and optionally routed .rou.xml) on a SUMO network using randomTrips.py."""
    net_file = os.path.abspath(args["net_file"])
    if not os.path.isfile(net_file):
        raise FileNotFoundError("Network file does not exist: %s" % net_file)

    trip_file = os.path.abspath(args.get("output_trip_file") or os.path.join(
        os.path.dirname(net_file), "trips.trips.xml"
    ))
    os.makedirs(os.path.dirname(trip_file), exist_ok=True)

    route_file = args.get("route_file")
    if route_file:
        route_file = os.path.abspath(route_file)
        os.makedirs(os.path.dirname(route_file), exist_ok=True)

    script_path = os.path.join(get_repo_root(), "tools", "randomTrips.py")
    if not os.path.isfile(script_path):
        raise FileNotFoundError("randomTrips.py not found at %s" % script_path)

    cmd = [sys.executable, script_path, "-n", net_file, "-o", trip_file]
    if route_file:
        cmd.extend(["-r", route_file])
    if args.get("begin") is not None:
        cmd.extend(["-b", str(float(args["begin"]))])
    if args.get("end") is not None:
        cmd.extend(["-e", str(float(args["end"]))])
    if args.get("period") is not None:
        cmd.extend(["-p", str(float(args["period"]))])
    if args.get("flows") is not None:
        cmd.extend(["--flows", str(int(args["flows"]))])
    if args.get("fringe_factor") is not None:
        cmd.extend(["--fringe-factor", str(args["fringe_factor"])])
    if args.get("min_distance") is not None:
        cmd.extend(["--min-distance", str(float(args["min_distance"]))])
    if args.get("vclass"):
        cmd.extend(["--vehicle-class", str(args["vclass"])])
    if args.get("prefix"):
        cmd.extend(["--prefix", str(args["prefix"])])
    if args.get("trip_attributes"):
        cmd.extend(["--trip-attributes", str(args["trip_attributes"])])
    if args.get("pedestrians"):
        cmd.append("--pedestrians")
    if args.get("validate"):
        cmd.append("--validate")
    if args.get("length_weighted"):
        cmd.append("--length")
    if args.get("lanes_weighted"):
        cmd.append("--lanes")
    if args.get("seed") is not None:
        cmd.extend(["--seed", str(int(args["seed"]))])

    extra_args = args.get("extra_args") or []
    cmd.extend([str(x) for x in extra_args])

    configure_environment()
    proc = run_process(cmd, timeout=180)
    if proc["returncode"] != 0:
        raise RuntimeError(
            "randomTrips.py failed (exit %d): %s" % (proc["returncode"], proc["stderr"] or proc["stdout"])
        )

    target_file = route_file if route_file and os.path.isfile(route_file) else trip_file
    return {
        "trip_file": trip_file,
        "route_file": route_file,
        "element_counts": _count_route_elements(target_file),
        "warnings": proc["stderr"] or None,
    }


def _format_attrs(attr_dict, skip_keys=()):
    parts = []
    for k, v in attr_dict.items():
        if k in skip_keys or v is None:
            continue
        if isinstance(v, (list, tuple)):
            val_str = " ".join(str(x) for x in v)
        else:
            val_str = str(v)
        parts.append("%s=%s" % (k, quoteattr(val_str)))
    return " ".join(parts)


def _depart_sort_key(elem_dict):
    raw = elem_dict.get("depart", elem_dict.get("begin", 0.0))
    try:
        # also handles hh:mm:ss
        return float(parseTime(str(raw)))
    except (TypeError, ValueError):
        return 0.0


_PLAN_ITEMS = ("walk", "ride", "personTrip", "stop")


def _render(tag, attrs, children, indent):
    start = "%s<%s %s" % (" " * indent, tag, _format_attrs(attrs))
    if not children:
        return start.rstrip() + "/>\n"
    return "%s>\n%s%s</%s>\n" % (start.rstrip(), "".join(children), " " * indent, tag)


def _as_dicts(value, what):
    items = value if isinstance(value, (list, tuple)) else [value]
    if not all(isinstance(item, dict) for item in items):
        raise ValueError("%s must be given as objects." % what)
    return items


def _render_params(params, indent):
    if isinstance(params, dict) and set(params) != {"key", "value"}:
        params = [{"key": k, "value": v} for k, v in params.items()]
    result = []
    for param in _as_dicts(params, "'params'"):
        if "key" not in param or "value" not in param:
            raise ValueError("Each entry of 'params' requires 'key' and 'value'.")
        result.append(_render("param", param, None, indent))
    return result


def _render_element(tag, item, indent=4):
    """Return the XML of an element including its nested elements."""
    attrs = dict(item)
    params = attrs.pop("params", None) or []
    children = _render_params(params, indent + 4)
    if tag in ("vehicle", "flow") and attrs.get("edges") and "route" not in attrs:
        children.append(_render("route", {"edges": attrs.pop("edges")}, None, indent + 4))
    if tag in ("vehicle", "flow", "trip", "route"):
        for stop in _as_dicts(attrs.pop("stops", None) or [], "'stops'"):
            children.append(_render_element("stop", stop, indent + 4))
    elif tag == "person":
        plan = []
        for key in item:
            if key == "plan":
                for stage in _as_dicts(attrs.pop(key), "'plan'"):
                    stage = dict(stage)
                    plan.append((stage.pop("type", None), stage))
            elif key in _PLAN_ITEMS or key == "stops":
                plan += [(key.rstrip("s"), stage) for stage in _as_dicts(attrs.pop(key), "'%s'" % key)]
        if not plan:
            raise ValueError("Person '%s' requires a 'plan'." % item["id"])
        for kind, stage in plan:
            if kind not in _PLAN_ITEMS:
                raise ValueError("Each plan item of person '%s' requires a 'type' out of %s." % (
                    item["id"], ", ".join(_PLAN_ITEMS)))
            children.append(_render_element(kind, stage, indent + 4))
    for key, value in attrs.items():
        if isinstance(value, dict) or isinstance(value, (list, tuple)) and any(
                isinstance(v, (dict, list, tuple)) for v in value):
            raise ValueError("Attribute '%s' of %s '%s' cannot be nested." % (key, tag, item.get("id", "")))
    return _render(tag, attrs, children, indent)


def create_route_file(args):
    """
    Create a schema-compliant SUMO .rou.xml file from structured vTypes, routes,
    vehicles, trips, flows and persons, automatically sorted chronologically by depart/begin time.
    """
    output_file = os.path.abspath(args["output_file"])
    os.makedirs(os.path.dirname(output_file), exist_ok=True)

    content = []
    for vt in args.get("vtypes") or []:
        if "id" not in vt:
            raise ValueError("Each vType entry requires an 'id'.")
        content.append(_render_element("vType", vt))
    for rt in args.get("routes") or []:
        if "id" not in rt or "edges" not in rt:
            raise ValueError("Each route entry requires 'id' and 'edges'.")
        content.append(_render_element("route", rt))

    demand_items = []
    for tag, time_attr in (("vehicle", "depart"), ("trip", "depart"), ("flow", "begin"), ("person", "depart")):
        for item in args.get(tag + "s") or []:
            if "id" not in item:
                raise ValueError("Each %s entry requires an 'id'." % tag)
            item = dict(item)
            item.setdefault(time_attr, "0.00")
            demand_items.append((_depart_sort_key(item), tag, item))
    # sorting is stable
    demand_items.sort(key=lambda entry: entry[0])
    content += [_render_element(tag, item) for _, tag, item in demand_items]

    # nothing is written if the input is invalid
    with openz(output_file, "w") as outf:
        sumolib.xml.writeHeader(outf, script="sumo_mcp", root="routes")
        outf.write("".join(content))
        outf.write("</routes>\n")

    return {
        "output_file": args["output_file"],
        "element_counts": _count_route_elements(output_file),
    }


def run_duarouter(args):
    """Compute valid routes (.rou.xml) from trips, flows, or routes using SUMO duarouter."""
    net_file = os.path.abspath(args["net_file"])
    route_files = args["route_files"]
    if isinstance(route_files, (list, tuple)):
        route_files_arg = ",".join(os.path.abspath(p) for p in route_files)
    else:
        route_files_arg = ",".join(os.path.abspath(p.strip()) for p in str(route_files).split(","))

    output_file = os.path.abspath(args["output_file"])
    out_dir = os.path.dirname(output_file)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    cli_args = [
        "-n", net_file,
        "--route-files", route_files_arg,
        "-o", output_file,
    ]
    if args.get("additional_files"):
        add_files = args["additional_files"]
        if isinstance(add_files, (list, tuple)):
            cli_args.extend(["--additional-files", ",".join(os.path.abspath(p) for p in add_files)])
        else:
            cli_args.extend(["--additional-files", os.path.abspath(str(add_files))])
    if args.get("routing_algorithm"):
        cli_args.extend(["--routing-algorithm", str(args["routing_algorithm"])])
    if args.get("begin") is not None:
        cli_args.extend(["-b", str(float(args["begin"]))])
    if args.get("end") is not None:
        cli_args.extend(["-e", str(float(args["end"]))])
    if args.get("ignore_errors"):
        cli_args.append("--ignore-errors")
    if args.get("repair"):
        cli_args.append("--repair")
    if args.get("remove_loops"):
        cli_args.append("--remove-loops")
    if args.get("no_step_log", True):
        cli_args.append("--no-step-log")
    if args.get("seed") is not None:
        cli_args.extend(["--seed", str(int(args["seed"]))])

    extra_args = args.get("extra_args") or []
    cli_args.extend([str(x) for x in extra_args])

    res = run_application_binary("duarouter", cli_args, timeout=180)
    if res["returncode"] != 0:
        raise RuntimeError("duarouter failed (exit %d): %s" % (res["returncode"], res["stderr"]))

    alt_file = None
    for ext in (".xml", ".xml.gz"):
        if output_file.endswith(ext):
            alt_file = output_file[:-len(ext)] + ".alt" + ext
    return {
        "output_file": output_file,
        "alt_output_file": alt_file if alt_file and os.path.isfile(alt_file) else None,
        "element_counts": _count_route_elements(output_file),
        "warnings": res["stderr"] if res["stderr"] else None,
    }
