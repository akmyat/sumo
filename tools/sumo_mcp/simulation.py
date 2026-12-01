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

# @file    simulation.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
MCP tools for SUMO configuration authoring (.sumocfg), headless batch simulation
execution, and statistical analysis of tripinfo and edgedata XML outputs.
"""

from collections import defaultdict
import csv
import glob
import io
import math
import os
import shutil
import tempfile
import time
import xml.etree.ElementTree as ET
from xml.sax.saxutils import quoteattr

from .binaries import configure_environment
from .binaries import run_application_binary

configure_environment()

import sumolib  # noqa
from sumolib.miscutils import openz  # noqa


def _percentile(sorted_vals, pct):
    if not sorted_vals:
        return 0.0
    if len(sorted_vals) == 1:
        return float(sorted_vals[0])
    rank = (pct / 100.0) * (len(sorted_vals) - 1)
    low = int(math.floor(rank))
    high = int(math.ceil(rank))
    if low == high:
        return float(sorted_vals[low])
    weight = rank - low
    return float(sorted_vals[low] * (1.0 - weight) + sorted_vals[high] * weight)


def _summarize_series(values):
    if not values:
        return None
    s = sorted(values)
    n = len(s)
    mean = sum(s) / float(n)
    variance = sum((x - mean) ** 2 for x in s) / float(n)
    return {
        "count": n,
        "mean": round(mean, 3),
        "std": round(math.sqrt(variance), 3),
        "min": round(s[0], 3),
        "p50": round(_percentile(s, 50), 3),
        "p95": round(_percentile(s, 95), 3),
        "max": round(s[-1], 3),
    }


def _rel_or_abs(target_path, base_dir):
    abs_target = os.path.abspath(target_path)
    try:
        rel = os.path.relpath(abs_target, base_dir)
        if not rel.startswith(".."):
            return rel
    except ValueError:
        pass
    return abs_target


def create_sumo_config(args):
    """Create a schema-compliant SUMO .sumocfg configuration XML file."""
    output_file = os.path.abspath(args["output_file"])
    cfg_dir = os.path.dirname(output_file)
    if cfg_dir:
        os.makedirs(cfg_dir, exist_ok=True)

    net_file = _rel_or_abs(args["net_file"], cfg_dir)

    route_files = args.get("route_files")
    route_str = None
    if route_files:
        if isinstance(route_files, (list, tuple)):
            route_str = ",".join(_rel_or_abs(p, cfg_dir) for p in route_files)
        else:
            route_str = ",".join(_rel_or_abs(p.strip(), cfg_dir) for p in str(route_files).split(","))

    additional_files = args.get("additional_files")
    add_str = None
    if additional_files:
        if isinstance(additional_files, (list, tuple)):
            add_str = ",".join(_rel_or_abs(p, cfg_dir) for p in additional_files)
        else:
            add_str = ",".join(_rel_or_abs(p.strip(), cfg_dir) for p in str(additional_files).split(","))

    with open(output_file, "w", encoding="utf-8") as outf:
        sumolib.xml.writeHeader(
            outf,
            script="sumo_mcp",
            root="sumoConfiguration",
            schemaPath="sumoConfiguration.xsd",
        )
        outf.write("    <input>\n")
        outf.write("        <net-file value=%s/>\n" % quoteattr(net_file))
        if route_str:
            outf.write("        <route-files value=%s/>\n" % quoteattr(route_str))
        if add_str:
            outf.write("        <additional-files value=%s/>\n" % quoteattr(add_str))
        outf.write("    </input>\n")

        begin = args.get("begin")
        end = args.get("end")
        step_length = args.get("step_length")
        if begin is not None or end is not None or step_length is not None:
            outf.write("    <time>\n")
            if begin is not None:
                outf.write("        <begin value=%s/>\n" % quoteattr(str(begin)))
            if end is not None:
                outf.write("        <end value=%s/>\n" % quoteattr(str(end)))
            if step_length is not None:
                outf.write("        <step-length value=%s/>\n" % quoteattr(str(step_length)))
            outf.write("    </time>\n")

        outputs = []
        for arg_key, xml_tag in (
            ("tripinfo_output", "tripinfo-output"),
            ("summary_output", "summary-output"),
            ("statistic_output", "statistic-output"),
            ("fcd_output", "fcd-output"),
            ("edgedata_output", "edgedata-output"),
            ("queue_output", "queue-output"),
            ("emission_output", "emission-output"),
        ):
            val = args.get(arg_key)
            if val:
                outputs.append((xml_tag, _rel_or_abs(val, cfg_dir)))

        if outputs:
            outf.write("    <output>\n")
            for xml_tag, val in outputs:
                outf.write("        <%s value=%s/>\n" % (xml_tag, quoteattr(val)))
            outf.write("    </output>\n")

        if args.get("time_to_teleport") is not None or args.get("seed") is not None:
            if args.get("time_to_teleport") is not None:
                outf.write("    <processing>\n")
                outf.write("        <time-to-teleport value=%s/>\n" % quoteattr(str(args["time_to_teleport"])))
                outf.write("    </processing>\n")
            if args.get("seed") is not None:
                outf.write("    <random_number>\n")
                outf.write("        <seed value=%s/>\n" % quoteattr(str(int(args["seed"]))))
                outf.write("    </random_number>\n")

        outf.write("</sumoConfiguration>\n")

    return {
        "config_file": args["output_file"],
        "net_file": args["net_file"],
    }


def _parse_statistic_xml(stat_file):
    if not stat_file or not os.path.isfile(stat_file):
        return None
    with openz(stat_file, "rb") as stream:
        root = ET.parse(stream).getroot()
    result = {}
    for child in root:
        attrs = {}
        for k, v in child.attrib.items():
            try:
                attrs[k] = int(v)
            except ValueError:
                try:
                    attrs[k] = float(v)
                except ValueError:
                    attrs[k] = v
        result[child.tag] = attrs
    return result


def _effective_output_options(cli_args, tmp_dir):
    """Let sumo resolve its configuration and return the statistic output (absolute path or None) and the prefix."""
    cfg = os.path.join(tmp_dir, "effective.sumocfg")
    res = run_application_binary("sumo", cli_args + ["--save-configuration", cfg], timeout=60)
    if res["returncode"] != 0 or not os.path.isfile(cfg):
        raise RuntimeError("sumo simulation failed (exit %d): %s" % (res["returncode"], res["stderr"]))
    values = {elem.tag: elem.get("value") for elem in ET.parse(cfg).getroot().iter() if elem.get("value")}
    os.remove(cfg)
    stat = values.get("statistic-output")
    if stat is not None:
        # paths in the saved configuration are relative to that file
        stat = os.path.abspath(os.path.join(tmp_dir, stat))
    return stat, values.get("output-prefix", ""), values.get("output-suffix", "")


def _locate_output(path, prefix, suffix, start):
    """Return the file which sumo has written for the given output path since the start time."""
    path = os.path.abspath(path)
    if not prefix and not suffix:
        return path
    head, tail = os.path.split(path)
    parts = [glob.escape(p) for p in prefix.split("TIME", 1)]
    pattern = os.path.join(glob.escape(head), "*".join(parts) + glob.escape(tail))
    if suffix:
        # the suffix is inserted somewhere in front of the (possibly double) extension
        stem = tail.split(".")[0]
        pattern = os.path.join(glob.escape(head), "*".join(parts) + glob.escape(stem) + "*")
    found = [p for p in glob.glob(pattern) if os.path.getmtime(p) >= start - 2]
    return max(found, key=os.path.getmtime) if found else path


def run_simulation(args):
    """Run a headless SUMO simulation and return structured performance, safety, and trip statistics."""
    config_file = args.get("config_file")
    net_file = args.get("net_file")
    if not config_file and not net_file:
        raise ValueError("Provide either 'config_file' (.sumocfg) or 'net_file'.")

    cli_args = ["--no-step-log", "--duration-log.statistics"]
    if config_file:
        cli_args.extend(["-c", os.path.abspath(config_file)])
    else:
        cli_args.extend(["-n", os.path.abspath(net_file)])
        route_files = args.get("route_files")
        if route_files:
            if isinstance(route_files, (list, tuple)):
                cli_args.extend(["-r", ",".join(os.path.abspath(p) for p in route_files)])
            else:
                cli_args.extend(["-r", ",".join(os.path.abspath(p.strip()) for p in str(route_files).split(","))])
        additional_files = args.get("additional_files")
        if additional_files:
            if isinstance(additional_files, (list, tuple)):
                cli_args.extend(["-a", ",".join(os.path.abspath(p) for p in additional_files)])
            else:
                cli_args.extend(["-a", ",".join(os.path.abspath(p.strip()) for p in str(additional_files).split(","))])

    if args.get("begin") is not None:
        cli_args.extend(["-b", str(float(args["begin"]))])
    if args.get("end") is not None:
        cli_args.extend(["-e", str(float(args["end"]))])
    if args.get("step_length") is not None:
        cli_args.extend(["--step-length", str(float(args["step_length"]))])
    if args.get("seed") is not None:
        cli_args.extend(["--seed", str(int(args["seed"]))])
    if args.get("mesosim"):
        cli_args.append("--mesosim")

    output_files = {}
    for arg_key, flag in (
        ("tripinfo_output", "--tripinfo-output"),
        ("summary_output", "--summary-output"),
        ("statistic_output", "--statistic-output"),
        ("fcd_output", "--fcd-output"),
        ("edgedata_output", "--edgedata-output"),
        ("queue_output", "--queue-output"),
        ("emission_output", "--emission-output"),
    ):
        val = args.get(arg_key)
        if val:
            abs_out = os.path.abspath(val)
            out_dir = os.path.dirname(abs_out)
            if out_dir:
                os.makedirs(out_dir, exist_ok=True)
            cli_args.extend([flag, abs_out])
            output_files[arg_key] = abs_out

    extra_args = [str(x) for x in args.get("extra_args") or []]
    cli_args.extend(extra_args)
    timeout_s = int(args.get("timeout_seconds", 300))

    option_names = set(x.split("=", 1)[0].lstrip("-") for x in extra_args if x.startswith("-"))
    if option_names & set(("save-configuration", "save-config", "C", "save-template", "save-schema",
                           "help", "?", "version", "V")):
        # sumo exits without running a simulation
        res = run_application_binary("sumo", cli_args, timeout=timeout_s)
        if res["returncode"] != 0:
            raise RuntimeError("sumo failed (exit %d): %s" % (res["returncode"], res["stderr"]))
        return {
            "returncode": res["returncode"],
            "command": res["command"],
            "output_files": {},
            "statistics": None,
            "stdout": res["stdout"],
            "warnings": res["stderr"] if res["stderr"] else None,
        }

    tmp_dir = tempfile.mkdtemp(prefix="sumo_mcp_")
    try:
        # do not replace a statistic output requested by the configuration
        stat_path, prefix, suffix = _effective_output_options(cli_args, tmp_dir)
        if stat_path is None:
            stat_path = os.path.join(tmp_dir, "stats.xml")
            os.makedirs(os.path.dirname(os.path.join(tmp_dir, prefix + "stats.xml")), exist_ok=True)
            cli_args.extend(["--statistic-output", stat_path])
        start = time.time()
        res = run_application_binary("sumo", cli_args, timeout=timeout_s)
        if res["returncode"] != 0:
            raise RuntimeError("sumo simulation failed (exit %d): %s" % (res["returncode"], res["stderr"]))
        output_files = {k: _locate_output(v, prefix, suffix, start) for k, v in output_files.items()}
        try:
            stats = _parse_statistic_xml(_locate_output(stat_path, prefix, suffix, start))
        except ET.ParseError:
            # tabular output formats
            stats = None
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)

    return {
        "returncode": res["returncode"],
        "command": res["command"],
        "output_files": output_files,
        "statistics": stats,
        "warnings": res["stderr"] if res["stderr"] else None,
    }


def _parse_transportable(elem):
    """Return plan stage names and attributes of a personinfo or containerinfo element."""
    stages = [child.tag for child in elem if child.tag in ("walk", "ride", "transport", "tranship", "stop", "access")]
    values = {}
    for attr in ("duration", "waitingTime", "timeLoss", "traveltime"):
        try:
            values[attr] = float(elem.attrib[attr])
        except (KeyError, ValueError):
            pass
    # older versions do not write a total duration
    finished = values.get("duration", 0.0) >= 0 and all(
        float(child.attrib.get("arrival", 0.0)) >= 0 for child in elem)
    return finished, values, stages


def _summarize_transportables(infos):
    if not infos:
        return None
    series = defaultdict(list)
    stages = defaultdict(int)
    for finished, values, stage_names in infos:
        for name in stage_names:
            stages[name] += 1
        if finished:
            for key, value in values.items():
                if value >= 0:
                    series[key].append(value)
    return {
        "completed": sum(1 for info in infos if info[0]),
        "unfinished": sum(1 for info in infos if not info[0]),
        "stages": dict(sorted(stages.items())),
        "distributions": {
            name: _summarize_series(series[key])
            for key, name in (("duration", "duration_s"), ("waitingTime", "waiting_time_s"),
                              ("timeLoss", "time_loss_s"), ("traveltime", "travel_time_s")) if series[key]
        },
    }


def _iter_elements(path, tags):
    """Yield the elements of a SUMO output. Rows of tabular (csv) output are converted to elements."""
    with openz(path, "rb") as stream:
        if not path.lower().endswith((".csv", ".csv.gz")):
            for _event, elem in ET.iterparse(stream, events=("end",)):
                yield elem
            return
        text = io.TextIOWrapper(stream, encoding="utf-8", newline="")
        header = text.readline().rstrip("\r\n")
        delimiter = next((d for d in ";,\t|" if d in header), ";")
        columns = next(csv.reader([header], delimiter=delimiter), [])
        tag = next((tg for tg in tags if tg + "_id" in columns), None)
        if tag is None:
            if "id" not in columns:
                raise ValueError("'%s' has no column '%s_id' or 'id'." % (path, tags[0]))
            tag = tags[0]
        names = [col[len(tag) + 1:] if col.startswith(tag + "_") else col for col in columns]
        interval = None
        for row in csv.reader(text, delimiter=delimiter):
            if len(row) != len(columns):
                raise ValueError("'%s' has a row with %d instead of %d columns." % (path, len(row), len(columns)))
            current = [value for name, value in zip(columns, row) if name.startswith("interval_")]
            if interval is not None and current != interval:
                yield ET.Element("interval")
            interval = current
            if row[names.index("id")]:
                yield ET.Element(tag, {name: value for name, value in zip(names, row) if value})
        if interval:
            yield ET.Element("interval")


def analyze_tripinfo(args):
    """Compute statistical distributions and vType breakdowns from a SUMO tripinfo XML file."""
    tripinfo_file = os.path.abspath(args["tripinfo_file"])
    if not os.path.isfile(tripinfo_file):
        raise FileNotFoundError("Tripinfo file does not exist: %s" % tripinfo_file)

    metrics = defaultdict(list)
    by_vtype = defaultdict(lambda: defaultdict(list))
    emissions_totals = defaultdict(float)
    vaporized = defaultdict(int)
    trip_count = 0
    unfinished_count = 0
    transportables = {"personinfo": [], "containerinfo": []}

    for elem in _iter_elements(tripinfo_file, ("tripinfo", "personinfo")):
        if elem.tag in transportables:
            transportables[elem.tag].append(_parse_transportable(elem))
            elem.clear()
        elif elem.tag == "tripinfo":
            for child in elem:
                if child.tag == "emissions":
                    for ek, ev in child.attrib.items():
                        try:
                            emissions_totals[ek] += float(ev)
                        except ValueError:
                            pass
            # vehicles still running, not inserted or removed before their destination do not count as completed
            reason = elem.attrib.get("vaporized", "")
            if reason and reason != "end":
                vaporized[reason] += 1
            elif reason == "end" or float(elem.attrib.get("arrival", 0.0)) < 0:
                unfinished_count += 1
            if reason or float(elem.attrib.get("arrival", 0.0)) < 0:
                elem.clear()
                continue
            trip_count += 1
            vtype = elem.attrib.get("vType", "DEFAULT_VEHTYPE")
            dur = float(elem.attrib.get("duration", 0.0))
            rlen = float(elem.attrib.get("routeLength", 0.0))
            wait = float(elem.attrib.get("waitingTime", 0.0))
            tloss = float(elem.attrib.get("timeLoss", 0.0))
            ddelay = float(elem.attrib.get("departDelay", 0.0))
            speed = (rlen / dur) if dur > 0 else 0.0

            metrics["duration_s"].append(dur)
            metrics["route_length_m"].append(rlen)
            metrics["waiting_time_s"].append(wait)
            metrics["time_loss_s"].append(tloss)
            metrics["depart_delay_s"].append(ddelay)
            metrics["mean_speed_mps"].append(speed)

            by_vtype[vtype]["duration_s"].append(dur)
            by_vtype[vtype]["time_loss_s"].append(tloss)
            by_vtype[vtype]["waiting_time_s"].append(wait)
            elem.clear()

    vtype_summary = {}
    for vt, vt_data in sorted(by_vtype.items()):
        n = len(vt_data["duration_s"])
        vtype_summary[vt] = {
            "count": n,
            "mean_duration_s": round(sum(vt_data["duration_s"]) / n, 3) if n else 0.0,
            "mean_waiting_time_s": round(sum(vt_data["waiting_time_s"]) / n, 3) if n else 0.0,
            "mean_time_loss_s": round(sum(vt_data["time_loss_s"]) / n, 3) if n else 0.0,
        }

    return {
        "tripinfo_file": args["tripinfo_file"],
        "completed_trips": trip_count,
        "unfinished_trips": unfinished_count,
        "vaporized_trips": dict(sorted(vaporized.items())),
        "persons": _summarize_transportables(transportables["personinfo"]),
        "containers": _summarize_transportables(transportables["containerinfo"]),
        "distributions": {
            key: _summarize_series(vals)
            for key, vals in metrics.items()
        },
        "by_vtype": vtype_summary,
        "emissions_totals": {k: round(v, 3) for k, v in sorted(emissions_totals.items())}
        if emissions_totals else None,
    }


def analyze_edgedata(args):
    """Parse SUMO edgedata/lanedata XML output and rank top bottleneck edges."""
    edgedata_file = os.path.abspath(args["edgedata_file"])
    if not os.path.isfile(edgedata_file):
        raise FileNotFoundError("Edgedata file does not exist: %s" % edgedata_file)

    sort_by = args.get("sort_by", "waitingTime")
    top_n = int(args.get("top_n", 20))

    edge_accum = defaultdict(lambda: {
        "intervals": 0,
        "sampledSeconds": 0.0,
        "waitingTime": 0.0,
        "timeLoss": 0.0,
        "entered": 0,
        "left": 0,
        "speed_weighted": 0.0,
        "speed_weight": 0.0,
        "density_max": 0.0,
        "occupancy_max": 0.0,
    })
    interval_count = 0

    for elem in _iter_elements(edgedata_file, ("edge",)):
        if elem.tag == "interval":
            interval_count += 1
            elem.clear()
        elif elem.tag == "edge":
            eid = elem.attrib.get("id")
            if eid:
                rec = edge_accum[eid]
                rec["intervals"] += 1
                rec["sampledSeconds"] += float(elem.attrib.get("sampledSeconds", 0.0))
                rec["waitingTime"] += float(elem.attrib.get("waitingTime", 0.0))
                rec["timeLoss"] += float(elem.attrib.get("timeLoss", 0.0))
                rec["entered"] += int(float(elem.attrib.get("entered", 0)))
                rec["left"] += int(float(elem.attrib.get("left", 0)))
                if "speed" in elem.attrib:
                    # intervals contribute by the time which vehicles spent on the edge
                    weight = float(elem.attrib.get("sampledSeconds", 0.0))
                    rec["speed_weighted"] += float(elem.attrib["speed"]) * weight
                    rec["speed_weight"] += weight
                if "density" in elem.attrib:
                    rec["density_max"] = max(rec["density_max"], float(elem.attrib["density"]))
                if "occupancy" in elem.attrib:
                    rec["occupancy_max"] = max(rec["occupancy_max"], float(elem.attrib["occupancy"]))
            elem.clear()

    rows = []
    for eid, rec in edge_accum.items():
        mean_speed = (rec["speed_weighted"] / rec["speed_weight"]) if rec["speed_weight"] > 0 else None
        rows.append({
            "edge_id": eid,
            "sampledSeconds": round(rec["sampledSeconds"], 2),
            "waitingTime": round(rec["waitingTime"], 2),
            "timeLoss": round(rec["timeLoss"], 2),
            "entered": rec["entered"],
            "left": rec["left"],
            "mean_speed_mps": round(mean_speed, 2) if mean_speed is not None else None,
            "max_density": round(rec["density_max"], 2),
            "max_occupancy": round(rec["occupancy_max"], 2),
        })

    if sort_by == "lowest_speed":
        rows = [r for r in rows if r["mean_speed_mps"] is not None and r["sampledSeconds"] > 0]
        rows.sort(key=lambda r: r["mean_speed_mps"])
    else:
        key_map = {
            "waitingTime": "waitingTime",
            "timeLoss": "timeLoss",
            "density": "max_density",
            "occupancy": "max_occupancy",
            "entered": "entered",
            "sampledSeconds": "sampledSeconds",
        }
        skey = key_map.get(sort_by, "waitingTime")
        rows.sort(key=lambda r: r.get(skey, 0.0), reverse=True)

    return {
        "edgedata_file": args["edgedata_file"],
        "intervals_parsed": interval_count,
        "edges_with_data": len(edge_accum),
        "sorted_by": sort_by,
        "top_edges": rows[:top_n] if top_n > 0 else rows,
    }
