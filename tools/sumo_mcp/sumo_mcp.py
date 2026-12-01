#!/usr/bin/env python3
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

# @file    sumo_mcp.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
CLI entry point for the Eclipse SUMO Model Context Protocol (MCP) server.

Usage:
  # Start MCP server over stdio (for Antigravity, Claude Desktop, Cursor, etc.):
  python3 tools/sumo_mcp/sumo_mcp.py

  # Verify SUMO environment and registered MCP tools:
  python3 tools/sumo_mcp/sumo_mcp.py --check
  python3 tools/sumo_mcp/sumo_mcp.py --list-tools

  # Replay JSON-RPC 2.0 requests from a file (used by automated tests):
  python3 tools/sumo_mcp/sumo_mcp.py --input-file requests.jsonl
"""

import argparse
import io
import json
import os
import sys

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
TOOLS_DIR = os.path.dirname(THIS_DIR)
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from sumo_mcp.binaries import get_sumo_version_info  # noqa
from sumo_mcp.server import create_server  # noqa


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Eclipse SUMO Model Context Protocol (MCP) Server (stdio JSON-RPC 2.0)."
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Print SUMO environment status and tool count as JSON and exit.",
    )
    parser.add_argument(
        "--list-tools",
        action="store_true",
        help="Print all registered MCP tool names and descriptions as JSON and exit.",
    )
    parser.add_argument(
        "--input-file",
        help="Read JSON-RPC 2.0 messages from FILE instead of stdin and write responses to stdout.",
    )
    return parser.parse_args(argv)


def main(argv=None):
    options = parse_args(argv)
    server = create_server()

    if options.check:
        info = get_sumo_version_info()
        info["server_name"] = server.name
        info["tool_count"] = len(server.list_tool_definitions())
        print(json.dumps(info, indent=2))
        return 0

    if options.list_tools:
        summary = [
            {"name": t["name"], "description": t["description"]}
            for t in server.list_tool_definitions()
        ]
        print(json.dumps({"tool_count": len(summary), "tools": summary}, indent=2))
        return 0

    if options.input_file:
        with open(options.input_file, "rb") as in_f:
            out_buf = io.BytesIO()
            server.serve_streams(in_f, out_buf)
            sys.stdout.write(out_buf.getvalue().decode("utf-8"))
        return 0

    server.serve_stdio()
    return 0


if __name__ == "__main__":
    sys.exit(main())
