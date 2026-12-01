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

# @file    generic.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
Generic MCP tools giving access to every SUMO application and to the python tools
below SUMO_HOME/tools which do not have a dedicated MCP tool.
"""

import difflib
import os
import sys

from .binaries import SUMO_APPLICATIONS
from .binaries import configure_environment
from .binaries import get_repo_root
from .binaries import run_application_binary
from .binaries import run_process

MAX_OUTPUT_CHARS = 20000

# subdirectories of tools containing user facing scripts ("" is tools itself)
_TOOL_DIRS = ("", "assign", "detector", "district", "drt", "emissions", "import", "net", "output", "route",
              "shapes", "tls", "trigger", "turn-defs", "visualization", "xml")
# scripts which execute code or modules given by the caller, call a shell, or need a browser
_TOOL_EXCLUDES = frozenset((
    "assign/costFunctionChecker.py",
    "extractTest.py",
    "net/prepareVISUM.py",
    "osmWebWizard.py",
    "xml/xml2protobuf.py",
))


def list_tool_scripts():
    """Return a dict of allowed script names (relative to tools) to absolute paths."""
    tools_dir = os.path.join(get_repo_root(), "tools")
    result = {}
    for sub in _TOOL_DIRS:
        for base, _dirs, files in os.walk(os.path.join(tools_dir, sub)):
            for f in files:
                path = os.path.join(base, f)
                name = os.path.relpath(path, tools_dir).replace(os.sep, "/")
                if f.endswith(".py") and f != "__init__.py" and name not in _TOOL_EXCLUDES:
                    result[name] = path
            if not sub:
                _dirs[:] = []
    return result


def _truncate(text):
    if len(text) <= MAX_OUTPUT_CHARS:
        return text
    return "[%d characters omitted]\n%s" % (len(text) - MAX_OUTPUT_CHARS, text[-MAX_OUTPUT_CHARS:])


def _working_dir(args):
    cwd = os.path.abspath(args.get("cwd") or os.getcwd())
    if not os.path.isdir(cwd):
        raise ValueError("Working directory does not exist: %s" % cwd)
    return cwd


def _report(name, res, cwd):
    if res["returncode"] != 0:
        raise RuntimeError("%s failed (exit %d): %s" % (
            name, res["returncode"], _truncate("\n".join(x for x in (res["stderr"], res["stdout"]) if x))))
    return {
        "command": res["command"],
        "cwd": cwd,
        "returncode": res["returncode"],
        "stdout": _truncate(res["stdout"]),
        "stderr": _truncate(res["stderr"]),
    }


def run_application(args):
    """Run any SUMO application with the given command line arguments."""
    name = args["application"]
    cwd = _working_dir(args)
    if name not in SUMO_APPLICATIONS:
        raise ValueError("Unknown application '%s'." % name)
    res = run_application_binary(name, args.get("args") or [], timeout=args.get("timeout_seconds", 300), cwd=cwd)
    return _report(name, res, cwd)


def run_tool(args):
    """Run an allowed python tool or list the allowed tools if no script is given."""
    scripts = list_tool_scripts()
    name = args.get("script")
    if not name:
        search = (args.get("search") or "").lower()
        names = sorted(n for n in scripts if search in n.lower())
        return {"count": len(names), "scripts": names}
    name = name.replace("\\", "/")
    if name not in scripts:
        close = difflib.get_close_matches(name, scripts, n=5, cutoff=0.5)
        raise ValueError("'%s' is not an allowed tool.%s" % (
            name, " Did you mean: %s?" % ", ".join(close) if close else ""))
    configure_environment()
    cwd = _working_dir(args)
    guard = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tool_guard.py")
    cmd = [sys.executable, guard, scripts[name]] + [str(a) for a in args.get("args") or []]
    return _report(name, run_process(cmd, timeout=args.get("timeout_seconds", 300), cwd=cwd), cwd)
