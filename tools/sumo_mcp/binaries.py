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

# @file    binaries.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
Environment setup, binary discovery, and CLI option introspection for SUMO MCP.
Supports standard installs (SUMO_HOME/bin), wheel installs, custom SUMO_BIN_DIR,
and isolated CMake developer builds (build/src/...).
"""

import contextlib
import os
import shutil
import signal
import subprocess
import sys
import threading
import xml.etree.ElementTree as ET

# Subdirectory layout under <build_dir>/src/ when CMake ISOLATED_BUILD=ON is used
_ISOLATED_SUBDIRS = {
    "sumo": "",
    "sumo-gui": "",
    "netconvert": "",
    "od2trips": "",
    "netgenerate": "netgen",
    "duarouter": "duarouter",
    "jtrrouter": "jtrrouter",
    "dfrouter": "dfrouter",
    "marouter": "marouter",
    "polyconvert": "polyconvert",
    "activitygen": "activitygen",
    "netedit": "netedit",
    "emissionsDrivingCycle": "tools",
    "emissionsMap": "tools",
}

CORE_BINARIES = (
    "sumo",
    "sumo-gui",
    "netconvert",
    "netgenerate",
    "duarouter",
    "jtrrouter",
    "dfrouter",
    "marouter",
    "od2trips",
    "polyconvert",
    "activitygen",
    "netedit",
)

# all applications which may be launched on behalf of a client
SUMO_APPLICATIONS = CORE_BINARIES + ("emissionsMap", "emissionsDrivingCycle")


def _exe_name(name):
    if os.name == "nt" and not name.lower().endswith(".exe"):
        return name + ".exe"
    return name


def _env_var_for_binary(name):
    if name == "sumo-gui":
        return "GUISIM_BINARY"
    return name.upper().replace("-", "_") + "_BINARY"


def get_repo_root():
    """Return the SUMO checkout root inferred from tools/mcp/binaries.py."""
    return os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def configure_environment():
    """Ensure SUMO_HOME, sys.path, and <NAME>_BINARY environment variables are set."""
    repo_root = get_repo_root()
    tools_dir = os.path.join(repo_root, "tools")
    if os.path.isdir(os.path.join(tools_dir, "sumolib")) and tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)

    if "SUMO_HOME" not in os.environ or not os.environ["SUMO_HOME"]:
        if os.path.isdir(os.path.join(repo_root, "data")):
            os.environ["SUMO_HOME"] = repo_root

    # Populate <NAME>_BINARY env vars so sumolib.checkBinary() finds isolated builds
    for name in SUMO_APPLICATIONS:
        env_key = _env_var_for_binary(name)
        existing = os.environ.get(env_key)
        if not existing or not os.path.isfile(existing):
            resolved = resolve_binary(name, required=False)
            if resolved:
                os.environ[env_key] = resolved


def resolve_binary(name, required=True):
    """
    Locate a SUMO executable across environment variables, SUMO_HOME/bin,
    isolated CMake build directories, sumolib.checkBinary, and system PATH.
    """
    exe = _exe_name(name)
    env_key = _env_var_for_binary(name)

    candidates = []
    if env_key in os.environ and os.environ[env_key]:
        candidates.append(os.environ[env_key])

    bin_dir = os.environ.get("SUMO_BIN_DIR")
    if bin_dir:
        candidates.append(os.path.join(bin_dir, exe))
        subdir = _ISOLATED_SUBDIRS.get(name, "")
        if subdir:
            candidates.append(os.path.join(bin_dir, subdir, exe))
        parent = os.path.dirname(os.path.abspath(bin_dir))
        if subdir:
            candidates.append(os.path.join(parent, "src", subdir, exe))

    roots = []
    if os.environ.get("SUMO_HOME"):
        roots.append(os.environ["SUMO_HOME"])
    repo_root = get_repo_root()
    if repo_root not in roots:
        roots.append(repo_root)

    subdir = _ISOLATED_SUBDIRS.get(name, "")
    for root in roots:
        candidates.append(os.path.join(root, "bin", exe))
        for bdir in ("build", "cmake-build-release", "cmake-build-relwithdebinfo", "cmake-build-debug"):
            if subdir:
                candidates.append(os.path.join(root, bdir, "src", subdir, exe))
            candidates.append(os.path.join(root, bdir, "src", exe))
            candidates.append(os.path.join(root, bdir, "bin", exe))

    for path in candidates:
        if path and os.path.isfile(path) and os.access(path, os.X_OK):
            return os.path.abspath(path)

    try:
        import sumolib
        checked = sumolib.checkBinary(name)
        if checked and os.path.isfile(checked) and os.access(checked, os.X_OK):
            return os.path.abspath(checked)
    except Exception:
        pass

    which_path = shutil.which(exe)
    if which_path:
        return os.path.abspath(which_path)

    if required:
        raise FileNotFoundError(
            "SUMO executable '%s' was not found. Build target '%s' with CMake or set %s / SUMO_HOME."
            % (name, name, env_key)
        )
    return None


def get_sumo_version_info():
    """Return SUMO version details and availability of core binaries and Python modules."""
    version_str = "unknown"
    try:
        import sumolib
        version_str = sumolib.version.gitDescribe()
    except Exception:
        sumo_bin = resolve_binary("sumo", required=False)
        if sumo_bin:
            try:
                proc = subprocess.run(
                    [sumo_bin, "--version"],
                    capture_output=True,
                    text=True,
                    timeout=5,
                    check=False,
                )
                first_line = (proc.stdout or proc.stderr).splitlines()
                if first_line:
                    version_str = first_line[0].strip()
            except Exception:
                pass

    binaries_status = {}
    for name in SUMO_APPLICATIONS:
        path = resolve_binary(name, required=False)
        binaries_status[name] = {
            "available": path is not None,
            "path": path,
        }

    modules_status = {}
    for mod in ("sumolib", "traci", "libsumo", "libtraci", "lxml", "pyproj", "rtree", "shapely"):
        try:
            __import__(mod)
            modules_status[mod] = True
        except Exception:
            modules_status[mod] = False

    return {
        "sumo_version": version_str,
        "sumo_home": os.environ.get("SUMO_HOME"),
        "python_executable": sys.executable,
        "python_version": sys.version.split()[0],
        "binaries": binaries_status,
        "python_modules": modules_status,
    }


_RUNNING = set()
_CANCELLED = threading.Event()


class CancelledError(Exception):
    """The client cancelled the request which is currently being processed."""


def check_cancelled():
    """Abort the current request if the client cancelled it."""
    if _CANCELLED.is_set():
        raise CancelledError("Request was cancelled.")


def begin_request():
    _CANCELLED.clear()


def kill_process_group(proc):
    if os.name == "nt":
        proc.kill()
    else:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass


def cancel_request():
    """Stop the current request. May be called from any thread or a signal handler."""
    _CANCELLED.set()
    for proc in list(_RUNNING):
        kill_process_group(proc)


@contextlib.contextmanager
def cancellable(proc):
    """Kill the process (group) if the request is cancelled within this context."""
    _RUNNING.add(proc)
    try:
        # the request may have been cancelled before the process was registered
        check_cancelled()
        yield
    except CancelledError:
        kill_process_group(proc)
        proc.wait()
        raise
    finally:
        _RUNNING.discard(proc)


def run_process(cmd, timeout=120, cwd=None):
    """Run a command without access to the stdin used by MCP, killing its whole process group on timeout."""
    kwargs = {} if os.name == "nt" else {"start_new_session": True}
    proc = subprocess.Popen(
        cmd,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        encoding="utf-8",
        errors="replace",
        cwd=cwd,
        **kwargs
    )
    try:
        with cancellable(proc):
            out, err = proc.communicate(timeout=timeout)
            check_cancelled()
    except BaseException:
        kill_process_group(proc)
        proc.communicate()
        raise
    return {
        "command": cmd,
        "returncode": proc.returncode,
        "stdout": out.strip(),
        "stderr": err.strip(),
    }


def run_application_binary(name, args, timeout=120, cwd=None):
    """Execute one of the SUMO applications and return exit code, stdout, stderr, and command."""
    if name not in SUMO_APPLICATIONS:
        raise ValueError("Unknown SUMO application '%s'. Valid names: %s." % (name, ", ".join(SUMO_APPLICATIONS)))
    binary = resolve_binary(name, required=True)
    return run_process([binary] + [str(a) for a in args], timeout=timeout, cwd=cwd)


def inspect_binary_options(binary_name="sumo", search=None, category=None, limit=50):
    """
    Parse `<binary> --save-template -` XML output to list official CLI options,
    types, defaults, categories, and help descriptions without hallucinating flags.
    """
    res = run_application_binary(binary_name, ["--save-template", "-"], timeout=15)
    if res["returncode"] != 0 or not res["stdout"]:
        raise RuntimeError(
            "Failed to inspect options for '%s': %s" % (binary_name, res["stderr"] or res["stdout"])
        )

    root = ET.fromstring(res["stdout"])
    search_lc = search.lower().strip() if search else None
    cat_lc = category.lower().strip() if category else None

    categories_found = []
    matched = []
    for group in root:
        group_name = group.tag
        categories_found.append(group_name)
        if cat_lc and cat_lc not in group_name.lower():
            continue
        for opt in group:
            opt_name = opt.tag
            opt_type = opt.attrib.get("type", "STR")
            opt_default = opt.attrib.get("value", "")
            opt_help = opt.attrib.get("help", "")
            opt_syn = opt.attrib.get("synonymes", "")
            if search_lc:
                haystack = "%s %s %s %s" % (opt_name, opt_syn, group_name, opt_help)
                if search_lc not in haystack.lower():
                    continue
            matched.append({
                "flag": "--" + opt_name,
                "category": group_name,
                "type": opt_type,
                "default": opt_default,
                "synonyms": opt_syn.split() if opt_syn else [],
                "help": opt_help,
            })

    total_matched = len(matched)
    if limit and limit > 0:
        matched = matched[:limit]

    return {
        "binary": binary_name,
        "categories": categories_found,
        "total_matched": total_matched,
        "returned": len(matched),
        "options": matched,
    }
