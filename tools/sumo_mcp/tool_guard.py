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

# @file    tool_guard.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
Runs one SUMO python tool while restricting which programs it may launch.

Several tools accept the path of an executable (on the command line or in a
configuration file). An audit hook checks the program at launch time so that only
SUMO applications and allowlisted tools can be started, however they were named.
This is not a sandbox: the tool can still read and write files.
"""

import os
import runpy
import shutil
import subprocess
import sys
import threading

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(THIS_DIR))

from sumo_mcp.binaries import SUMO_APPLICATIONS  # noqa
from sumo_mcp.binaries import configure_environment  # noqa
from sumo_mcp.binaries import resolve_binary  # noqa
from sumo_mcp.generic import list_tool_scripts  # noqa


def _real(path):
    return os.path.normcase(os.path.realpath(path))


def _install():
    configure_environment()
    binaries = set(_real(p) for p in (resolve_binary(a, required=False) for a in SUMO_APPLICATIONS) if p)
    scripts = set(_real(p) for p in list_tool_scripts().values())
    python = _real(sys.executable)
    guard = _real(os.path.abspath(__file__))

    def as_list(args):
        return [os.fsdecode(args)] if isinstance(args, (str, bytes, os.PathLike)) else [os.fsdecode(a) for a in args]

    def locate(program):
        program = os.fsdecode(program)
        return _real(program if os.path.dirname(program) else (shutil.which(program) or program))

    def check(event, args):
        if event == "subprocess.Popen":
            # on Windows the arguments have already been joined to a string and executable may be None
            program, argv = args[0], args[1]
            if program is None and isinstance(argv, str):
                argv = [a.strip('"') for a in argv.split(" ")] if '"' not in argv else [argv.split('"')[1]]
            argv = as_list(argv)
            target = locate(program if program is not None else argv[0])
            if target in binaries:
                return
            if target == python and len(argv) > 2 and _real(argv[1]) == guard and _real(argv[2]) in scripts:
                return
        elif event in ("os.posix_spawn", "os.exec"):
            if locate(args[0]) in binaries | set([python]) and event == "os.posix_spawn":
                # only reached from subprocess which has been checked above
                return
        elif event not in ("os.system", "os.startfile", "os.startfile/2", "os.spawn"):
            return
        message = "sumo_mcp: launching '%s' is not allowed, only SUMO applications and tools." % (
            args[0] if args else event,)
        if threading.current_thread() is not threading.main_thread():
            # an exception would only end this thread and may leave the tool waiting forever
            sys.stderr.write(message + "\n")
            sys.stderr.flush()
            os._exit(1)
        raise PermissionError(message)

    class GuardedPopen(subprocess.Popen):
        """starts allowlisted python tools through the guard as well"""

        def __init__(self, args, *pargs, **kwargs):
            if not isinstance(args, (str, bytes, os.PathLike)):
                args = as_list(args)
                if args and locate(args[0]) == python:
                    rest = args[2:] if args[1:2] == ["-u"] else args[1:]
                    if rest and _real(rest[0]) in scripts:
                        args = [args[0], guard] + rest
            subprocess_popen.__init__(self, args, *pargs, **kwargs)

    subprocess_popen = subprocess.Popen
    subprocess.Popen = GuardedPopen
    sys.addaudithook(check)
    return scripts


def main():
    script = os.path.abspath(sys.argv[1])
    if _real(script) not in _install():
        sys.exit("sumo_mcp: '%s' is not an allowed tool." % script)
    sys.argv = [script] + sys.argv[2:]
    sys.path[0:1] = []  # drop the directory of the guard
    sys.path.insert(0, os.path.dirname(script))
    sys.path.insert(1, os.path.dirname(THIS_DIR))
    runpy.run_path(script, run_name="__main__")


if __name__ == "__main__":
    main()
