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

# @file    __init__.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
Model Context Protocol (MCP) server package for Eclipse SUMO.

Provides AI assistants and MCP clients with structured tools, resources, and
prompts for network generation/conversion, sumolib topology analysis, demand
modeling, simulation execution, output analytics, and live TraCI control.
"""

from .binaries import configure_environment

configure_environment()
