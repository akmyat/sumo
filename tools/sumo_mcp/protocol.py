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

# @file    protocol.py
# @author  Aung Kaung Myat
# @date    2026-11-30

"""
Pure-Python Model Context Protocol (MCP) JSON-RPC 2.0 server transport and router.

Supports:
- Newline-delimited JSON-RPC 2.0 over stdio (MCP 2024-11-05 / 2025-03-26 / 2025-06-18)
- Content-Length framed JSON-RPC 2.0 (auto-detected per stream for legacy harnesses)
- Tools (tools/list, tools/call) with JSON Schema validation and annotations
- Resources & Resource Templates (resources/list, resources/templates/list, resources/read)
- Prompts (prompts/list, prompts/get)
- Requests which may take long run in order on a worker thread, so ping and notifications/cancelled are
  handled immediately
- Stdout protection: redirects any stray print() inside tool handlers to stderr
"""

import contextlib
import difflib
import json
import math
import queue
import re
import signal
import sys
import threading
import traceback

SUPPORTED_PROTOCOL_VERSIONS = (
    "2025-06-18",
    "2025-03-26",
    "2024-11-05",
)
DEFAULT_PROTOCOL_VERSION = "2024-11-05"

PARSE_ERROR = -32700
INVALID_REQUEST = -32600
METHOD_NOT_FOUND = -32601
INVALID_PARAMS = -32602
INTERNAL_ERROR = -32603


class MCPToolError(Exception):
    """Domain error raised by a tool handler to report actionable user feedback."""


class MCPInvalidParamsError(Exception):
    """Raised when JSON-RPC method parameters or tool names are invalid."""


_JSON_TYPES = {
    "object": lambda v: isinstance(v, dict),
    "array": lambda v: isinstance(v, (list, tuple)),
    "string": lambda v: isinstance(v, str),
    "boolean": lambda v: isinstance(v, bool),
    "number": lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v),
    "integer": lambda v: not isinstance(v, bool) and (isinstance(v, int) or isinstance(v, float) and v.is_integer()),
}


def _find_schema_error(value, schema, path):
    """Return a description of the first violation of the (subset of) JSON schema used by the tools or None."""
    if "oneOf" in schema:
        if not any(_find_schema_error(value, option, path) is None for option in schema["oneOf"]):
            kinds = " or ".join(option.get("type", "value") for option in schema["oneOf"])
            return "Argument '%s' must be %s." % (path, kinds)
        return None
    kind = schema.get("type")
    if kind and not _JSON_TYPES[kind](value):
        return "Argument '%s' must be of type %s, got %s." % (path, kind, json.dumps(value)[:80])
    if "enum" in schema and value not in schema["enum"]:
        return "Argument '%s' must be one of %s, got %s." % (
            path, ", ".join(json.dumps(e) for e in schema["enum"]), json.dumps(value)[:80])
    if kind == "array" and "items" in schema:
        for idx, item in enumerate(value):
            error = _find_schema_error(item, schema["items"], "%s[%d]" % (path, idx))
            if error:
                return error
    return None


def validate_arguments(tool_name, arguments, schema):
    """
    Check arguments against the input schema of a tool and return them without null values
    (a null for an optional argument means that it is not given).
    """
    properties = schema.get("properties", {})
    for key in schema.get("required", []):
        if arguments.get(key) is None:
            raise MCPToolError("Missing required argument '%s' for tool '%s'." % (key, tool_name))
    result = {}
    for key, value in arguments.items():
        if key not in properties:
            close = difflib.get_close_matches(key, properties, n=1)
            raise MCPToolError("Unknown argument '%s' for tool '%s'.%s" % (
                key, tool_name, " Did you mean '%s'?" % close[0] if close else ""))
        if value is None:
            continue
        error = _find_schema_error(value, properties[key], key)
        if error:
            raise MCPToolError(error)
        result[key] = value
    return result


class MCPServer:
    """Lightweight, zero-dependency Model Context Protocol server."""

    def __init__(self, name="sumo-mcp", version="1.0.0", instructions=""):
        self.name = name
        self.version = version
        self.instructions = instructions
        self._tools = {}
        self._resources = {}
        self._resource_templates = []
        self._prompts = {}
        self._initialized = False
        self._shutdown = lambda: None
        self._begin_hook = lambda: None
        self._cancel_hook = lambda: None

    def set_cancel_hooks(self, begin, cancel):
        """Set the functions called before each request on the worker thread and to abort the current one."""
        self._begin_hook = begin
        self._cancel_hook = cancel

    def add_tool(self, name, description, input_schema, handler, annotations=None):
        """Register an MCP tool definition and callable handler(arguments_dict)."""
        tool_def = {
            "name": name,
            "description": description,
            "inputSchema": input_schema,
        }
        if annotations:
            tool_def["annotations"] = annotations
        self._tools[name] = {
            "definition": tool_def,
            "handler": handler,
        }

    def add_resource(self, uri, name, description, reader, mime_type="application/json"):
        """Register a static MCP resource."""
        self._resources[uri] = {
            "definition": {
                "uri": uri,
                "name": name,
                "description": description,
                "mimeType": mime_type,
            },
            "reader": reader,
        }

    def add_resource_template(self, uri_template, name, description, pattern, reader,
                              mime_type="application/json"):
        """Register a parameterized URI template resource."""
        self._resource_templates.append({
            "definition": {
                "uriTemplate": uri_template,
                "name": name,
                "description": description,
                "mimeType": mime_type,
            },
            "regex": re.compile(pattern),
            "reader": reader,
        })

    def add_prompt(self, name, description, arguments, renderer):
        """Register a reusable MCP workflow prompt."""
        self._prompts[name] = {
            "definition": {
                "name": name,
                "description": description,
                "arguments": arguments or [],
            },
            "renderer": renderer,
        }

    def list_tool_definitions(self):
        """Return registered MCP tool definitions in registration order."""
        return [entry["definition"] for entry in self._tools.values()]

    def call_tool_direct(self, name, arguments=None):
        """Invoke a registered tool directly in Python (useful for testing)."""
        if name not in self._tools:
            raise MCPInvalidParamsError("Unknown tool: '%s'" % name)
        args = arguments if arguments is not None else {}
        if not isinstance(args, dict):
            raise MCPInvalidParamsError("Tool 'arguments' must be a JSON object.")
        schema = self._tools[name]["definition"].get("inputSchema", {})
        args = validate_arguments(name, args, schema)
        with contextlib.redirect_stdout(sys.stderr):
            return self._tools[name]["handler"](args)

    def _format_tool_result(self, payload, is_error=False):
        if isinstance(payload, str):
            text = payload
        else:
            text = json.dumps(payload, indent=2, ensure_ascii=True)
        result = {
            "content": [
                {
                    "type": "text",
                    "text": text,
                }
            ],
            "isError": bool(is_error),
        }
        return result

    def _handle_initialize(self, params):
        params = params or {}
        requested = params.get("protocolVersion", DEFAULT_PROTOCOL_VERSION)
        negotiated = requested if requested in SUPPORTED_PROTOCOL_VERSIONS else SUPPORTED_PROTOCOL_VERSIONS[0]
        self._initialized = True
        response = {
            "protocolVersion": negotiated,
            "capabilities": {
                "tools": {"listChanged": False},
                "resources": {"subscribe": False, "listChanged": False},
                "prompts": {"listChanged": False},
            },
            "serverInfo": {
                "name": self.name,
                "version": self.version,
            },
        }
        if self.instructions:
            response["instructions"] = self.instructions
        return response

    def _handle_tools_list(self, _params):
        return {"tools": self.list_tool_definitions()}

    def _handle_tools_call(self, params):
        if not isinstance(params, dict) or "name" not in params:
            raise MCPInvalidParamsError("tools/call requires 'name' in params.")
        name = params["name"]
        if not isinstance(name, str):
            raise MCPInvalidParamsError("Tool 'name' must be a string.")
        arguments = params.get("arguments")
        if arguments is None:
            arguments = {}
        if name not in self._tools:
            raise MCPInvalidParamsError("Unknown tool: '%s'" % name)
        if not isinstance(arguments, dict):
            raise MCPInvalidParamsError("Tool 'arguments' must be an object.")

        schema = self._tools[name]["definition"].get("inputSchema", {})
        try:
            arguments = validate_arguments(name, arguments, schema)
            with contextlib.redirect_stdout(sys.stderr):
                output = self._tools[name]["handler"](arguments)
            return self._format_tool_result(output, is_error=False)
        except Exception as exc:
            return self._format_tool_result(
                {
                    "error": str(exc),
                    "error_type": exc.__class__.__name__,
                },
                is_error=True,
            )

    def _handle_resources_list(self, _params):
        return {"resources": [entry["definition"] for entry in self._resources.values()]}

    def _handle_resource_templates_list(self, _params):
        return {"resourceTemplates": [entry["definition"] for entry in self._resource_templates]}

    def _handle_resources_read(self, params):
        if not isinstance(params, dict) or "uri" not in params:
            raise MCPInvalidParamsError("resources/read requires 'uri' in params.")
        uri = params["uri"]
        if not isinstance(uri, str):
            raise MCPInvalidParamsError("Resource 'uri' must be a string.")
        if uri in self._resources:
            entry = self._resources[uri]
            mime_type = entry["definition"]["mimeType"]
            with contextlib.redirect_stdout(sys.stderr):
                data = entry["reader"](uri)
            text = data if isinstance(data, str) else json.dumps(data, indent=2, ensure_ascii=True)
            return {
                "contents": [
                    {
                        "uri": uri,
                        "mimeType": mime_type,
                        "text": text,
                    }
                ]
            }

        for tmpl in self._resource_templates:
            match = tmpl["regex"].match(uri)
            if match:
                mime_type = tmpl["definition"]["mimeType"]
                with contextlib.redirect_stdout(sys.stderr):
                    data = tmpl["reader"](uri, **match.groupdict())
                text = data if isinstance(data, str) else json.dumps(data, indent=2, ensure_ascii=True)
                return {
                    "contents": [
                        {
                            "uri": uri,
                            "mimeType": mime_type,
                            "text": text,
                        }
                    ]
                }

        raise MCPInvalidParamsError("Unknown resource URI: '%s'" % uri)

    def _handle_prompts_list(self, _params):
        return {"prompts": [entry["definition"] for entry in self._prompts.values()]}

    def _handle_prompts_get(self, params):
        if not isinstance(params, dict) or "name" not in params:
            raise MCPInvalidParamsError("prompts/get requires 'name' in params.")
        name = params["name"]
        if not isinstance(name, str):
            raise MCPInvalidParamsError("Prompt 'name' must be a string.")
        if name not in self._prompts:
            raise MCPInvalidParamsError("Unknown prompt: '%s'" % name)
        arguments = params.get("arguments")
        if arguments is None:
            arguments = {}
        if not isinstance(arguments, dict):
            raise MCPInvalidParamsError("Prompt 'arguments' must be an object.")
        for argument in self._prompts[name]["definition"]["arguments"]:
            if argument.get("required") and not arguments.get(argument["name"]):
                raise MCPInvalidParamsError("Missing required argument '%s' for prompt '%s'." % (
                    argument["name"], name))
        with contextlib.redirect_stdout(sys.stderr):
            rendered = self._prompts[name]["renderer"](arguments)
        return rendered

    def handle_message(self, message):
        """Process a decoded JSON-RPC message (dict or batch list) and return response or None."""
        if isinstance(message, list):
            if not message:
                return {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": INVALID_REQUEST, "message": "Empty batch request."},
                }
            responses = []
            for item in message:
                resp = self._handle_single_message(item)
                if resp is not None:
                    responses.append(resp)
            return responses if responses else None
        return self._handle_single_message(message)

    def _handle_single_message(self, msg):
        if not isinstance(msg, dict) or msg.get("jsonrpc") != "2.0":
            return {
                "jsonrpc": "2.0",
                "id": msg.get("id") if isinstance(msg, dict) else None,
                "error": {"code": INVALID_REQUEST, "message": "Invalid JSON-RPC 2.0 message."},
            }

        method = msg.get("method")
        has_id = "id" in msg
        req_id = msg.get("id")
        params = msg.get("params")

        if not method or not isinstance(method, str):
            if not has_id:
                return None
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": INVALID_REQUEST, "message": "Missing method name."},
            }

        # Notifications (no "id") never receive a response
        if not has_id:
            return None

        dispatch = {
            "initialize": self._handle_initialize,
            "ping": lambda _p: {},
            "tools/list": self._handle_tools_list,
            "tools/call": self._handle_tools_call,
            "resources/list": self._handle_resources_list,
            "resources/templates/list": self._handle_resource_templates_list,
            "resources/read": self._handle_resources_read,
            "prompts/list": self._handle_prompts_list,
            "prompts/get": self._handle_prompts_get,
        }

        handler = dispatch.get(method)
        if handler is None:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": METHOD_NOT_FOUND, "message": "Method not found: %s" % method},
            }

        try:
            result = handler(params)
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": result,
            }
        except MCPInvalidParamsError as exc:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": INVALID_PARAMS, "message": str(exc)},
            }
        except Exception as exc:
            sys.stderr.write("[sumo-mcp] Internal error in %s: %s\n" % (method, traceback.format_exc()))
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": INTERNAL_ERROR, "message": str(exc)},
            }

    def _read_message(self, in_binary):
        """Return the next raw message (None at the end of input) and whether it was Content-Length framed."""
        while True:
            line = in_binary.readline()
            if not line:
                return None, False
            stripped = line.strip()
            if stripped:
                break
        if not stripped.lower().startswith(b"content-length:"):
            return stripped, False
        value = stripped.split(b":", 1)[1].strip()
        if not value.isdigit():
            raise ValueError("Invalid Content-Length header.")
        # Consume remaining headers up to blank line
        while True:
            hdr = in_binary.readline()
            if not hdr or hdr in (b"\r\n", b"\n"):
                break
        return in_binary.read(int(value)), True

    def _decoded_messages(self, in_binary):
        """Yield (message, error response, whether it was framed) until the end of input."""
        while True:
            framed = False
            try:
                raw_body, framed = self._read_message(in_binary)
                if raw_body is None:
                    return
                message = json.loads(raw_body.decode("utf-8"))
            except (ValueError, RecursionError, OverflowError) as exc:
                yield None, {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": PARSE_ERROR, "message": "Parse error: %s" % exc},
                }, framed
            else:
                yield message, None, framed

    @staticmethod
    def _write_message(out_binary, response, framed):
        encoded = json.dumps(response, ensure_ascii=True, separators=(",", ":")).encode("utf-8")
        if framed:
            header = ("Content-Length: %d\r\n\r\n" % len(encoded)).encode("ascii")
            out_binary.write(header + encoded)
        else:
            out_binary.write(encoded + b"\n")
        out_binary.flush()

    def serve_streams(self, in_binary, out_binary):
        """
        Serve MCP JSON-RPC 2.0 over binary streams one message after the other (supporting both
        newline-delimited JSON-RPC and Content-Length header framing automatically).
        """
        use_framing = False
        for message, error, framed in self._decoded_messages(in_binary):
            use_framing = use_framing or framed
            response = error or self.handle_message(message)
            if response is not None:
                self._write_message(out_binary, response, use_framing)

    def serve_streams_concurrent(self, in_binary, out_binary):
        """
        Like serve_streams but run everything which may take long on a single worker thread (in order of arrival)
        so that other requests are answered meanwhile and requests may be cancelled.
        """
        jobs = queue.Queue()
        state_lock = threading.Lock()
        write_lock = threading.Lock()
        pending = []  # entries [id, cancelled] of unfinished requests, the first one may be running
        running = []
        framing = [False]

        def send(response):
            if response is not None:
                with write_lock:
                    self._write_message(out_binary, response, framing[0])

        def work():
            while True:
                job = jobs.get()
                if job is None:
                    return
                message, entry = job
                with state_lock:
                    start = not entry[1]
                    if start:
                        self._begin_hook()
                        running.append(entry)
                response = self.handle_message(message) if start else None
                with state_lock:
                    pending[:] = [p for p in pending if p is not entry]
                    del running[:]
                    cancelled = entry[1]
                # cancelled requests are not answered
                if not cancelled:
                    try:
                        send(response)
                    except (OSError, ValueError):
                        # the client is gone
                        return

        def cancel(params):
            if not isinstance(params, dict) or params.get("requestId") is None:
                return
            with state_lock:
                for entry in pending:
                    if type(entry[0]) is type(params["requestId"]) and entry[0] == params["requestId"]:
                        entry[1] = True
                        if any(entry is r for r in running):
                            self._cancel_hook()

        worker = threading.Thread(target=work, daemon=True)
        def shutdown():
            # requests which did not start yet must not run any more
            with state_lock:
                for entry in pending:
                    entry[1] = True
                self._cancel_hook()
            jobs.put(None)
            worker.join(5)

        worker.start()
        self._shutdown = shutdown
        for message, error, framed in self._decoded_messages(in_binary):
            framing[0] = framing[0] or framed
            if error is not None:
                send(error)
            elif isinstance(message, dict) and "id" not in message and \
                    message.get("method") == "notifications/cancelled":
                cancel(message.get("params"))
            elif isinstance(message, list) or (isinstance(message, dict) and "id" in message and
                                               message.get("method") in ("tools/call", "resources/read")):
                entry = [message.get("id") if isinstance(message, dict) else None, False]
                with state_lock:
                    pending.append(entry)
                jobs.put((message, entry))
            else:
                send(self.handle_message(message))
        jobs.put(None)
        # the main thread needs to stay responsive to signals
        while worker.is_alive():
            worker.join(0.5)

    def serve_stdio(self):
        """Run the MCP server on standard input/output."""
        in_bin = getattr(sys.stdin, "buffer", sys.stdin)
        out_bin = getattr(sys.stdout, "buffer", sys.stdout)

        def stop(_signum, _frame):
            sys.exit(0)

        signal.signal(signal.SIGTERM, stop)
        with contextlib.redirect_stdout(sys.stderr):
            try:
                self.serve_streams_concurrent(in_bin, out_bin)
            except KeyboardInterrupt:
                pass
            finally:
                # do not leave processes or temporary files behind
                self._shutdown()
