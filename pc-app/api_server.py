"""Local tool API for the PC app, shaped like MCP: a list of tools with descriptions and parameters,
and a call with JSON arguments. Only on 127.0.0.1, for scripts and AI assistants on this PC.

    GET  /tools              -> {"tools": [{"name", "description", "params"}]}
    POST /tools/<name>       body: JSON object of arguments -> {"ok": true, "result": ...}
                                                             or {"ok": false, "error": "..."}

An MCP server can later forward tools/list and tools/call to these two endpoints.
"""
import json
import threading
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEFAULT_PORT = 8770


class ToolServer:
    def __init__(self, port=DEFAULT_PORT):
        """Creates an empty tool list for the given port; start() opens the server."""
        self.port = port
        self.tools = {}                     # name -> (description, params, function)
        self._httpd = None

    def add(self, name, description, params, function):
        """params: {argument: "type, meaning"}; function(**args) returns something JSON-serialisable."""
        self.tools[name] = (description, params, function)

    def listing(self):
        """The tools as a list of {name, description, params}."""
        return [{"name": n, "description": d, "params": p} for n, (d, p, _) in self.tools.items()]

    def call(self, name, args):
        """Runs tool name with args as keyword arguments; KeyError if unknown."""
        if name not in self.tools:
            raise KeyError(f"unknown tool {name!r}; GET /tools lists them")
        return self.tools[name][2](**args)

    def start(self):
        """Starts the HTTP server on 127.0.0.1:port in a daemon thread."""
        server = self

        class Handler(BaseHTTPRequestHandler):
            def _send(self, code, obj):
                """Sends obj as a JSON response with the given status code."""
                body = json.dumps(obj, default=str).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                """GET /tools: replies with the tool list; any other path: 404."""
                if self.path.rstrip("/") in ("", "/tools"):
                    self._send(200, {"tools": server.listing()})
                else:
                    self._send(404, {"ok": False, "error": "GET /tools or POST /tools/<name>"})

            def do_POST(self):
                """POST /tools/<name>: runs the tool with the JSON body as arguments; replies with result or error."""
                if not self.path.startswith("/tools/"):
                    self._send(404, {"ok": False, "error": "POST /tools/<name>"})
                    return
                name = self.path[len("/tools/"):].strip("/")
                try:
                    n = int(self.headers.get("Content-Length") or 0)
                    args = json.loads(self.rfile.read(n) or b"{}") if n else {}
                    self._send(200, {"ok": True, "result": server.call(name, args)})
                except TypeError as e:          # wrong arguments
                    self._send(400, {"ok": False, "error": f"{e}; params: {server.tools.get(name, ('', {}))[1]}"})
                except Exception as e:
                    self._send(200, {"ok": False, "error": f"{type(e).__name__}: {e}",
                                     "trace": traceback.format_exc(limit=3)})

            def log_message(self, *a):
                """Silences the per-request log lines."""
                pass

        self._httpd = ThreadingHTTPServer(("127.0.0.1", self.port), Handler)
        threading.Thread(target=self._httpd.serve_forever, daemon=True).start()

    def stop(self):
        """Shuts the HTTP server down if it is running."""
        if self._httpd is not None:
            self._httpd.shutdown()
