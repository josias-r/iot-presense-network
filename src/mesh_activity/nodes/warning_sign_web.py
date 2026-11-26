"""Embedded HTTP server serving the live HTML5 canvas dashboard for WarningSignNode."""

import json
import logging
import threading
from collections.abc import Callable
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

logger = logging.getLogger(__name__)

_DASHBOARD_HTML_PATH = Path(__file__).with_name("warning_sign_dashboard.html")


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class WarningSignWebServer:
    """Lightweight HTTP server exposing /api/state JSON and a polling canvas UI."""

    def __init__(
        self,
        host: str,
        port: int,
        state_provider: Callable[[], dict[str, Any]],
    ) -> None:
        if port < 0 or port > 65535:
            raise ValueError("port must be between 0 and 65535")

        self.host = host
        self.port = port
        self._state_provider = state_provider
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()

    def start(self) -> int:
        """Starts the background HTTP server and returns the bound port."""
        with self._lock:
            if self._server is not None:
                return self._server.server_port

            state_provider = self._state_provider

            class _RequestHandler(BaseHTTPRequestHandler):
                def log_message(self, format: str, *args: Any) -> None:
                    logger.debug("HTTP %s - " + format, self.address_string(), *args)

                def _send_bytes(
                    self, status: HTTPStatus, content_type: str, body: bytes
                ) -> None:
                    self.send_response(status)
                    self.send_header("Content-Type", content_type)
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)

                def do_GET(self) -> None:
                    path = self.path.split("?", 1)[0]
                    if path in ("/", "/index.html"):
                        self._send_bytes(
                            HTTPStatus.OK,
                            "text/html; charset=utf-8",
                            _DASHBOARD_HTML_PATH.read_bytes(),
                        )
                        return
                    if path == "/api/state":
                        payload = json.dumps(state_provider()).encode("utf-8")
                        self._send_bytes(
                            HTTPStatus.OK,
                            "application/json; charset=utf-8",
                            payload,
                        )
                        return
                    self._send_bytes(
                        HTTPStatus.NOT_FOUND,
                        "text/plain; charset=utf-8",
                        b"Not Found",
                    )

            server = _ReusableThreadingHTTPServer(
                (self.host, self.port), _RequestHandler
            )
            bound_port = server.server_port
            thread = threading.Thread(
                target=server.serve_forever,
                kwargs={"poll_interval": 0.2},
                name=f"warning-sign-http-{bound_port}",
                daemon=True,
            )
            self._server = server
            self._thread = thread
            self.port = bound_port
            thread.start()
            return bound_port

    def stop(self) -> None:
        """Shuts down the HTTP server and waits briefly for its thread to exit."""
        with self._lock:
            server = self._server
            thread = self._thread
            self._server = None
            self._thread = None

        if server is not None:
            server.shutdown()
            server.server_close()
        if thread is not None:
            thread.join(timeout=2.0)
