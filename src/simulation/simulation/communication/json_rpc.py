# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Optional line-delimited TCP JSON-RPC boundary for non-ROS tools."""

from dataclasses import dataclass
import json
import socketserver
import threading
from typing import Protocol


@dataclass(frozen=True)
class JsonRpcConfig:
    """Configure a localhost-first JSON-RPC server."""

    enabled: bool = False
    host: str = '127.0.0.1'
    port: int = 8765

    def __post_init__(self):
        """Validate host and TCP port, allowing zero for test allocation."""
        if not self.host:
            raise ValueError('host must not be empty')
        if not 0 <= int(self.port) <= 65535:
            raise ValueError('port must be in [0, 65535]')


class JsonRpcController(Protocol):
    """Describe an object that handles named RPC methods."""

    def handle_rpc(self, method, params=None):
        """Handle one method and return a JSON-compatible result."""


class _JsonRpcRequestHandler(socketserver.StreamRequestHandler):
    def handle(self):
        for raw_line in self.rfile:
            response = self._handle_line(raw_line)
            response_bytes = (
                json.dumps(response, ensure_ascii=False) + '\n'
            ).encode('utf-8')
            self.wfile.write(response_bytes)

    def _handle_line(self, raw_line):
        request_id = None
        try:
            request = json.loads(raw_line.decode('utf-8'))
            request_id = request.get('id')
            method = request['method']
            params = request.get('params') or {}
            result = self.server.controller.handle_rpc(
                method,
                params,
            )
            return {
                'jsonrpc': '2.0',
                'id': request_id,
                'result': result,
            }
        except Exception as error:  # noqa: BLE001
            return {
                'jsonrpc': '2.0',
                'id': request_id,
                'error': {
                    'code': -32000,
                    'message': str(error),
                    'type': error.__class__.__name__,
                },
            }


class _ThreadingJsonRpcServer(
    socketserver.ThreadingMixIn,
    socketserver.TCPServer,
):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, server_address, controller):
        self.controller = controller
        super().__init__(server_address, _JsonRpcRequestHandler)


class JsonRpcServer:
    """Serve optional simulator-control methods over localhost TCP."""

    def __init__(self, config, controller):
        """Store server configuration and a method controller."""
        self.config = config or JsonRpcConfig()
        if not isinstance(self.config, JsonRpcConfig):
            raise TypeError('config must be a JsonRpcConfig')
        self.controller = controller
        if not hasattr(controller, 'handle_rpc'):
            raise TypeError('controller must provide handle_rpc')
        self._server = None
        self._thread = None

    @property
    def address(self):
        """Return the bound address while the server is running."""
        if self._server is None:
            return None
        host, port = self._server.server_address
        return str(host), int(port)

    def start(self):
        """Start a background server when the adapter is enabled."""
        if not self.config.enabled or self._server is not None:
            return
        self._server = _ThreadingJsonRpcServer(
            (self.config.host, self.config.port),
            self.controller,
        )
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name='marine-json-rpc',
            daemon=True,
        )
        self._thread.start()

    def close(self):
        """Stop the background server and release its socket."""
        if self._server is None:
            return
        self._server.shutdown()
        self._server.server_close()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._server = None
        self._thread = None
