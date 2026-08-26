# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Local HTTP and static asset serving for the marine operator UI."""

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
import re
import threading
from urllib.parse import unquote
from urllib.parse import urlparse


class OperatorHttpServer(ThreadingHTTPServer):
    """Threaded local server carrying references to ROS-facing services."""

    daemon_threads = True
    allow_reuse_address = True


def start_operator_http_server(
    *,
    operator_node,
    bind_address: str,
    port: int,
    web_root: Path,
    background_geojson: bytes | None,
    tile_root_path: Path | None,
    tile_min_zoom: int,
    tile_max_zoom: int,
) -> OperatorHttpServer:
    """Start the HTTP server without coupling request handling to rclpy."""
    if not 0 <= port <= 65535:
        raise ValueError('http_port must be within [0, 65535]')
    root = web_root.resolve()
    if not (root / 'index.html').is_file():
        raise FileNotFoundError(f'operator UI index missing: {root / "index.html"}')

    server = OperatorHttpServer((bind_address, port), OperatorRequestHandler)
    server.operator_node = operator_node
    server.web_root = root
    server.background_geojson = background_geojson
    server.tile_root_path = tile_root_path
    server.tile_min_zoom = tile_min_zoom
    server.tile_max_zoom = tile_max_zoom
    server.serve_thread = threading.Thread(
        target=server.serve_forever,
        name='marine-operator-http',
        daemon=True,
    )
    server.serve_thread.start()
    return server


class OperatorRequestHandler(BaseHTTPRequestHandler):
    """Serve the dashboard, local maps and small ROS bridge API."""

    server_version = 'MarineOperatorUI/0.2'

    def do_GET(self) -> None:
        path = unquote(urlparse(self.path).path)
        if path in ('/api/state', '/api/v1/state'):
            self._send_json(
                HTTPStatus.OK,
                self.server.operator_node.state_payload(),
            )
            return
        if path == '/api/v1/config':
            self._send_json(HTTPStatus.OK, {
                'product_name': 'Marine Operator',
                'poll_interval_ms': 500,
                'capabilities': {
                    'fleet': True,
                    'tracks': True,
                    'waypoints': True,
                    'obstacles': 'preview-only',
                    'targets': False,
                    'payloads': False,
                    'strike': False,
                },
            })
            return
        if path in ('/api/background', '/api/v1/background'):
            payload = self.server.background_geojson
            if payload is None:
                self._send_json(
                    HTTPStatus.NOT_FOUND,
                    {'error': 'no local background configured'},
                )
            else:
                self._send_bytes(
                    HTTPStatus.OK,
                    payload,
                    'application/geo+json; charset=utf-8',
                )
            return
        if path.startswith('/tiles/'):
            tile_path = resolve_tile_path(
                self.server.tile_root_path,
                self.server.tile_min_zoom,
                self.server.tile_max_zoom,
                path,
            )
            if tile_path is None:
                self._send_json(
                    HTTPStatus.NOT_FOUND,
                    {'error': 'tile not found'},
                )
                return
            try:
                payload = tile_path.read_bytes()
            except OSError:
                self._send_json(
                    HTTPStatus.NOT_FOUND,
                    {'error': 'tile not found'},
                )
                return
            self._send_bytes(
                HTTPStatus.OK,
                payload,
                'image/png',
                cache_control='public, max-age=86400',
            )
            return
        if path in ('/health', '/api/v1/health'):
            self._send_json(HTTPStatus.OK, {'status': 'ok'})
            return

        static_path = resolve_static_path(self.server.web_root, path)
        if static_path is None and '.' not in Path(path).name:
            static_path = self.server.web_root / 'index.html'
        if static_path is None:
            self._send_json(HTTPStatus.NOT_FOUND, {'error': 'not found'})
            return
        try:
            payload = static_path.read_bytes()
        except OSError:
            self._send_json(HTTPStatus.NOT_FOUND, {'error': 'not found'})
            return
        content_type = mimetypes.guess_type(static_path.name)[0]
        if content_type is None:
            content_type = 'application/octet-stream'
        elif content_type.startswith('text/') or content_type in (
            'application/javascript',
            'application/json',
            'image/svg+xml',
        ):
            content_type += '; charset=utf-8'
        if static_path.name == 'index.html':
            cache_control = 'no-store'
        elif static_path.suffix in ('.css', '.js'):
            cache_control = 'no-cache, max-age=0, must-revalidate'
        else:
            cache_control = 'public, max-age=3600'
        self._send_bytes(
            HTTPStatus.OK,
            payload,
            content_type,
            cache_control=cache_control,
        )

    def do_POST(self) -> None:
        path = unquote(urlparse(self.path).path)
        vessel_match = re.fullmatch(
            r'/api/v1/vessels/([^/]+)/waypoints',
            path,
        )
        if path != '/api/waypoints' and vessel_match is None:
            self._send_json(HTTPStatus.NOT_FOUND, {'error': 'not found'})
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 1024 * 1024:
                raise ValueError('invalid request body length')
            payload = json.loads(self.rfile.read(length).decode('utf-8'))
            if vessel_match is not None:
                if not isinstance(payload, dict):
                    raise ValueError('request body must be a JSON object')
                payload['vessel_id'] = vessel_match.group(1)
            vessel_id, count = (
                self.server.operator_node.enqueue_waypoints(payload)
            )
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {'error': str(error)},
            )
            return
        self._send_json(
            HTTPStatus.ACCEPTED,
            {'vessel_id': vessel_id, 'waypoint_count': count},
        )

    def log_message(self, format_string: str, *args) -> None:
        """Keep periodic browser polling out of the ROS console."""

    def _send_json(self, status: HTTPStatus, payload: dict) -> None:
        data = json.dumps(
            payload,
            ensure_ascii=False,
            separators=(',', ':'),
        ).encode('utf-8')
        self._send_bytes(status, data, 'application/json; charset=utf-8')

    def _send_bytes(
        self,
        status: HTTPStatus,
        payload: bytes,
        content_type: str,
        cache_control: str = 'no-store',
    ) -> None:
        try:
            self.send_response(int(status))
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(payload)))
            self.send_header('Cache-Control', cache_control)
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(payload)
        except (BrokenPipeError, ConnectionResetError):
            return


def resolve_static_path(web_root: Path, request_path: str) -> Path | None:
    """Resolve one requested asset while preventing directory traversal."""
    relative = Path(request_path.lstrip('/') or 'index.html')
    if relative.is_absolute() or '..' in relative.parts:
        return None
    candidate = web_root / relative
    return candidate if candidate.is_file() else None


def resolve_tile_path(
    tile_root_path: Path | None,
    tile_min_zoom: int,
    tile_max_zoom: int,
    request_path: str,
) -> Path | None:
    """Resolve a PNG tile below the configured root without traversal."""
    if tile_root_path is None:
        return None
    match = re.fullmatch(r'/tiles/(\d+)/(-?\d+)/(-?\d+)\.png', request_path)
    if match is None:
        return None
    zoom, tile_x, tile_y = (int(value) for value in match.groups())
    if not tile_min_zoom <= zoom <= tile_max_zoom:
        return None
    candidate = (tile_root_path / str(zoom) / str(tile_x) / f'{tile_y}.png')
    try:
        resolved = candidate.resolve(strict=True)
        resolved.relative_to(tile_root_path)
    except (FileNotFoundError, OSError, ValueError):
        return None
    return resolved if resolved.is_file() else None


__all__ = [
    'OperatorHttpServer',
    'resolve_static_path',
    'resolve_tile_path',
    'start_operator_http_server',
]
