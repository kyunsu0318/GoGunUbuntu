"""JSON HTTP over in-memory streams. Both ends use real HTTP framing."""
import functools
import http.client
import json
import io
import threading
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeoutError
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


class RequestError(Exception):
    def __init__(self, status, code):
        self.status = status
        self.code = code


def parse_json(raw):
    def reject_nonfinite(token):
        raise ValueError(f"Invalid JSON number: {token}")

    return json.loads(raw, parse_constant=reject_nonfinite)


class Handler(BaseHTTPRequestHandler):
    timeout = 2.0

    def __init__(self, dispatch, *args):
        self.dispatch = dispatch
        super().__init__(*args)

    def do_POST(self):
        self.respond("POST")

    def do_GET(self):
        self.respond("GET")

    def respond(self, method):
        try:
            body = None
            if method == "POST":
                if self.headers.get_content_type() != "application/json":
                    raise RequestError(415, "json_content_type_required")
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                except ValueError:
                    raise RequestError(400, "invalid_content_length") from None
                if not 0 < length <= 8192:
                    raise RequestError(400 if length <= 0 else 413, "invalid_body_size")
                try:
                    body = parse_json(self.rfile.read(length))
                except (ValueError, UnicodeError):
                    raise RequestError(400, "invalid_json") from None
            status, result = self.dispatch(method, self.path, body)
        except RequestError as exc:
            status, result = exc.status, {"error": exc.code, "queued": False, "route_accepted": None}
        raw = json.dumps(result, allow_nan=False).encode()
        try:
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *_args):
        pass


class MemoryStream:
    def __init__(self, incoming):
        self.incoming = incoming
        self.outgoing = io.BytesIO()

    def makefile(self, *_args):
        return io.BytesIO(self.incoming)

    def settimeout(self, _timeout):
        pass

    def sendall(self, data):
        self.outgoing.write(data)

    def close(self):
        pass


class HTTPPeer:
    """Feed standard HTTP request bytes to the standard server parser."""
    def __init__(self, dispatch):
        self.dispatch = dispatch
        self.worker = ThreadPoolExecutor(max_workers=8, thread_name_prefix="offline-http")

    def exchange(self, raw_request, timeout):
        if self.dispatch is None:
            raise ConnectionRefusedError("Mock connection intentionally unavailable")
        try:
            return self.worker.submit(self.respond, raw_request).result(timeout=timeout)
        except FutureTimeoutError:
            raise TimeoutError("Offline HTTP response deadline exceeded") from None

    def respond(self, raw_request):
        stream = MemoryStream(raw_request)
        Handler(self.dispatch, stream, ("in-memory", 0), None)
        return stream.outgoing.getvalue()

    def close(self):
        self.worker.shutdown(wait=True)


class OfflineHTTPConnection(http.client.HTTPConnection):
    def __init__(self, peer, timeout=2.0):
        super().__init__("offline.local", timeout=timeout)
        self.peer = peer
        self.request_bytes = bytearray()

    def send(self, data):
        self.request_bytes.extend(data)

    def getresponse(self):
        self.sock = MemoryStream(self.peer.exchange(bytes(self.request_bytes), self.timeout))
        return super().getresponse()


@contextmanager
def serve_tcp(dispatch):
    handler = functools.partial(Handler, dispatch)
    with ThreadingHTTPServer(("127.0.0.1", 8765), handler) as server:
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            yield
        finally:
            server.shutdown()
            thread.join()


def request_http(peer, method, endpoint, body=None, timeout=2.0):
    connection = OfflineHTTPConnection(peer, timeout)
    try:
        payload = None if body is None else json.dumps(body, allow_nan=False)
        connection.request(method, endpoint, payload, {"Content-Type": "application/json"})
        response = connection.getresponse()
        data = response.read(8193)
        if len(data) > 8192:
            raise ValueError("Oversized response")
        return response.status, parse_json(data)
    finally:
        connection.close()
