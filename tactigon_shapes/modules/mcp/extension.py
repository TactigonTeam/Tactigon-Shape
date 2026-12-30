import asyncio
import functools
import inspect
import queue
import threading
from typing import Any, Callable, Iterator

from flask import Flask, Response, request
from gevent import get_hub
from mcp.server.context import CallNext, HandlerResult, ServerRequestContext
from mcp.server.lowlevel import NotificationOptions
from mcp.server.mcpserver import MCPServer
from mcp.server.session import ServerSession
from mcp.server.streamable_http import MCP_SESSION_ID_HEADER
from mcp.server.streamable_http_manager import StreamableHTTPSessionManager
from mcp.server.subscriptions import InMemorySubscriptionBus, ToolsListChanged
from mcp.server.transport_security import TransportSecuritySettings
from starlette.types import Message

from tactigon_shapes.extensions.configurable_extension import ConfigurableExtension
from tactigon_shapes.modules.mcp.models import MCPConfig

_END = object()
_SSE_KEEPALIVE = b": keepalive\n\n"
_KEEPALIVE_INTERVAL = 15


class MCP(ConfigurableExtension[MCPConfig]):
    """MCP server (Streamable HTTP) served by Flask.

    The SDK server runs on a dedicated asyncio loop thread; Flask requests on `/mcp`
    are bridged to it as ASGI requests. Register tools with `@mcp.tool()`: they run
    inside the Flask app context.
    """
    _app: Flask | None
    _tools: dict[str, tuple[Callable[..., Any], dict[str, Any]]]
    _server: MCPServer | None
    _session_manager: StreamableHTTPSessionManager | None
    _loop: asyncio.AbstractEventLoop | None
    _thread: threading.Thread | None
    _stop_event: asyncio.Event | None
    _bus: InMemorySubscriptionBus | None
    _sessions: dict[str, ServerSession]
    _notify_pending: bool

    def __init__(self, config_path: str, app: Flask | None = None):
        self._app = None
        self._tools = {}
        self._server = None
        self._session_manager = None
        self._loop = None
        self._thread = None
        self._stop_event = None
        self._bus = None
        self._sessions = {}
        self._notify_pending = False
        super().__init__(config_path, app)

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def init_app(self, flask_app: Flask):
        super().init_app(flask_app)
        self._app = flask_app

    def post_load_config(self):
        self.stop()
        if self.configured:
            self.start()

    def get_shape_blocks(self) -> dict:
        return {}

    def is_origin_allowed(self, origin: str) -> bool:
        if not self._config:
            return False
        if not self._config.enable_dns_rebinding_protection:
            return True
        for allowed in self._config.allowed_origins:
            if allowed == origin:
                return True
            if allowed.endswith(":*") and origin.startswith(allowed[:-1]) and origin[len(allowed) - 1:].isdigit():
                return True
        return False

    def tool(self, name: str | None = None, description: str | None = None, **kwargs: Any):
        def decorator(fn: Callable[..., Any]) -> Callable[..., Any]:
            self.add_tool(fn, name=name, description=description, **kwargs)
            return fn
        return decorator

    def add_tool(self, fn: Callable[..., Any], name: str | None = None, **kwargs: Any):
        name = name or fn.__name__
        self.remove_tool(name)
        self._tools[name] = (fn, kwargs)
        if self._server:
            self._server.add_tool(self._with_app_context(fn), name=name, **kwargs)
            self.notify_tools_changed()

    def remove_tool(self, name: str):
        if self._tools.pop(name, None) and self._server:
            self._server.remove_tool(name)
            self.notify_tools_changed()

    def notify_tools_changed(self):
        """Tell connected clients to re-fetch the tool list. Bursts are coalesced into one notification."""
        if not self.running or not self._loop or self._notify_pending:
            return
        self._notify_pending = True
        asyncio.run_coroutine_threadsafe(self._send_tools_changed(), self._loop)

    async def _send_tools_changed(self):
        self._notify_pending = False
        # 2026-07-28 clients listen on `subscriptions/listen` streams fed by the bus.
        if self._bus:
            await self._bus.publish(ToolsListChanged())
        # Handshake-era clients get it on their standalone GET stream.
        for session_id, session in list(self._sessions.items()):
            try:
                await session.send_tool_list_changed()
            except Exception:
                self._sessions.pop(session_id, None)

    async def _track_session(self, ctx: ServerRequestContext[Any, Any], call_next: CallNext) -> HandlerResult:
        session_id = ctx.request.headers.get(MCP_SESSION_ID_HEADER) if ctx.request is not None else None
        if session_id:
            self._sessions[session_id] = ctx.session
        return await call_next(ctx)

    def _with_app_context(self, fn: Callable[..., Any]) -> Callable[..., Any]:
        if inspect.iscoroutinefunction(fn):
            @functools.wraps(fn)
            async def async_wrapper(*args, **kwargs):
                if self._app is None:
                    return await fn(*args, **kwargs)
                with self._app.app_context():
                    return await fn(*args, **kwargs)
            return async_wrapper

        @functools.wraps(fn)
        def wrapper(*args, **kwargs):
            if self._app is None:
                return fn(*args, **kwargs)
            with self._app.app_context():
                return fn(*args, **kwargs)
        return wrapper

    def start(self):
        if self.running or not self._config:
            return

        config = self._config
        self._bus = InMemorySubscriptionBus()
        server = MCPServer(name=config.name, instructions=config.instructions, subscriptions=self._bus)
        for name, (fn, kwargs) in self._tools.items():
            server.add_tool(self._with_app_context(fn), name=name, **kwargs)

        if not config.stateless:
            # Sessions have a standalone stream, so advertise `tools.listChanged` to handshake-era clients.
            server.middleware.append(self._track_session)
            lowlevel = server._lowlevel_server
            create_options = lowlevel.create_initialization_options
            lowlevel.create_initialization_options = lambda notification_options=None, *args, **kwargs: create_options(
                notification_options or NotificationOptions(tools_changed=True), *args, **kwargs
            )

        server.streamable_http_app(
            json_response=config.json_response,
            stateless_http=config.stateless,
            transport_security=TransportSecuritySettings(
                enable_dns_rebinding_protection=config.enable_dns_rebinding_protection,
                allowed_hosts=config.allowed_hosts,
                allowed_origins=config.allowed_origins,
            ),
        )

        self._server = server
        self._session_manager = server.session_manager
        self._loop = asyncio.new_event_loop()
        ready = threading.Event()
        self._thread = threading.Thread(target=self._run_loop, args=(ready,), name="MCPServer", daemon=True)
        self._thread.start()

        if not ready.wait(timeout=10):
            self._logger.error("MCP server did not start in time")
            return

        self._logger.info("MCP server '%s' started", config.name)

    def stop(self):
        if self._loop and self._stop_event and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._stop_event.set)

        if self._thread:
            self._thread.join(timeout=5)
            self._logger.info("MCP server stopped")

        self._server = None
        self._session_manager = None
        self._loop = None
        self._thread = None
        self._stop_event = None
        self._bus = None
        self._sessions.clear()
        self._notify_pending = False

    def _run_loop(self, ready: threading.Event):
        loop = self._loop
        if loop is None:
            return

        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._serve(ready))
        except Exception:
            self._logger.exception("MCP server crashed")
        finally:
            pending = asyncio.all_tasks(loop)
            for task in pending:
                task.cancel()
            loop.run_until_complete(asyncio.gather(*pending, return_exceptions=True))
            loop.close()

    async def _serve(self, ready: threading.Event):
        if self._session_manager is None:
            return

        self._stop_event = asyncio.Event()
        async with self._session_manager.run():
            ready.set()
            await self._stop_event.wait()

    def handle_request(self) -> Response:
        """Forward the current Flask request to the MCP server and return its response."""
        if not self.running or not self._loop or not self._session_manager or not self._config:
            return Response('{"error": "MCP server not running"}', status=503, mimetype="application/json")

        timeout = self._config.request_timeout
        session_id = request.headers.get(MCP_SESSION_ID_HEADER)
        if request.method == "DELETE" and session_id:
            self._loop.call_soon_threadsafe(self._sessions.pop, session_id, None)

        messages: queue.Queue = queue.Queue()
        future = asyncio.run_coroutine_threadsafe(
            self._dispatch(self._session_manager, self._build_scope(), request.get_data(), messages),
            self._loop,
        )

        try:
            start = self._get_message(messages, timeout)
        except queue.Empty:
            future.cancel()
            self._logger.error("MCP request timed out")
            return Response('{"error": "MCP request timed out"}', status=504, mimetype="application/json")

        if isinstance(start, dict) and start.get("type") == "http.response.start":
            headers = [(k.decode("latin-1"), v.decode("latin-1")) for k, v in start.get("headers", [])]
            # A GET is the long-lived notification stream: it stays open until the client leaves.
            # The WSGI server only sends headers with the first body chunk, so it starts with an SSE comment.
            keepalive = request.method == "GET" and start["status"] == 200
            body = self._stream_body(messages, future, timeout, keepalive)
            return Response(body, status=start["status"], headers=headers)

        future.cancel()
        if isinstance(start, BaseException):
            self._logger.error("MCP request failed", exc_info=start)
        return Response('{"error": "MCP internal error"}', status=500, mimetype="application/json")

    @staticmethod
    def _get_message(messages: queue.Queue, timeout: float) -> Any:
        # Wait in gevent's threadpool so the blocking get does not freeze the gevent hub.
        return get_hub().threadpool.apply(messages.get, (True, timeout))

    def _stream_body(self, messages: queue.Queue, future, timeout: float, keepalive: bool) -> Iterator[bytes]:
        completed = False
        try:
            if keepalive:
                yield _SSE_KEEPALIVE
            while True:
                try:
                    message = self._get_message(messages, _KEEPALIVE_INTERVAL if keepalive else timeout)
                except queue.Empty:
                    if not keepalive:
                        raise
                    # Also detects a client that went away: the write fails and the generator is closed.
                    yield _SSE_KEEPALIVE
                    continue
                if message is _END or isinstance(message, BaseException):
                    completed = True
                    return
                if message.get("type") != "http.response.body":
                    continue
                body = message.get("body", b"")
                if body:
                    yield body
                if not message.get("more_body", False):
                    completed = True
                    return
        except queue.Empty:
            self._logger.error("MCP response stream timed out")
        finally:
            if not completed:
                future.cancel()

    @staticmethod
    async def _dispatch(session_manager: StreamableHTTPSessionManager, scope: dict, body: bytes, messages: queue.Queue):
        body_sent = False
        finished = asyncio.Event()

        async def receive() -> Message:
            nonlocal body_sent
            if not body_sent:
                body_sent = True
                return {"type": "http.request", "body": body, "more_body": False}
            await finished.wait()
            return {"type": "http.disconnect"}

        async def send(message: Message):
            messages.put(message)

        try:
            await session_manager.handle_request(scope, receive, send)
        except Exception as e:
            messages.put(e)
        finally:
            finished.set()
            messages.put(_END)

    @staticmethod
    def _build_scope() -> dict:
        environ = request.environ
        return {
            "type": "http",
            "asgi": {"version": "3.0", "spec_version": "2.3"},
            "http_version": environ.get("SERVER_PROTOCOL", "HTTP/1.1").split("/")[-1],
            "method": request.method,
            "scheme": request.scheme,
            "path": request.path,
            "root_path": "",
            "query_string": request.query_string,
            "headers": [(k.lower().encode("latin-1"), v.encode("latin-1")) for k, v in request.headers.items()],
            "client": (request.remote_addr, int(environ.get("REMOTE_PORT") or 0)) if request.remote_addr else None,
            "server": (environ.get("SERVER_NAME", ""), int(environ.get("SERVER_PORT") or 0)),
        }
