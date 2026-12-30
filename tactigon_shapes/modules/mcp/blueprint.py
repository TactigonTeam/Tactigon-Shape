from flask import Response, request
from flask.blueprints import Blueprint

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.mcp.extension import MCP

bp = Blueprint("mcp", __name__, url_prefix="/mcp")

DEFAULT_ALLOWED_HEADERS = "Content-Type, Accept, Authorization, Mcp-Session-Id, Mcp-Protocol-Version, Last-Event-ID"


@bp.after_request
def add_cors_headers(response: Response) -> Response:
    app = get_interface(MCP)
    origin = request.headers.get("Origin")

    if app and origin and app.is_origin_allowed(origin):
        response.headers["Access-Control-Allow-Origin"] = origin
        response.headers["Access-Control-Allow-Methods"] = "GET, POST, DELETE, OPTIONS"
        response.headers["Access-Control-Allow-Headers"] = request.headers.get("Access-Control-Request-Headers", DEFAULT_ALLOWED_HEADERS)
        response.headers["Access-Control-Expose-Headers"] = "Mcp-Session-Id, Mcp-Protocol-Version, WWW-Authenticate"
        response.headers.add("Vary", "Origin")

    return response


@bp.route("", methods=["GET", "POST", "DELETE"], strict_slashes=False)
def endpoint():
    app = get_interface(MCP)

    if not app:
        return {"error": "MCP extension not initialized"}, 503

    return app.handle_request()
