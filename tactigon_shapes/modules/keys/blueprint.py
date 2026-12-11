from flask import Blueprint, render_template

from tactigon_shapes.modules.keys.manager import get_shape_auth, get_modules_state

bp = Blueprint("keys", __name__, url_prefix="/keys", template_folder="templates")


@bp.route("/")
def index():
    auth = get_shape_auth()
    modules = get_modules_state(auth)
    error_message = auth.error_message if auth else "ShapeAuth extension is not initialized."

    return render_template(
        "keys/index.jinja",
        modules=modules,
        error_message=error_message,
    )