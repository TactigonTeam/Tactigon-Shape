from flask import Blueprint, render_template

from tactigon_shapes.modules.keys.extension import ShapeAuth

bp = Blueprint("keys", __name__, url_prefix="/keys", template_folder="templates")

@bp.route("/")
def index():
    auth = ShapeAuth()
    return render_template(
        "keys/index.jinja",
        modules=auth.modules_state,
        error_message=auth.error_message,
    )