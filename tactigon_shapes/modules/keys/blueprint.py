from flask import Blueprint, render_template

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.keys import get_auth_state
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import ShapeModuleNameEnum
from tactigon_shapes.utils.request_utils import stop_shape

bp = Blueprint("keys", __name__, url_prefix="/keys", template_folder="templates")

@bp.route("/")
@stop_shape
def index():
    return render_template("keys/index.jinja", **get_auth_state())