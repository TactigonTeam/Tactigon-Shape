from flask import Flask, abort, current_app

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import ShapeModuleNameEnum


def is_authorized(module: ShapeModuleNameEnum | str, app: Flask | None = None) -> bool:
    auth = get_interface(ShapeAuth, app) if app is not None else get_interface(ShapeAuth)
    return auth is not None and auth.check_auth(module)


def require_auth(module: ShapeModuleNameEnum | str) -> None:
    if not is_authorized(module):
        abort(403, description=f"Module {module} is not authorized.")


def get_auth_state(app: Flask | None = None) -> dict:
    auth = get_interface(ShapeAuth, app)
    return {
        "modules": auth.modules_state,
        "error_message": auth.error_message,
    }

