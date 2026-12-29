from flask import Flask, current_app, redirect, url_for

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import AuthConfig, ShapeModuleNameEnum


def is_authorized(module: ShapeModuleNameEnum | str, app: Flask | None = None) -> bool:
    auth = get_interface(ShapeAuth, app) if app is not None else get_interface(ShapeAuth)
    return auth is not None and auth.check_auth(module)


def require_auth(module: ShapeModuleNameEnum | str):
    if not is_authorized(module):
        return redirect(url_for("main.unauth"))


def get_key_files(app: Flask | None = None) -> tuple[str, str]:
    auth = get_interface(ShapeAuth, app) if app is not None else get_interface(ShapeAuth)
    config = auth.config if auth and auth.config else AuthConfig.default()
    return config.public_key_file, config.jwt_file


def get_auth_state(app: Flask | None = None) -> dict:
    auth = get_interface(ShapeAuth, app) if app is not None else get_interface(ShapeAuth)
    return {
        "modules": auth.modules_state,
        "error_message": auth.error_message,
        "key_files": get_key_files(app),
    }

