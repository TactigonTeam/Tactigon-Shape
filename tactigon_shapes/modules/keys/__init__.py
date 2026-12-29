from flask import Flask, current_app, redirect, url_for

from tactigon_shapes.extensions.extension import Extension, get_interface
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import AuthConfig

def require_auth(module: type[Extension]):
    if not ShapeAuth().check_auth(module):
        return redirect(url_for("main.unauth"))
    
def get_key_files() -> tuple[str, str]:
    config = ShapeAuth()._config or AuthConfig.default()
    return config.public_key_file, config.jwt_file

def get_auth_state() -> dict:
    auth = ShapeAuth()
    return {
        "modules": auth.modules_state,
        "error_message": auth.error_message,
        "key_files": get_key_files(),
    }