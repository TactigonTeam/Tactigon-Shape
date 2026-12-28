from flask import Flask, current_app

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import ShapeModuleNameEnum


def get_auth_state(app: Flask | None = None) -> dict:
    auth = get_interface(ShapeAuth, app or current_app)
    if auth:
        return {
            "modules": auth.modules_state,
            "error_message": auth.error_message,
        }
    else:
        return {
            "modules": {
                # shape sempre attivo di default
                m.value: (m is ShapeModuleNameEnum.SHAPE)
                for m in ShapeModuleNameEnum
            },
            "error_message": "ShapeAuth extension is not initialized.",
        }
