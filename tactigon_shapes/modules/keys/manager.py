#********************************************************************************
# Copyright (c) 2025 Next Industries s.r.l.
#
# This program and the accompanying materials are made available under the
# terms of the Apache 2.0 which is available at http://www.apache.org/licenses/LICENSE-2.0
#
# SPDX-License-Identifier: Apache-2.0
#
# Project Name:
# Tactigon Soul - Shape
#********************************************************************************/
from os import path
from flask import Flask, current_app

from tactigon_shapes.models import BASE_PATH
from tactigon_shapes.modules.keys.extension import ShapeAuth
from tactigon_shapes.modules.keys.models import ShapeModule


def get_shape_auth(app: Flask | None = None) -> ShapeAuth | None:
    extensions = (app or current_app).extensions
    extension = extensions.get(ShapeAuth.__name__)
    return extension if isinstance(extension, ShapeAuth) else None


def get_modules_state(auth: ShapeAuth | None = None) -> dict[str, bool]:
    auth = auth or get_shape_auth()
    if not auth:
        return {module.value: False for module in ShapeModule}
    return auth._modules_state()

