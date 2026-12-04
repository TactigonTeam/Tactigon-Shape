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

import logging
import threading
from pathlib import Path

import jwt
from flask import Flask

from tactigon_shapes.models import BASE_PATH
from tactigon_shapes.modules.keys.models import (
    JWT_ALGORITHM,
    JWT_FILE_NAME,
    JWT_LEEWAY_SECONDS,
    JWT_REQUIRED_CLAIMS,
    PUBLIC_KEY_FILE_NAME,
    LicensePayload,
    ShapeModule,
)

logger = logging.getLogger(__name__)


class ShapeAuth:
    """
    Singleton. Legge <BASE_PATH>/config/keys/{shape-public.pem, shape.key},
    verifica la firma (RS256) e risponde a check_auth(modulo).
    """
    _instance: "ShapeAuth | None" = None
    _lock = threading.Lock()

    _payload: LicensePayload | None
    _error_message: str | None

    def __new__(cls):
        with cls._lock:
            if cls._instance is None:
                instance = super().__new__(cls)
                instance._payload = None
                instance._error_message = None
                cls._instance = instance
            return cls._instance

    @property
    def modules_state(self) -> dict[str, bool]:
        """{"Zion": True, "ROS": False, ...} per tutti i ShapeModule."""
        return {module.value: self.check_auth(module) for module in ShapeModule}

    @property
    def error_message(self) -> str | None:
        return self._error_message

    @property
    def name(self) -> str:
        return type(self).__name__

    @property
    def keys_path(self) -> Path:
        return Path(BASE_PATH) / "config" / "keys"

    def init_app(self, app: Flask) -> None:
        self.load()
        app.extensions[self.name] = self

    def reload(self) -> None:
        self.load()

    def load(self) -> None:
        self._payload = None
        self._error_message = None

        try:
            public_key = (self.keys_path / PUBLIC_KEY_FILE_NAME).read_bytes()
            token = (self.keys_path / JWT_FILE_NAME).read_text(encoding="utf-8").strip()

            claims = jwt.decode(
                token,
                public_key,
                algorithms=[JWT_ALGORITHM],
                options={"require": JWT_REQUIRED_CLAIMS, "verify_exp": False},
            )
            self._payload = LicensePayload.FromJSON(claims)

        except jwt.InvalidSignatureError:
            self._fail("The Shape license signature is invalid.")
        except jwt.PyJWTError:
            self._fail("The Shape license file is malformed or missing required claims.")
        except FileNotFoundError:
            self._fail(f"Shape license files not found in {self.keys_path}.")
        except (OSError, OverflowError, ValueError, KeyError) as error:
            self._fail(f"The Shape license could not be loaded: {error}")

    def _fail(self, message: str) -> None:
        self._error_message = message
        logger.error(message)

    def check_auth(self, extension_name: ShapeModule | str) -> bool:
        if self._payload is None:
            return False

        try:
            module = ShapeModule(extension_name)
        except ValueError:
            return False

        return self._payload.modules.get(module.value, False)