import json
import logging
import threading
from pathlib import Path

import jwt
from flask import Flask

from tactigon_shapes.models import BASE_PATH
from tactigon_shapes.modules.keys.models import (
    CONFIG_FILE_NAME,
    JWT_ALGORITHM,
    JWT_REQUIRED_CLAIMS,
    AuthConfig,
    LicensePayload,
    ShapeModuleNameEnum,
)

logger = logging.getLogger(__name__)


class ShapeAuth:
    _instance: "ShapeAuth | None" = None
    _lock = threading.Lock()
    _config: AuthConfig
    _payload: LicensePayload | None
    _error_message: str | None

    def __new__(cls):
        with cls._lock:
            if cls._instance is None:
                instance = super().__new__(cls)
                instance._config = AuthConfig.default()
                instance._payload = None
                instance._error_message = "The Shape license has not been loaded."
                cls._instance = instance
            return cls._instance

    @property
    def config(self) -> AuthConfig:
        return self._config

    @property
    def modules_state(self) -> dict[str, bool]:
        """{"Zion": True, "ROS": False, ...} per tutti i ShapeModule."""
        return {module.value: self.check_auth(module) for module in ShapeModuleNameEnum}

    @property
    def error_message(self) -> str | None:
        return self._error_message

    @property
    def name(self) -> str:
        return type(self).__name__

    @property
    def keys_path(self) -> Path:
        return Path(BASE_PATH) / "config" / "keys"

    @property
    def config_path(self) -> Path:
        return self.keys_path / CONFIG_FILE_NAME

    def load_config(self) -> None:
        if not self.config_path.exists():
            self._config = AuthConfig.default()
            return

        data = json.loads(self.config_path.read_text(encoding="utf-8"))
        self._config = AuthConfig.FromJSON(data)

    def init_app(self, app: Flask) -> None:
        self.load()
        app.extensions[self.name] = self

    def decode(self) -> any:
        public_key = (self.keys_path / self._config.public_key_file).read_bytes()
        token = (self.keys_path / self._config.jwt_file).read_text(encoding="utf-8").strip()

        return jwt.decode(
            token,
            public_key,
            algorithms=[JWT_ALGORITHM],
            options={"require": list(JWT_REQUIRED_CLAIMS), "verify_exp": False},
            leeway=self._config.leeway_seconds,
        )

    def load(self) -> None:
        self._payload = None
        self._error_message = None

        try:
            self.load_config()
            claims = self.decode()
            self._payload = LicensePayload.FromJSON(claims)

        except json.JSONDecodeError as error:
            self._fail(f"Invalid JSON in {self.config_path}: {error}")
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
        logger.error("[AUTH] %s", message)

    def check_auth(self, extension_name: ShapeModuleNameEnum | str) -> bool:
        try:
            module = ShapeModuleNameEnum(extension_name)
        except ValueError:
            logger.warning("[AUTH] Unknown extension name: %s", extension_name)
            return False

        if module is ShapeModuleNameEnum.SHAPE:
            return True  # Shape è sempre attivo, anche senza licenza valida

        if self._payload is None:
            return False

        return self._payload.modules.get(module.value, False)