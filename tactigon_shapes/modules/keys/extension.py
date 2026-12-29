import json
import logging
from pathlib import Path
from threading import Lock
from typing import Any, TYPE_CHECKING

import jwt
from flask import Flask, current_app, has_app_context

from tactigon_shapes.modules.keys.models import (
    CONFIG_FILE_NAME,
    JWT_ALGORITHM,
    JWT_REQUIRED_CLAIMS,
    AuthConfig,
    LicensePayload
)

if TYPE_CHECKING:
    from tactigon_shapes.extensions.extension import Extension

logger = logging.getLogger(__name__)

class ShapeAuth:
    _instance: "ShapeAuth | None" = None
    _instance_lock = Lock()
    _config_class = AuthConfig
    _initialized = False

    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            with cls._instance_lock:
                if cls._instance is None:
                    cls._instance = super().__new__(cls)
        return cls._instance

    def __init__(self, config_path: str | None = None):
        if self._initialized:
            if config_path is not None and self._config_path != config_path:
                self._config_path = config_path
                self.load()
            return

        if config_path is None:
            raise RuntimeError("ShapeAuth must be initialized with config_path first.")

        self._initialized = True
        self._config_path = config_path
        self._logger = logging.getLogger(self.name)
        self._config: AuthConfig | None = None
        self._payload: LicensePayload | None = None
        self._error_message: str | None = None
        self._config_error: str | None = None
        self.load()

    @property
    def name(self) -> str:
        return type(self).__name__

    @property
    def config_file(self) -> str:
        return str(Path(self._config_path) / CONFIG_FILE_NAME)

    @property
    def configured(self) -> bool:
        return self._config is not None and self._config.valid() and self._payload is not None

    # modifica questa variabile se vuoi entrare in debug
    @property
    def ALL_PASS_THROUGH_MODE(self) -> bool:
        return False

    @property
    def keys_path(self) -> Path:
        return Path(self._config_path)

    @property
    def modules_state(self) -> dict[str, bool]:
        if not has_app_context():
            return {}
        from tactigon_shapes.extensions.extension import Extension
        return {
            extension.name: self.check_auth(type(extension))
            for extension in current_app.extensions.values()
            if isinstance(extension, Extension)
        }
        
    @property
    def error_message(self) -> str | None:
        return self._error_message

    def load_config(self) -> AuthConfig | None:
        self._config_error = None

        if not Path(self.config_file).exists():
            return AuthConfig.default()

        try:
            data = json.loads(Path(self.config_file).read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise ValueError("Auth config JSON must be an object.")
            return self._config_class.FromJSON(data)
        except json.JSONDecodeError as error:
            self._config_error = f"Invalid JSON in {self.config_file}: {error}"
        except (OSError, ValueError, KeyError, TypeError) as error:
            self._config_error = f"Invalid config in {self.config_file}: {error}"

        return None

    def post_load_config(self) -> None:
        """Eseguito automaticamente da __init__, load(), save_config() e reset()."""
        self._payload = None
        self._error_message = None

        if self._config_error:
            self._fail(self._config_error)
            return

        if self._config is None:
            self._config = AuthConfig.default()

        self._logger.info("[AUTH] Loading license from %s", self.keys_path)

        try:
            claims = self.decode()
            self._logger.info("[AUTH] Raw JWT module claim: %r", claims.get("module"))
            self._payload = LicensePayload.FromJSON(claims)
        except jwt.InvalidSignatureError:
            self._fail("The Shape license signature is invalid.")
        except jwt.PyJWTError:
            self._fail("The Shape license file is malformed or missing required claims.")
        except FileNotFoundError:
            self._fail(f"Shape license files not found in {self.keys_path}.")
        except (OSError, OverflowError, ValueError, KeyError) as error:
            self._fail(f"The Shape license could not be loaded: {error}")

    def decode(self) -> dict[str, Any]:
        if not self._config:
            self._config = AuthConfig.default()

        public_key = (self.keys_path / self._config.public_key_file).read_bytes()
        token = (self.keys_path / self._config.jwt_file).read_text(encoding="utf-8").strip()
        return jwt.decode(
            token,
            public_key,
            algorithms=[JWT_ALGORITHM],
            options={"require": list(JWT_REQUIRED_CLAIMS), "verify_exp": False},
            leeway=self._config.leeway_seconds,
        )

    def _fail(self, message: str) -> None:
        self._error_message = message
        self._logger.error("[AUTH] %s", message)

    def check_auth(self, extension: type["Extension"]) -> bool:
        if self.ALL_PASS_THROUGH_MODE:
            return True

        extension_name = extension.__name__

        if self._payload is None:
            self._logger.warning("[AUTH] %s denied (%s)", extension_name, self._error_message)
            return False

        return self._payload.modules.get(extension_name, False)

    def update_extensions(self, app: Flask | None = None) -> None:
        from tactigon_shapes.extensions.extension import Extension

        target_app = app or current_app
        for extension in target_app.extensions.values():
            if isinstance(extension, Extension):
                extension.disabled = not self.check_auth(type(extension))

    def load(self) -> None:
        self.configure(self.load_config())

    def configure(self, config: AuthConfig | None) -> None:
        self._config = config
        self.post_load_config()
        
