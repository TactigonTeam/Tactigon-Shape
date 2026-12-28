import json
import logging
import threading
from pathlib import Path
from typing import Any

import jwt
from flask import Flask

from tactigon_shapes.extensions.configurable_extension import ConfigurableExtension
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

class ShapeAuth(ConfigurableExtension[AuthConfig]):
    _requires_auth: bool = False

    def __init__(self, config_path: str, app: Flask | None = None):
        self._payload: LicensePayload | None = None
        self._error_message: str | None = None
        self._config_error: str | None = None
        super().__init__(config_path, app)

    # modifica questa variabile se vuoi entrare in debug
    @property
    def ALL_PASS_THROUGH_MODE(self) -> bool:
        return False

    @property
    def keys_path(self) -> Path:
        return Path(self._config_path)

    @property
    def configured(self) -> bool:
        return super().configured and self._payload is not None

    @property
    def modules_state(self) -> dict[str, bool]:
        return {module.value: self.check_auth(module) for module in ShapeModuleNameEnum}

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
        self.configure(self.load_config())

    def reset(self) -> None:
        self._config_error = None
        super().reset()

    def get_shape_blocks(self) -> dict:
        return {}

    def _fail(self, message: str) -> None:
        self._error_message = message
        self._logger.error("[AUTH] %s", message)

    def check_auth(self, extension_name: ShapeModuleNameEnum | str) -> bool:
        try:
            module = ShapeModuleNameEnum(extension_name)
        except ValueError:
            self._logger.warning("[AUTH] Unknown extension name: %s", extension_name)
            return False

        if self.ALL_PASS_THROUGH_MODE or module is ShapeModuleNameEnum.SHAPE:
            return True

        if self._payload is None:
            self._logger.warning("[AUTH] %s denied (%s)", module.value, self._error_message)
            return False

        return self._payload.modules.get(module.value, False)

    def get_shape_blocks(self) -> dict:
        return {}

    def load(self) -> None:
        self.configure(self.load_config())

    def reset(self) -> None:
        self._config_error = None
        super().reset()