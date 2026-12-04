import json
import logging
import threading
from datetime import datetime, timezone
from pathlib import Path

import jwt
from cryptography.hazmat.primitives import serialization
from flask import Flask, current_app

from tactigon_shapes.models import BASE_PATH
from .models import AuthPayload

logger = logging.getLogger(__name__)

SHAPE_MODULES = (
    "ChordLLM", "ChordML", "TSkin", "Braccio", "IronBoy",
    "Zion", "MQTT", "ROS", "Shape",
)
_BY_LOWER = {module.lower(): module for module in SHAPE_MODULES}


def _der(pem: bytes) -> bytes:
    return serialization.load_pem_public_key(pem).public_bytes(
        serialization.Encoding.DER,
        serialization.PublicFormat.SubjectPublicKeyInfo,
    )


class ShapeAuth:
    _instance: "ShapeAuth | None" = None
    _lock = threading.Lock()

    def __new__(cls):
        with cls._lock:
            if cls._instance is None:
                cls._instance = super().__new__(cls)
                cls._instance._payload = None
            return cls._instance

    def init_app(self, app: Flask) -> None:
        config_path = Path(app.config.get(
            "SHAPE_AUTH_CONFIG",
            Path(BASE_PATH) / "config" / "keys" / "config.json",
        ))
        self._payload = self._load(config_path)
        app.extensions[ShapeAuth.__name__] = self

    def _load(self, config_path: Path) -> AuthPayload | None:
        try:
            config = json.loads(config_path.read_text(encoding="utf-8"))
            if not isinstance(config, dict):
                raise ValueError("keys config must be a JSON object")

            public_key = config.get("public_key")
            if not isinstance(public_key, str) or not public_key.strip():
                raise ValueError("trusted public_key is missing from keys config")
            public_key_pem = public_key.encode("utf-8")
            trusted_key_der = _der(public_key_pem)

            directory = config.get("keys_directory", ".")
            if not isinstance(directory, str) or not directory:
                raise ValueError("keys_directory must be a non-empty path")
            key_dir = (config_path.parent / directory).resolve()

            uploaded_public_key = key_dir / "shape-public.pem"
            if uploaded_public_key.exists() and _der(uploaded_public_key.read_bytes()) != trusted_key_der:
                raise ValueError("shape-public.pem does not match the trusted public key")

            token_files = sorted(key_dir.glob("*.key"))
            if len(token_files) != 1:
                raise ValueError("expected exactly one .key license file")

            claims = jwt.decode(
                token_files[0].read_text(encoding="utf-8").strip(),
                public_key_pem,
                algorithms=["RS256"],
                options={"require": ["exp", "iat", "jti", "module"]},
                leeway=300,
            )
            if not isinstance(claims["jti"], str) or not claims["jti"]:
                raise ValueError("jti claim must be a non-empty string")
            raw_modules = claims["module"]
            if not isinstance(raw_modules, dict):
                raise ValueError("module claim must be an object")

            return AuthPayload(
                jti=claims["jti"],
                issued_at=datetime.fromtimestamp(claims["iat"], timezone.utc),
                expires_at=datetime.fromtimestamp(claims["exp"], timezone.utc),
                modules={module: raw_modules.get(module) is True for module in SHAPE_MODULES},
            )
        except (OSError, OverflowError, ValueError, jwt.PyJWTError):
            logger.exception("Shape license invalid; licensed extensions will stay disabled")
            return None

    def check_auth(self, extension_name: str) -> bool:
        payload = self._payload
        if payload is None or payload.expires_at <= datetime.now(timezone.utc):
            return False
        module = _BY_LOWER.get(extension_name.lower())
        return bool(module and payload.modules.get(module))


def get_shape_auth(app: Flask | None = None) -> ShapeAuth | None:
    app = app or current_app
    extension = app.extensions.get(ShapeAuth.__name__)
    return extension if isinstance(extension, ShapeAuth) else None
