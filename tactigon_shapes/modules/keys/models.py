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

from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from enum import Enum
from typing import Any
CONFIG_FILE_NAME = "config.json"
JWT_FILE_NAME = "shape.key"
PUBLIC_KEY_FILE_NAME = "shape-public.pem"
JWT_ALGORITHM = "RS256"
JWT_LEEWAY_SECONDS = 300
JWT_REQUIRED_CLAIMS = ["exp", "iat", "jti", "module"]


@dataclass
class AuthConfig:
    jwt_file: str = JWT_FILE_NAME
    public_key_file: str = PUBLIC_KEY_FILE_NAME
    algorithm: str = JWT_ALGORITHM
    leeway_seconds: int = JWT_LEEWAY_SECONDS
    required_claims: list[str] = field(
        default_factory=lambda: list(JWT_REQUIRED_CLAIMS)
    )

    @classmethod
    def default(cls) -> "AuthConfig":
        return cls()

    @classmethod
    def FromJSON(cls, json_data: dict[str, Any]) -> "AuthConfig":
        return cls(
            jwt_file=json_data.get("jwt_file", JWT_FILE_NAME),
            public_key_file=json_data.get("public_key_file", PUBLIC_KEY_FILE_NAME),
            algorithm=json_data.get("algorithm", JWT_ALGORITHM),
            leeway_seconds=json_data.get("leeway_seconds", JWT_LEEWAY_SECONDS),
            required_claims=json_data.get("required_claims", list(JWT_REQUIRED_CLAIMS)),
        )

class ShapeModule(str, Enum):
    """Unica fonte di verita' dei moduli: il value e' la chiave nel claim "module" e nei template."""
    CHORDS_LLM = "ChordLLM"
    CHORDS_ML = "ChordML"
    TSKIN = "TSkin"
    BRACCIO = "Braccio"
    IRONBOY = "IronBoy"
    ZION = "Zion"
    MQTT = "MQTT"
    ROS = "ROS"
    SHAPE = "Shape"

@dataclass
class LicensePayload:

    jti: str
    issued_at: datetime
    expires_at: datetime
    modules: dict[str, bool]


    # @property
    # def is_expired(self) -> bool:
    #     return self.expires_at + timedelta(seconds=JWT_LEEWAY_SECONDS) <= datetime.now(timezone.utc)
    
    @classmethod
    def FromJSON(cls, json: dict):
        if type(json["iat"]) is not int or type(json["exp"]) is not int:
            raise ValueError("iat and exp claims must be integers")

        if not isinstance(json["jti"], str) or not json["jti"]:
            raise ValueError("jti claim must be a non-empty string")

        raw_modules = json["module"]
        if not isinstance(raw_modules, dict):
            raise ValueError("module claim must be an object")

        return cls(
            jti=json["jti"],
            issued_at=datetime.fromtimestamp(json["iat"], timezone.utc),
            expires_at=datetime.fromtimestamp(json["exp"], timezone.utc),
            modules={m.value: raw_modules.get(m.value) is True for m in ShapeModule},
        )

