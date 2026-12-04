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

from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from enum import Enum

JWT_FILE_NAME = "shape.key"
PUBLIC_KEY_FILE_NAME = "shape-public.pem"
JWT_ALGORITHM = "RS256"
JWT_LEEWAY_SECONDS = 300  # tolleranza sul clock skew
JWT_REQUIRED_CLAIMS = ["exp", "iat", "jti", "module"]


class ShapeModule(str, Enum):
    """Unica fonte di verita' dei moduli: il value e' la chiave nel claim "module" e nei template."""
    CHORD_LLM = "ChordLLM"
    CHORD_ML = "ChordML"
    TSKIN = "TSkin"
    BRACCIO = "Braccio"
    IRONBOY = "IronBoy"
    ZION = "Zion"
    MQTT = "MQTT"
    ROS = "ROS"
    SHAPE = "Shape"

    @classmethod
    def is_missing(cls, value: str) -> bool:
        if isinstance(value, str):
            for module in cls:
                if module.value.lower() == value.lower():
                    return False
        return True


@dataclass
class LicensePayload:

    jti: str
    issued_at: datetime
    expires_at: datetime
    modules: dict[str, bool]


    @property
    def is_expired(self) -> bool:
        return self.expires_at + timedelta(seconds=JWT_LEEWAY_SECONDS) <= datetime.now(timezone.utc)
    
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

