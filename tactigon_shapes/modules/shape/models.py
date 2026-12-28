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
# 
# Release date: 30/09/2025
# Release version: 1.0
#
# Contributors:
# - Massimiliano Bellino
# - Stefano Barbareschi
#********************************************************************************/


from uuid import UUID
from enum import Enum
from dataclasses import dataclass
from datetime import datetime

from typing import Any

from tactigon_shapes.extensions.extension import ExtensionConfig
from tactigon_shapes.modules.ollama.models import OllamaConfig
from tactigon_shapes.modules.mqtt.models import MQTTConfig, MQTTSubscription
from tactigon_shapes.modules.ros2.models import Ros2ShapeConfig, Ros2Subscription

class TimeFormat(Enum):
    TIMESTAMP = "Timestamp"
    ISO = "ISO Format"
    ITALIAN = "Italian Format"

class Severity(Enum):
    DEBUG = 0
    INFO = 1
    WARNING = 2
    ERROR = 3

class MessageType(Enum):
    MESSAGE = "string"
    PROMPT = "prompt"

@dataclass
class Program:
    state: object
    code: str | None = None

@dataclass
class ShapeConfig:
    id: UUID
    name: str
    created_on: datetime
    modified_on: datetime
    description: str | None = None
    readonly: bool = False
    app_file: str = "program.py"
    prompt: str = ""
    knowledge_base: str = ""
    autostart: bool = False
    ollama_config: OllamaConfig | None = None
    ros2_config: Ros2ShapeConfig | None = None
    mqtt_config: MQTTConfig | None = None

    @classmethod
    def Default(cls):
        return cls(
            id=UUID(int=0),
            name="Default",
            created_on=datetime.now(),
            modified_on=datetime.now(),
            description=None,
            readonly=False,
            autostart=False,
            ollama_config=None,
            ros2_config=None,
            mqtt_config=None
        )

    @classmethod
    def FromJSON(cls, json):
        ollama_config = json.get("ollama_config", None)
        mqtt_config = json.get("mqtt_config", None)
        ros2_config = json.get("ros2_config", None)
        
        return cls(
            id=UUID(json["id"]),
            name=json["name"],
            created_on=datetime.fromisoformat(json["created_on"]),
            modified_on=datetime.fromisoformat(json["modified_on"]),
            description=json["description"],
            readonly=json["readonly"],
            prompt=json.get("prompt", ""),
            knowledge_base=json.get("knowledge_base", ""),
            autostart=json.get("autostart", False), 
            ollama_config=OllamaConfig.FromJSON(ollama_config) if ollama_config else None,
            ros2_config=Ros2ShapeConfig.FromJSON(ros2_config) if ros2_config else None,
            mqtt_config=MQTTConfig.FromJSON(mqtt_config) if mqtt_config else None,
        )

    def toJSON(self) -> dict:
        return dict(
            id=self.id.hex,
            name=self.name,
            created_on=self.created_on.isoformat(),
            modified_on=self.modified_on.isoformat(),
            description=self.description,
            readonly=self.readonly,
            autostart=self.autostart,
            prompt=self.prompt,
            knowledge_base=self.knowledge_base,
            ollama_config=self.ollama_config.toJSON() if self.ollama_config else None,
            ros2_config=self.ros2_config.toJSON() if self.ros2_config else None,
            mqtt_config=self.mqtt_config.toJSON() if self.mqtt_config else None
        )

    def get_mqtt_subscription(self, topic: str) -> MQTTSubscription | None:
        return next((s for s in (self.mqtt_config.subscriptions if self.mqtt_config else []) if s.topic == topic), None)

    def get_ros2_subscription(self, topic: str) -> Ros2Subscription | None:
        return next((s for s in (self.ros2_config.subscriptions if self.ros2_config else []) if s.topic == topic), None)


@dataclass
class ShapeConfigWrapper(ExtensionConfig):
    shapes: list[ShapeConfig]

    @classmethod
    def FromJSON(cls, data: dict | list):
        # legacy format: config.json was a plain list of shapes
        items = data if isinstance(data, list) else data.get("shapes", [])
        return cls(
            shapes=[ShapeConfig.FromJSON(item) for item in items]
        )

    def toJSON(self) -> dict:
        return dict(
            shapes=[shape.toJSON() for shape in self.shapes]
        )

    def valid(self) -> bool:
        return True
    
@dataclass
class DebugMessage:
    severity: Severity
    date: datetime
    message: Any
    message_type: MessageType = MessageType.MESSAGE

    @classmethod
    def Debug(cls, message: str):
        return cls(
            Severity.DEBUG,
            datetime.now(),
            message
        )

    @classmethod
    def Info(cls, message: str):
        return cls(
            Severity.INFO,
            datetime.now(),
            message
        )
    
    @classmethod
    def Warning(cls, message: str):
        return cls(
            Severity.WARNING,
            datetime.now(),
            message
        )
    
    @classmethod
    def Error(cls, message: str):
        return cls(
            Severity.ERROR,
            datetime.now(),
            message
        )
    
    @classmethod
    def Prompt(cls, message: Any):
        return cls(
            Severity.DEBUG,
            datetime.now(),
            message,
            MessageType.PROMPT
        )
    
    def toJSON(self) -> dict:
        return dict(
            severity=self.severity.name,
            date=self.date.isoformat(),
            message=self.message if isinstance(self.message, str) else self.message.toJSON(),
            message_type=self.message_type.value
        )
