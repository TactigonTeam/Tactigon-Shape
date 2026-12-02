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


import time
import json
import logging
from typing import Callable

import paho.mqtt.client as mqtt_client

from tactigon_shapes.interfaces.interface import Interface
from tactigon_shapes.modules.mqtt.models import MQTTConfig

class MQTTClient(Interface[MQTTConfig]):
    """MQTT client interface. Configured per Shape through `configure`, cleaned with `reset`."""
    userdata: dict

    client: mqtt_client.Client | None

    _config: MQTTConfig | None
    _can_reconnect: bool

    def __init__(self, config: MQTTConfig | None = None, on_message: Callable[[mqtt_client.Client, dict, mqtt_client.MQTTMessage], None] | None = None):
        self.userdata = {}
        self.client = None
        self._config = None
        self._can_reconnect = True
        self._on_message = on_message
        super().__init__(config)

    @property
    def config(self) -> MQTTConfig | None:
        return self._config

    @property
    def running(self) -> bool:
        return self.client is not None

    @property
    def connected(self):
        return self.client.is_connected() if self.client else False

    def configure(self, config: MQTTConfig | None = None):
        if config is None:
            return

        if self.client:
            raise RuntimeError("MQTT client is already configured")

        self._config = config
        self._can_reconnect = True

        self.client = mqtt_client.Client(
            client_id=config.node_name,
            callback_api_version=config.callback_api_version,
            protocol=config.protocol_version,
            userdata=self.userdata,
        )
        
        self.client.on_disconnect = self.on_disconnect
        self.client.on_connect = self.on_connect
        self.client.on_message = self._on_message if self._on_message else self.on_message

        self.client.connect(config.broker_url, config.broker_port)
        self.client.loop_start()

    def set_callback(self, on_message: Callable[[mqtt_client.Client, dict, mqtt_client.MQTTMessage], None]):
        if self.client:
            self.client.on_message = on_message

    def on_connect(self, client: mqtt_client.Client, *args):
        self.add_subscriptions()

    def add_subscriptions(self):
        if not self.client or not self._config:
            return
        
        for s in self._config.subscriptions:
            self.client.subscribe(
                topic=s.topic,
                qos=s.qos
            )

    def on_disconnect(self, client: mqtt_client.Client, *args):
        if not self._can_reconnect:
            return
        
        if not self.client:
            return
                
        reconnect_count = reconnect_delay = 0
        # while reconnect_count < self.config.max_reconnect_count:
        while True:
            time.sleep(reconnect_delay)

            try:
                self.client.reconnect()
                return
            except Exception as err:
                pass

            reconnect_delay = reconnect_count * self._config.reconnect_rate if self._config else 0
            reconnect_count += 1

        self.client = None

    def on_message(self, client: mqtt_client.Client, userdata: dict, message: mqtt_client.MQTTMessage):
        self._logger.info("Message received on topic %s, %s", message.topic, message.payload)

    def subscribe(self, topic: str, qos: int = 0, timeout: float = 5):
        if not self.client:
            return
        
        _t = 0
        while not self.client.is_connected():
            time.sleep(0.05)
            _t += 0.05
            if _t > timeout:
                return False
        
        self.client.subscribe(
            topic=topic,
            qos=qos
        )

    def publish(self, topic: str, payload: dict, qos: int = 0, timeout: float = 5) -> bool:
        if not self.client:
            return False
        
        _t = 0
        while not self.client.is_connected():
            time.sleep(0.05)
            _t += 0.05
            if _t > timeout:
                return False
        
        try:
            self.client.publish(
                topic=topic,
                payload=json.dumps(payload),
                qos=qos,
            )
        except Exception as e:
            return False

        return True
    
    def register(self):
        if not self._config:
            return

        payload = dict(
            node_name=self._config.node_name,
            node_type=self._config.node_type
        )

        self.publish(f"shapes/devices/register/{self._config.node_name}", payload=payload)

    def unregister(self):
        if not self._config:
            return

        payload = dict(
            node_name=self._config.node_name,
            node_type=self._config.node_type
        )

        self.publish(f"shapes/devices/unregister/{self._config.node_name}", payload=payload)
    
    def reset(self):
        self._can_reconnect = False
        if self.client:
            self.client.loop_stop()
            self.client.disconnect()
        
        self.client = None
        self._config = None

    def get_shape_blocks(self) -> dict:
        return {}