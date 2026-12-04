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


from threading import Lock
from typing import Callable
from pynput.keyboard import Controller as KeyboardController


from tactigon_shapes.modules.shape.queue import LoggingQueue
from tactigon_shapes.extensions.extension import T, Extension
from tactigon_shapes.modules.shape.models import ShapeConfig
from tactigon_shapes.modules.braccio.extension import Braccio
from tactigon_shapes.modules.zion.extension import ZionInterface
from tactigon_shapes.modules.tskin.extension import TSkin
from tactigon_shapes.modules.ironboy.extension import IronBoy
from tactigon_shapes.modules.ollama.extension import Ollama
from tactigon_shapes.modules.mqtt.extension import MQTT
from tactigon_shapes.modules.ros2.extension import ROS2
from tactigon_shapes.modules.file_manager.extension import FileManager
from tactigon_shapes.modules.chords.extension import ChordLLM, ChordML
from tactigon_shapes.modules.keys.extension import ShapeAuth


class ShapeContext:
    _instance: "ShapeContext | None" = None
    _instance_lock = Lock()
    _extensions: dict[str, Extension | None] = {}
    _ros2_callbacks: dict[str, Callable] = {}
    _mqtt_callbacks: dict[str, Callable] = {}

    keyboard: KeyboardController = KeyboardController()
    logging: LoggingQueue = LoggingQueue()

    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            with cls._instance_lock:
                if cls._instance is None:
                    cls._instance = super().__new__(cls)
        return cls._instance

    @staticmethod
    def tskin_safe() -> TSkin | None:
        return ShapeContext.get_extension(TSkin)

    @staticmethod
    def ros2_safe() -> ROS2 | None:
        return ShapeContext.get_extension(ROS2)

    @staticmethod
    def tskin() -> TSkin:
        tskin = ShapeContext.get_extension(TSkin)
        if not tskin:
            raise RuntimeError("TSkin interface not available")
        return tskin

    @staticmethod
    def braccio() -> Braccio:
        braccio = ShapeContext.get_extension(Braccio)
        if not braccio:
            raise RuntimeError("Braccio interface not available")
        return braccio

    @staticmethod
    def zion() -> ZionInterface:
        zion = ShapeContext.get_extension(ZionInterface)
        if not zion:
            raise RuntimeError("Zion interface not available")
        return zion

    @staticmethod
    def ros2() -> ROS2:
        ros2 = ShapeContext.get_extension(ROS2)
        if not ros2:
            raise RuntimeError("Ros2 interface not available")
        return ros2

    @staticmethod
    def ironboy() -> IronBoy:
        ironboy = ShapeContext.get_extension(IronBoy)
        if not ironboy:
            raise RuntimeError("IronBoy interface not available")
        return ironboy

    @staticmethod
    def file_manager() -> FileManager:
        file_manager = ShapeContext.get_extension(FileManager)
        if not file_manager:
            raise RuntimeError("FileManager interface not available")
        return file_manager

    @staticmethod
    def chords_llm() -> ChordLLM:
        chords_llm = ShapeContext.get_extension(ChordLLM)
        if not chords_llm:
            raise RuntimeError("ChordLLM interface not available")
        return chords_llm

    @staticmethod
    def chords_ml() -> ChordML:
        chords_ml = ShapeContext.get_extension(ChordML)
        if not chords_ml:
            raise RuntimeError("ChordML interface not available")
        return chords_ml

    @staticmethod
    def ollama() -> Ollama:
        ollama = ShapeContext.get_extension(Ollama)
        if not ollama:
            raise RuntimeError("Ollama interface not available")
        return ollama

    @staticmethod
    def mqtt() -> MQTT:
        mqtt = ShapeContext.get_extension(MQTT)
        if not mqtt:
            raise RuntimeError("MQTTClient interface not available")
        return mqtt

    @staticmethod
    def set_extension_safe(name: str, ext: Extension | None):
        if name not in ShapeContext()._extensions:
            ShapeContext()._extensions[name] = ext

    @staticmethod
    def set_extension(name: str, ext: T) -> T:
        ShapeContext()._extensions[name] = ext
        return ext

    @staticmethod
    def get_extension(interface: type[T]) -> T | None:
        ext = ShapeContext()._extensions.get(interface.__name__)
        return ext if isinstance(ext, interface) else None

    @staticmethod
    def register_ros2_callback(name: str, callback: Callable):
        ShapeContext._ros2_callbacks[name] = callback

    @staticmethod
    def call_ros2_callbacks(name: str):
        callback = ShapeContext._ros2_callbacks.get(name, None)
        if callback:
            callback()

    @staticmethod
    def register_mqtt_callback(name: str, callback: Callable):
        ShapeContext._mqtt_callbacks[name] = callback

    @staticmethod
    def call_mqtt_callbacks(name: str):
        callback = ShapeContext._mqtt_callbacks.get(name, None)
        if callback:
            callback()

    @staticmethod
    def load(app: ShapeConfig, on_message: Callable, on_ros2_message: Callable):
        if app.mqtt_config:
            mqtt = ShapeContext.set_extension(MQTT.__name__, MQTT(app.mqtt_config))
            mqtt.set_callback(on_message)

        if app.ollama_config:
            ShapeContext.set_extension(Ollama.__name__, Ollama(app.ollama_config))

        ros2 = ShapeContext.get_extension(ROS2)
        if app.ros2_config and ros2 and ros2.configured:
            ros2.start(app.ros2_config, on_ros2_message)

        chords_llm = ShapeContext.get_extension(ChordLLM)
        if chords_llm and chords_llm.configured:
            chords_llm.init(app.prompt, app.knowledge_base)

        braccio = ShapeContext.get_extension(Braccio)
        if braccio and braccio.configured:
            braccio.start()

        ironboy = ShapeContext.get_extension(IronBoy)
        if ironboy and ironboy.configured:
            ironboy.start()

    @staticmethod
    def clear():
        for name in (Ollama.__name__, MQTT.__name__):
            ext = ShapeContext._extensions.pop(name, None)
            if ext:
                ext.reset()

        ros2 = ShapeContext.get_extension(ROS2)
        if ros2:
            ros2.stop()

        ShapeContext._ros2_callbacks.clear()
        ShapeContext._mqtt_callbacks.clear()

        chord_llm = ShapeContext.get_extension(ChordLLM)
        if chord_llm :
            chord_llm.deinit()

        braccio = ShapeContext.get_extension(Braccio)
        if braccio and braccio.configured:
            braccio.stop()

        ironboy = ShapeContext.get_extension(IronBoy)
        if ironboy and ironboy.configured:
            ironboy.stop()

        while True:
            try:
                _ = ShapeContext.logging.get_nowait()
            except:
                break
