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

import ast
import time
import datetime
from enum import Enum
import types

from typing import Any, Callable, Union
from pynput.keyboard import KeyCode
from tactigon_gear import TSpeech
from tactigon_gear.tskin_socket import TSkinSocket, TSpeechObject
from tactigon_shapes.modules.tskin.extension import TSkin
from tactigon_shapes.modules.tskin.models import Gesture, Touch, OneFingerGesture, TwoFingerGesture, TSpeechObject, TSpeech, HotWord
from tactigon_ironboy.models import IronBoyCommand

from tactigon_shapes.modules.braccio.extension import Braccio
from tactigon_shapes.modules.ironboy.extension import IronBoy
from tactigon_shapes.modules.ollama.extension import Ollama
from tactigon_shapes.modules.mqtt.extension import MQTT
from tactigon_shapes.modules.ros2.extension import ROS2
from tactigon_shapes.modules.zion.extension import Zion
from tactigon_shapes.modules.chords.extension import ChordLLM, ChordML
from tactigon_shapes.modules.braccio.models import Gripper, Wrist
from tactigon_shapes.modules.shape.context import ShapeContext, USES_ATTR
from tactigon_shapes.modules.shape.models import TimeFormat # Added TimeFormat
from tactigon_shapes.extensions.extension import Extension
from tactigon_shapes.modules.tskin.models import Gesture
from tactigon_shapes.modules.chords.models import ChordLLMAgentStateEnum
from tactigon_shapes.modules.ollama.models import LLMPromptRequest
from tactigon_shapes.modules.zion.models import Scope, AlarmSeverity, AlarmSearchStatus


ShapeFunction = Callable[..., Any]


def find_required_extensions(code: str) -> set[type[Extension]] | None:
    """Extensions used by a generated program: `ShapeModule.<method>` calls whose method is tagged with
    `@ShapeContext.uses`. Returns None if the code cannot be parsed (caller should load everything)."""
    try:
        tree = ast.parse(code)
    except SyntaxError:
        return None

    used: set[type[Extension]] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "ShapeModule":
            ext = getattr(getattr(ShapeModule, node.attr, None), USES_ATTR, None)
            if ext:
                used.add(ext)

    return used


class ShapeModule:
    """Class-level hooks: program.py assigns ShapeModule.setup / function / close."""
    setup: ShapeFunction | None = None
    function: ShapeFunction | None = None
    close: ShapeFunction | None = None

    @staticmethod
    def reset():
        ShapeModule.setup = None
        ShapeModule.function = None
        ShapeModule.close = None

    @staticmethod
    def run_setup():
        fn = ShapeModule.setup
        if fn:
            fn()
    
    @staticmethod
    def run_function():
        fn = ShapeModule.function
        if fn:
            return fn()

    @staticmethod
    def run_close():
        fn = ShapeModule.close
        if fn:
            fn()

    @staticmethod
    def debug(msg: Any):
        if isinstance(msg,(float)):
            rounded=round(msg,4)
            ShapeContext.logging.debug(str(rounded))
        elif isinstance(msg, types.GeneratorType):
            for line in msg:
                ShapeContext.logging.prompt(line)
        else:
            ShapeContext.logging.debug(str(msg).replace("\n","<br>"))

    @staticmethod
    def keyboard_press(commands: list[KeyCode]):
        for k in commands:
            _k = k.char if isinstance(k, KeyCode) and k.char else k
            ShapeContext.keyboard.press(_k)
        for k in commands[::-1]:
            _k = k.char if isinstance(k, KeyCode) and k.char else k
            ShapeContext.keyboard.release(_k)

    @staticmethod
    @ShapeContext.uses(Braccio)
    def braccio_move(braccio: Braccio, x: float, y: float, z: float):
        res = braccio.move(x, y, z)
        if res:
            if res[0]:
                ShapeModule.debug(f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                ShapeModule.debug(f"Braccio command error: {res[1].name}")
        else:
            ShapeModule.debug("Braccio not connected")

    @staticmethod
    @ShapeContext.uses(Braccio)
    def braccio_wrist(braccio: Braccio, wrist: Wrist):
        res = braccio.wrist(wrist)
        if res:
            if res[0]:
                ShapeModule.debug(f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                ShapeModule.debug(f"Braccio command error: {res[1].name}")
        else:
            ShapeModule.debug("Braccio not connected")

    @staticmethod
    @ShapeContext.uses(Braccio)
    def braccio_gripper(braccio: Braccio, gripper: Gripper):
        res = braccio.gripper(gripper)
        if res:
            if res[0]:
                ShapeModule.debug(f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                ShapeModule.debug(f"Braccio command error: {res[1].name}")
        else:
            ShapeModule.debug("Braccio not connected")

    @staticmethod
    @ShapeContext.uses(TSkin)
    def get_tskin(tskin_interface: TSkin):
        return tskin_interface.tskin

    @staticmethod
    @ShapeContext.uses(Zion)
    def zion_device_last_telemetry(zion: Zion, device_id: str, keys: str = "") -> dict:
        return zion.device_last_telemetry(device_id, keys) or {}

    @staticmethod
    @ShapeContext.uses(Zion)
    def zion_device_attr(zion: Zion, device_id: str, scope: Scope, keys: str = "") -> dict:
        return zion.device_attr(device_id, scope, keys) or {}

    @staticmethod
    @ShapeContext.uses(Zion)
    def zion_send_device_last_telemetry(zion: Zion, device_id: str, key: str, data) -> bool:
        payload = {}
        payload[key] = data

        return zion.send_device_last_telemetry(device_id, payload)

    @staticmethod
    @ShapeContext.uses(Zion)
    def zion_device_alarm(zion: Zion, device_id: str, severity: AlarmSeverity, search_status: AlarmSearchStatus) -> list[dict]:
        data = zion.device_alarm(device_id, severity, search_status)

        return [alarm.toJSON() for alarm in data]

    @staticmethod
    @ShapeContext.uses(Zion)
    def zion_delete_device_attr(zion: Zion, device_id: str, scope: Scope, keys: str) -> bool:
        return zion.delete_device_attr(device_id, scope, keys)

    @staticmethod
    @ShapeContext.uses(Zion)
    def zion_send_device_attr(zion: Zion, device_id: str, scope: Scope, key: str, data) -> bool:
        payload = {}
        payload[key] = data

        return zion.send_device_attr(device_id, payload, scope)

    @staticmethod
    @ShapeContext.uses(Zion)
    def zion_send_device_alarm(zion: Zion, device_id: str, name: str) -> bool:
        return zion.upsert_device_alarm(device_id, name, name)

    @staticmethod
    @ShapeContext.uses(MQTT)
    def mqtt_publish(mqtt: MQTT, topic: str, payload: Any):
        mqtt.publish(topic, payload)

    @staticmethod
    @ShapeContext.uses(IronBoy)
    def iron_boy_command(ironboy: IronBoy, cmd: IronBoyCommand, reps: int = 1):
        command = ironboy.command(cmd, reps)

        if not command:
            ShapeContext.logging.debug("Ironboy command failed")

    @staticmethod
    @ShapeContext.uses(Ollama)
    def ollama_prompt(ollama: Ollama, prompt: str, context: str = ""):
        prompt_object = LLMPromptRequest(
            model=ollama.model,
            prompt=prompt,
        )

        return ollama.prompt(prompt_object)

    @staticmethod
    @ShapeContext.uses(MQTT)
    def mqtt_register_callback(mqtt: MQTT, name: str, callback: Callable):
        ShapeContext.register_mqtt_callback(name, callback)

    @staticmethod
    @ShapeContext.uses(MQTT)
    def mqtt_register(mqtt: MQTT):
        mqtt.register()

    @staticmethod
    @ShapeContext.uses(MQTT)
    def mqtt_unregister(mqtt: MQTT):
        mqtt.unregister()

    @staticmethod
    @ShapeContext.uses(ROS2)
    def ros2_run(ros2: ROS2, command: str):
        ros2.run(command)

    @staticmethod
    @ShapeContext.uses(ROS2)
    def ros2_publish(ros2: ROS2, topic: str, message) -> bool:
        return ros2.publish(topic, message)

    @staticmethod
    @ShapeContext.uses(ROS2)
    def ros2_get_topics(ros2: ROS2) -> list:
        result = ros2.get_topics()
        return result if result is not None else []

    @staticmethod
    @ShapeContext.uses(ROS2)
    def ros2_get_nodes(ros2: ROS2):
        result = ros2.get_nodes()
        return result if result is not None else []

    @staticmethod
    @ShapeContext.uses(ROS2)
    def ros2_is_ready(ros2: ROS2) -> bool:
        return ros2.is_ros2_node_ready()

    @staticmethod
    @ShapeContext.uses(ROS2)
    def ros2_register_callback(ros2: ROS2, name: str, callback: Callable):
        ShapeContext.register_ros2_callback(name, callback)

    @staticmethod
    def get_marker_id(payload) -> int:
        try:
            _parsed_id = int(payload.get('id', -1))
            marker_id = _parsed_id if 0 <= _parsed_id <= 999 else -1
        except (ValueError, TypeError, AttributeError):
            marker_id = -1
        return marker_id

    @staticmethod
    @ShapeContext.uses(ChordML)
    def chords_ml_train(chords_ml: ChordML, description: str, data: Any, features: list, targets: list):
        if data is None:
            return {}

        return chords_ml.train(description, data, features, targets)

    @staticmethod
    @ShapeContext.uses(ChordML)
    def chords_ml_retrain(chords_ml: ChordML, model_desc: str, new_description: str, data: Any, features: list, targets: list):
        if data is None:
            return {}

        return chords_ml.retrain(model_desc, new_description, data, features, targets)

    @staticmethod
    @ShapeContext.uses(ChordML)
    def chords_ml_predict(chords_ml: ChordML, model_desc: str, data: Any) -> dict:
        if data is None:
            return {}

        return chords_ml.predict(model_desc, data)

    @staticmethod
    @ShapeContext.uses(ChordML)
    def chords_ml_get_model_state(chords_ml: ChordML, model_id: str):
        return chords_ml.get_model_state(model_id)

    @staticmethod
    @ShapeContext.uses(ChordML)
    def chords_ml_get_models_info(chords_ml: ChordML):
        return chords_ml.get_models_info()

    @staticmethod
    @ShapeContext.uses(ChordML)
    def chords_ml_log(chords_ml: ChordML, model_id: str):
        return chords_ml.get_log(model_id)

    @staticmethod
    @ShapeContext.uses(ChordML)
    def chords_llm_load_dataframe(chords_ml: ChordML, directory: str, file_path: str):
        return chords_ml.get_dataframe(file_path)

    @staticmethod
    @ShapeContext.uses(ChordLLM)
    def chords_llm_stream(chords_llm: ChordLLM, user_input: str):
        return chords_llm.stream(user_input)

    @staticmethod
    @ShapeContext.uses(ChordLLM)
    def chords_llm_parse_json(chords_llm: ChordLLM, llm_output):
        return chords_llm.parse_json(llm_output)

    @staticmethod
    @ShapeContext.uses(ChordLLM)
    def chords_llm_upload(chords_llm: ChordLLM, file_path: str) -> bool:
        return chords_llm.upload(file_path)

    @staticmethod
    @ShapeContext.uses(ChordLLM)
    def chords_llm_rag(chords_llm: ChordLLM) -> bool:
        return chords_llm.rag()

    @staticmethod
    @ShapeContext.uses(ChordLLM)
    def chords_llm_get_chat_status(chords_llm: ChordLLM) -> ChordLLMAgentStateEnum | None:
        status = chords_llm.chat_status()

        return status.status if status else None

    @staticmethod
    @ShapeContext.uses(TSkin)
    def tskin_angle(tskin_interface: TSkin, angle: str) -> float:
        tskin = tskin_interface.tskin
        data = tskin.angle if tskin else None
        return getattr(data, angle, 0) if data else 0

    @staticmethod
    @ShapeContext.uses(TSkin)
    def tskin_gyro(tskin_interface: TSkin, gyro: str) -> float:
        tskin = tskin_interface.tskin
        data = tskin.gyro if tskin else None
        return getattr(data, gyro, 0) if data else 0

    @staticmethod
    @ShapeContext.uses(TSkin)
    def check_gesture(tskin_interface: TSkin, gesture: str) -> bool:
        tskin = tskin_interface.tskin
        data = tskin.gesture if tskin else None
        if not data:
            return False
        return data.gesture == gesture

    @staticmethod
    @ShapeContext.uses(TSkin)
    def check_touch(tskin_interface: TSkin, touch: str) -> bool:
        tskin = tskin_interface.tskin
        data = tskin.touch if tskin else None
        if not data:
            return False
        _g_one = None
        try:
            _g_one = OneFingerGesture[touch]
            if data.one_finger == _g_one:
                return True
        except:
            pass
        _g_two = None
        try:
            _g_two = TwoFingerGesture[touch]
            if data.two_finger == _g_two:
                return True
        except:
            pass
        return False

    @staticmethod
    @ShapeContext.uses(TSkin)
    def check_speech(tskin_interface: TSkin, hotwords: list[Union[HotWord, list[HotWord]]]):
        def build_tspeech(hws: list[Union[HotWord, list[HotWord]]]) -> TSpeechObject | None:
            if not hws:
                return None

            hw, *rest = hws

            return TSpeechObject(
                [
                    TSpeech(hw, build_tspeech(rest))
                ]
            )

        tspeech = build_tspeech(hotwords)
        tskin = tskin_interface.tskin
        if isinstance(tskin, TSkinSocket) and tspeech and tskin.can_listen:
            ShapeModule.debug(f"Waiting for command...")
            r = tskin.listen(tspeech)
            if r:
                ShapeModule.debug("listening....")
                t = None
                while True:
                    t = tskin.transcription

                    if t:
                        break

                    text_so_far = tskin.text_so_far
                    if text_so_far:
                        ShapeModule.debug(f"listening: {text_so_far}")
                        
                    time.sleep(tskin.TICK)

                if t and t.path is not None:
                    ShapeModule.debug(f"Command found: {[hw.word for hw in t.path]}")
                    return [hw.word for hw in t.path]

        ShapeModule.debug("Cannot listen...")
        return []

    @staticmethod
    @ShapeContext.uses(TSkin)
    def record_audio(tskin_interface: TSkin, filename: str, duration: float):
        tskin = tskin_interface.tskin

        if not tskin:
            return False

        if isinstance(tskin, TSkinSocket):
            if tskin.can_listen:
                ShapeModule.debug(f"Recording audio for {duration} seconds...")
                if tskin.record(filename, duration):
                    while tskin.is_recording:
                        time.sleep(tskin.TICK)
                    ShapeModule.debug(f"Recording finished. Audio saved to {filename}.")
                    return True

        return False

    # Returns the date and the time in the selected format
    @staticmethod
    def get_time(time_format: TimeFormat) -> str:

        if time_format == "TIMESTAMP":
            return str(time.time())

        if time_format == "ISO":
            return datetime.now().astimezone().isoformat()

        if time_format == "ITALIAN":
            return datetime().now().strftime("%d/%m/%Y %H:%M:%S")

        return ""