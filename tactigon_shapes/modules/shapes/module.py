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
import types

from typing import Any, Callable, Union
from pynput.keyboard import KeyCode
from tactigon_gear import TSpeech
from tactigon_gear.tskin_socket import TSkinSocket, TSpeechObject
from tactigon_shapes.modules.tskin.models import Gesture, Touch, OneFingerGesture, TwoFingerGesture, TSpeechObject, TSpeech, HotWord
from tactigon_ironboy.models import IronBoyCommand


from tactigon_shapes.modules.braccio.models import Gripper, Wrist
from tactigon_shapes.modules.shapes.context import ShapeContext
from tactigon_shapes.modules.tskin.models import Gesture
from tactigon_shapes.modules.chords.models import ChordLLMAgentStateEnum
from tactigon_shapes.modules.ollama.models import LLMPromptRequest
from tactigon_shapes.modules.zion.models import Scope, AlarmSeverity, AlarmSearchStatus



ShapeFunction = Callable[..., Any]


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
    def braccio_move(x: float, y: float, z: float):
        b = ShapeContext.braccio()
        if b:
            res = b.move(x, y, z)
            if res:
                if res[0]:
                    ShapeModule.debug(f"Braccio command executed in {round(res[2], 2)}s.")
                else:
                    ShapeModule.debug(f"Braccio command error: {res[1].name}")
            else:
                ShapeModule.debug("Braccio not connected")
        else:
            ShapeModule.debug("Braccio not configured")

    @staticmethod
    def braccio_wrist(wrist: Wrist):
        b = ShapeContext.braccio()
        if b:
            res = b.wrist(wrist)
            if res:
                if res[0]:
                    ShapeModule.debug(f"Braccio command executed in {round(res[2], 2)}s.")
                else:
                    ShapeModule.debug(f"Braccio command error: {res[1].name}")
            else:
                ShapeModule.debug("Braccio not connected")
        else:
            ShapeModule.debug("Braccio not configured")

    @staticmethod
    def braccio_gripper(gripper: Gripper):
        b = ShapeContext.braccio()
        if b:
            res = b.gripper(gripper)
            if res:
                if res[0]:
                    ShapeModule.debug(f"Braccio command executed in {round(res[2], 2)}s.")
                else:
                    ShapeModule.debug(f"Braccio command error: {res[1].name}")
            else:
                ShapeModule.debug("Braccio not connected")
        else:
            ShapeModule.debug("Braccio not configured")

    @staticmethod
    def get_tskin():
        return ShapeContext.tskin().tskin if ShapeContext.tskin() else None

    @staticmethod
    def zion_device_last_telemetry(device_id: str, keys: str = "") -> dict:
        if not ShapeContext.zion():
            return {}

        return ShapeContext.zion().device_last_telemetry(device_id, keys) or {}

    @staticmethod
    def zion_device_attr(device_id: str, scope: Scope, keys: str = "") -> dict:
        if not ShapeContext.zion():
            return {}

        return ShapeContext.zion().device_attr(device_id, scope, keys) or {}

    @staticmethod
    def zion_send_device_last_telemetry(device_id: str, key: str, data) -> bool:
        if not ShapeContext.zion():
            return False

        payload = {}
        payload[key] = data

        return ShapeContext.zion().send_device_last_telemetry(device_id, payload)

    @staticmethod
    def zion_device_alarm(device_id: str, severity: AlarmSeverity, search_status: AlarmSearchStatus) -> list[dict]:
        if not ShapeContext.zion():
            return []
        
        data = ShapeContext.zion().device_alarm(device_id, severity, search_status)

        return [alarm.toJSON() for alarm in data]

    @staticmethod
    def zion_delete_device_attr(device_id: str, scope: Scope, keys: str) -> bool:
        if not ShapeContext.zion():
            return False

        return ShapeContext.zion().delete_device_attr(device_id, scope, keys)

    @staticmethod
    def zion_send_device_attr(device_id: str, scope: Scope, key: str, data) -> bool:
        if not ShapeContext.zion():
            return False

        payload = {}
        payload[key] = data

        return ShapeContext.zion().send_device_attr(device_id, payload, scope)

    
    @staticmethod
    def zion_send_device_alarm(device_id: str, name: str) -> bool:
        if not ShapeContext.zion():
            return False

        return ShapeContext.zion().upsert_device_alarm(device_id, name, name) 

    @staticmethod
    def mqtt_publish(topic: str, payload: Any):
        if not ShapeContext.mqtt():
            return
        
        ShapeContext.mqtt().publish(topic, payload)

    @staticmethod
    def iron_boy_command(cmd: IronBoyCommand, reps: int = 1):
        if not ShapeContext.ironboy():
            return

        command = ShapeContext.ironboy().command(cmd, reps)

        if not command:
            ShapeContext.logging.debug("command error")

    @staticmethod
    def ollama_prompt(prompt: str, context: str = ""):
        if not ShapeContext.ollama():
            return

        prompt_object = LLMPromptRequest(
            model=ShapeContext.ollama().model,
            prompt=prompt,
        )

        return ShapeContext.ollama().prompt(prompt_object)

    @staticmethod
    def mqtt_register_callback(name: str, callback: Callable):
        if not ShapeContext.mqtt():
            return
        ShapeContext.register_mqtt_callback(name, callback)


    @staticmethod
    def mqtt_register():
        if not ShapeContext.mqtt():
            return
        
        ShapeContext.mqtt().register()

    @staticmethod
    def mqtt_unregister():
        if not ShapeContext.mqtt():
            return
        
        ShapeContext.mqtt().unregister()

    @staticmethod
    def ros2_run(command: str):
        if not ShapeContext.ros2():
            return

        ShapeContext.ros2().run(command)

    @staticmethod
    def ros2_publish(topic: str, message) -> bool:
        if not ShapeContext.ros2():
            return False

        return ShapeContext.ros2().publish(topic, message)

    @staticmethod
    def ros2_get_topics() -> list:
        if not ShapeContext.ros2():
            return []
        
        result = ShapeContext.ros2().get_topics()
        return result if result is not None else []

    @staticmethod
    def ros2_get_nodes():
        if not ShapeContext.ros2():
            return []
        
        result = ShapeContext.ros2().get_nodes()
        return result if result is not None else []

    @staticmethod
    def ros2_is_ready() -> bool:
        if not ShapeContext.ros2():
            return True # Avoid blocking if ros2 is not configured
        return ShapeContext.ros2().is_ros2_node_ready()

    @staticmethod
    def ros2_register_callback(name: str, callback: Callable):
        if not ShapeContext.ros2():
            return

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
    def chords_ml_train(description: str, data: Any, features: list, targets: list):
        if not ShapeContext.chords_ml():
            return {}

        if data is None:
            return {}

        return ShapeContext.chords_ml().train(description, data, features, targets)

    @staticmethod
    def chords_ml_retrain(model_desc: str, new_description: str, data: Any, features: list, targets: list):
        if not ShapeContext.chords_ml():
            return {}

        if data is None:
            return {}

        return ShapeContext.chords_ml().retrain(model_desc, new_description, data, features, targets)

    @staticmethod
    def chords_ml_predict(model_desc: str, data: Any) -> dict:
        if not ShapeContext.chords_ml():
            return {}

        if data is None:
            return {}

        return ShapeContext.chords_ml().predict(model_desc, data)

    @staticmethod
    def chords_ml_get_model_state(model_id: str):
        if not ShapeContext.chords_ml():
            return None

        return ShapeContext.chords_ml().get_model_state(model_id)

    @staticmethod
    def chords_ml_get_models_info():
        if not ShapeContext.chords_ml():
            return []

        return ShapeContext.chords_ml().get_models_info()

    @staticmethod
    def chords_ml_log(model_id: str):
        if not ShapeContext.chords_ml():
            return None

        return ShapeContext.chords_ml().get_log(model_id)

    @staticmethod
    def chords_llm_load_dataframe(directory: str, file_path: str):
        if not ShapeContext.chords_ml():
            return None

        return ShapeContext.chords_ml().get_dataframe(file_path)

    @staticmethod
    def chords_llm_stream(user_input: str):
        if not ShapeContext.chords_llm():
            return None

        return ShapeContext.chords_llm().stream(user_input)

    @staticmethod
    def chords_llm_parse_json(llm_output):
        if not ShapeContext.chords_llm():
            return None

        return ShapeContext.chords_llm().parse_json(llm_output)

    @staticmethod
    def chords_llm_upload(file_path: str) -> bool:
        if not ShapeContext.chords_llm():
            return False

        return ShapeContext.chords_llm().upload(file_path)

    @staticmethod
    def chords_llm_rag() -> bool:
        if not ShapeContext.chords_llm():
            return False
        
        return ShapeContext.chords_llm().rag()

    @staticmethod
    def chords_llm_get_chat_status() -> ChordLLMAgentStateEnum | None:
        if not ShapeContext.chords_llm():
            return None

        status = ShapeContext.chords_llm().chat_status()

        return status.status if status else None

    @staticmethod
    def tskin_angle(angle: str) -> float:
        tskin = ShapeContext.tskin().tskin if ShapeContext.tskin() else None
        data = tskin.angle if tskin else None
        return getattr(data, angle, 0) if data else 0

    @staticmethod
    def tskin_gyro(gyro: str) -> float:
        tskin = ShapeContext.tskin().tskin if ShapeContext.tskin() else None
        data = tskin.gyro if tskin else None
        return getattr(data, gyro, 0) if data else 0

    @staticmethod
    def check_gesture(gesture: Gesture | None, gesture_to_find: str) -> bool:
        if not gesture:
            return False
        return gesture.gesture == gesture_to_find

    @staticmethod
    def check_touch(touch: Touch | None, finger_gesture: str) -> bool:
        if not touch:
            return False
        _g_one = None
        try:
            _g_one = OneFingerGesture[finger_gesture]
            if touch.one_finger == _g_one:
                return True
        except:
            pass
        _g_two = None
        try:
            _g_two = TwoFingerGesture[finger_gesture]
            if touch.two_finger == _g_two:
                return True
        except:
            pass
        return False

    @staticmethod
    def check_speech(hotwords: list[Union[HotWord, list[HotWord]]]):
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
        tskin = ShapeContext.tskin().tskin if ShapeContext.tskin() else None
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
    def record_audio(filename: str, duration: float):
        if not ShapeContext.tskin():
            return False

        if not ShapeContext.tskin().tskin:
            return False

        tskin = ShapeContext.tskin().tskin

        if isinstance(tskin, TSkinSocket):
            if tskin.can_listen:
                ShapeModule.debug(f"Recording audio for {duration} seconds...")
                if tskin.record(filename, duration):
                    while tskin.is_recording:
                        time.sleep(tskin.TICK)
                    ShapeModule.debug(f"Recording finished. Audio saved to {filename}.")
                    return True

        return False