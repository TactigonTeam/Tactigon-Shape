
# Shapes by Next Industries

import time
import random
import types
import json
import os
import logging
import pandas as pd
from numbers import Number
from datetime import datetime
from pynput.keyboard import HotKey
from std_msgs.msg import String, Int16, Int32, UInt16, UInt32, Bool, Byte, Float32, Float64, Int8, UInt8, Int64, UInt64, ColorRGBA
from braccio_ros_msgs.msg import BraccioCommand, BraccioMove, BraccioWrist, BraccioGripper, BraccioHome, BraccioOn, BraccioOff, BraccioResponse
from tactigon_ironboy.models import IronBoyCommand
from tactigon_shapes.modules.shape.module import ShapeModule
from tactigon_shapes.modules.shape.queue import LoggingQueue
from tactigon_shapes.modules.tskin.models import HotWord
from tactigon_shapes.modules.zion.models import Scope, AlarmSeverity, AlarmSearchStatus
from tactigon_shapes.modules.shape.extension import ShapesPostAction, LoggingQueue
from tactigon_shapes.modules.braccio.extension import Braccio, CommandStatus, Wrist, Gripper
from tactigon_shapes.modules.zion.extension import Zion, Scope, AlarmSearchStatus, AlarmSeverity
from tactigon_shapes.modules.ros2.extension import ROS2
from tactigon_shapes.modules.ros2.models import RosMessageTypes, String, Bool, Float64, Int64
from tactigon_shapes.modules.tskin.models import TSkin, Gesture, Touch, OneFingerGesture, TwoFingerGesture, TSpeechObject, TSpeech, HotWord
from tactigon_shapes.modules.ironboy.extension import IronBoy, IronBoyCommand
from tactigon_shapes.modules.ollama.extension import Ollama
from tactigon_shapes.modules.ollama.models import LLMPromptRequest
from tactigon_shapes.modules.mqtt.extension import MQTT
from tactigon_shapes.modules.chords.extension import ChordLLM, ChordML
from tactigon_shapes.modules.chords.models import ChordLLMAgentStateEnum, ChordsMLModelStateEnum
from pynput.keyboard import Controller as KeyboardController, HotKey, KeyCode
from typing import Union, Any

logger = logging.getLogger(__name__)

def check_gesture(gesture: Gesture | None, gesture_to_find: str) -> bool:
    if not gesture:
        return False
    
    return gesture.gesture == gesture_to_find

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

def check_speech(tskin: TSkin | None, logging_queue: LoggingQueue, hotwords: list[Union[HotWord, list[HotWord]]]):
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

    if tskin and tspeech and tskin.can_listen:
        debug(logging_queue, f"Waiting for command...")
        r = tskin.listen(tspeech)
        if r:
            debug(logging_queue, "listening....")
            t = None
            while True:
                t = tskin.transcription

                if t:
                    break

                text_so_far = tskin.text_so_far
                if text_so_far:
                    debug(logging_queue, f"listening: {text_so_far}")
                    
                time.sleep(tskin.TICK)

            if t and t.path is not None:
                debug(logging_queue, f"Command found: {[hw.word for hw in t.path]}")
                return [hw.word for hw in t.path]

    debug(logging_queue, "Cannot listen...")
    return []

def keyboard_press(keyboard: KeyboardController, commands: list[KeyCode]):
    for k in commands:
        _k = k.char if isinstance(k, KeyCode) and k.char else k
        keyboard.press(_k)
    for k in commands[::-1]:
        _k = k.char if isinstance(k, KeyCode) and k.char else k
        keyboard.release(_k)

def braccio_move(braccio: Braccio | None, logging_queue: LoggingQueue, x: float, y: float, z: float):
    if braccio:
        res = braccio.move(x, y, z)
        if res:
            if res[0]:
                debug(logging_queue, f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                debug(logging_queue, f"Braccio command error: {res[1].name}")
        else:
            debug(logging_queue, "Braccio not connected")
    else:
        debug(logging_queue, "Braccio not configured")

def braccio_wrist(braccio: Braccio | None, logging_queue: LoggingQueue, wrist: Wrist):
    if braccio:
        res = braccio.wrist(wrist)
        if res:
            if res[0]:
                debug(logging_queue, f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                debug(logging_queue, f"Braccio command error: {res[1].name}")
        else:
            debug(logging_queue, "Braccio not connected")
    else:
        debug(logging_queue, "Braccio not configured")

def braccio_gripper(braccio: Braccio | None, logging_queue: LoggingQueue, gripper: Gripper):
    if braccio:
        res = braccio.gripper(gripper)
        if res:
            if res[0]:
                debug(logging_queue, f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                debug(logging_queue, f"Braccio command error: {res[1].name}")
        else:
            debug(logging_queue, "Braccio not connected")
    else:
        debug(logging_queue, "Braccio not configured")

def zion_device_last_telemetry(zion: Zion | None, device_id: str, keys: str) -> dict:
    if not zion:
        return {}
    
    data = zion.device_last_telemetry(device_id, keys)

    if not data:
        return {}

    return data

def zion_device_attr(zion: Zion | None, device_id: str, scope: Scope, keys: str) -> dict:
    if not zion:
        return {}
    
    data = zion.device_attr(device_id, scope, keys)

    if not data:
        return {}

    return data

def zion_device_alarm(zion: Zion | None, device_id: str, severity: AlarmSeverity, search_status: AlarmSearchStatus) -> list[dict]:
    if not zion:
        return []
    
    data = zion.device_alarm(device_id, severity, search_status)

    return [alarm.toJSON() for alarm in data]

def zion_send_device_last_telemetry(zion: Zion | None, device_id: str, key: str, data) -> bool:
    if not zion:
        return False

    payload = {}
    payload[key] = data

    return zion.send_device_last_telemetry(device_id, payload)

def zion_delete_device_attr(zion: Zion | None, device_id: str, scope: Scope, keys: str) -> bool:
    if not zion:
        return False

    return zion.delete_device_attr(device_id, scope, keys)

def zion_send_device_attr(zion: Zion | None, device_id: str, scope: Scope, key: str, data) -> bool:
    if not zion:
        return False

    payload = {}
    payload[key] = data

    return zion.send_device_attr(device_id, payload, scope)    

def zion_send_device_alarm(zion: Zion | None, device_id: str, name: str) -> bool:
    if not zion:
        return False

    return zion.upsert_device_alarm(device_id, name, name) 

def debug(logging_queue: LoggingQueue, msg: Any):
    logger.info(f"messaggio da debuggare : {msg}")
    if isinstance(msg,(float)):
        rounded=round(msg,4)
        logging_queue.debug(str(rounded))
    elif isinstance(msg, types.GeneratorType):
        for line in msg:
            logging_queue.prompt(line)
    else:
        logging_queue.debug(str(msg).replace("\n","<br>"))

def iron_boy_command(ironboy: IronBoy | None, logging_queue: LoggingQueue, cmd: IronBoyCommand, reps: int = 1):
    if ironboy:
        command = ironboy.command(cmd,reps)

        if not command:
            debug(logging_queue, "command error")
    else:
        debug(logging_queue, "ironboy not configured")

def ollama_prompt(ollama: Ollama | None, prompt: str, context: str = ""):
    if not ollama:
        return

    prompt_object = LLMPromptRequest(
        model=ollama.model,
        prompt=prompt,
    )

    return ollama.prompt(prompt_object)

def ros2_run(ros2: ROS2 | None, command: str):
    if not ros2:
        return

    ros2.run(command)

def ros2_publish(ros2: ROS2 | None, topic: str, message: RosMessageTypes):
    if not ros2:
        return
    
    ros2.publish(topic, message)

def mqtt_publish(mqtt: MQTT | None, topic: str, payload: Any):
    if not mqtt:
        return
    
    mqtt.publish(topic, payload)

def mqtt_register(mqtt: MQTT | None):
    if not mqtt:
        return
    
    mqtt.register()

def mqtt_unregister(mqtt: MQTT | None):
    if not mqtt:
        return
    
    mqtt.unregister()

def ros2_get_topics(ros2: ROS2 | None):
    """
    Returns a list of lists containing the name and the type of the active ROS2 topics.
    """
    if not ros2:
        return []
    
    result = ros2.get_topics()
    return result if result is not None else []

def ros2_get_nodes(ros2: ROS2 | None):
    """
    Returns a list of strings containing the name of the active ROS2 nodes.
    """
    if not ros2:
        return []
    
    result = ros2.get_nodes()
    return result if result is not None else []

def ros2_is_ready(ros2: ROS2 | None) -> bool:
    if not ros2:
        return True # Avoid blocking if ros2 is not configured
    return ros2.is_ros2_node_ready()
        
def get_marker_id(payload) -> int:
    try:
        _parsed_id = int(payload.get('id', -1))
        marker_id = _parsed_id if 0 <= _parsed_id <= 999 else -1
    except (ValueError, TypeError, AttributeError):
        marker_id = -1
    return marker_id

def chords_ml_train(chords_ml: ChordML | None, description: str, data: pd.DataFrame | None, features: list, targets: list):
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.train(description, data, features, targets)

def chords_ml_retrain(chords_ml: ChordML | None, model_desc: str, new_description: str, data: pd.DataFrame | None, features: list, targets: list):
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.retrain(model_desc, new_description, data, features, targets)

def chords_ml_predict(chords_ml: ChordML | None, model_desc: str, data: pd.DataFrame | None) -> dict:
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.predict(model_desc, data)

def chords_ml_get_model_state(chords_ml: ChordML | None, model_id: str):
    if not chords_ml:
        return None

    return chords_ml.get_model_state(model_id)

def chords_ml_get_models_info(chords_ml: ChordML | None):
    if not chords_ml:
        return []

    return chords_ml.get_models_info()

def chords_ml_log(chords_ml: ChordML | None, model_id: str):
    if not chords_ml:
        return None

    return chords_ml.get_log(model_id)

def chords_ml_load_dataframe(chords_ml: ChordML | None, directory: str, file_path: str) -> pd.DataFrame | None:
    if not chords_ml:
        return None

    return chords_ml.get_dataframe(file_path)

def chords_llm_stream(chords_llm: ChordLLM | None, user_input: str):
    if not chords_llm:
        return None

    return chords_llm.stream(user_input)

def chords_llm_parse_json(chords_llm: ChordLLM | None, llm_output):
    if not chords_llm:
        return None

    return chords_llm.parse_json(llm_output)

def chords_llm_upload(chords_llm: ChordLLM | None, file_path: str) -> bool:
    if not chords_llm:
        return False
    
    return chords_llm.upload(file_path)

def chords_llm_rag(chords_llm: ChordLLM | None) -> bool:
    if not chords_llm:
        return False
    
    return chords_llm.rag()

def chords_llm_get_chat_status(chords_llm: ChordLLM | None) -> ChordLLMAgentStateEnum | None:
    if not chords_llm:
        return None

    status = chords_llm.chat_status()

    return status.status if status else None 

def record_audio(tskin: TSkin | None, logging_queue: LoggingQueue, filename: str, duration: float):
    if tskin and tskin.can_listen:
        debug(logging_queue, f"Recording audio for {duration} seconds...")
        if tskin.record(filename, duration):
            while tskin.is_recording:
                time.sleep(tskin.TICK)
            debug(logging_queue, f"Recording finished. Audio saved to {filename}.")
            return True

    return False

# ---------- Generated code ---------------

direction = None


def tactigon_shape_setup():
    global direction
    direction = True

ShapeModule.setup = tactigon_shape_setup


# This is the main function that runs your code. Any
# code blocks you add to this section will be executed.
def tactigon_shape_function():
def tactigon_shape_function(
        tskin: TSkin | None,
        keyboard: KeyboardController,
        braccio: Braccio | None,
        zion: Zion | None,
        ros2: ROS2 | None,
        ironboy: IronBoy | None,
        ollama: Ollama | None,
        mqtt: MQTT | None,
        chords_llm: ChordLLM | None,
        chords_ml: ChordML | None,
        logging_queue: LoggingQueue):

    global direction
    if ShapeModule.check_touch("SINGLE_TAP"):
        if direction:
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int((-20))))
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(0), z=int(100)))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(0), z=int((-20))))
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(0), z=int(100)))
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
        else:
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(0), z=int(100)))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(0), z=int((-20))))
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(0), z=int(100)))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int((-20))))
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
            ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
        direction = not direction

    return True

ShapeModule.function = tactigon_shape_function


def tactigon_shape_close():
    global direction

ShapeModule.close = tactigon_shape_close
