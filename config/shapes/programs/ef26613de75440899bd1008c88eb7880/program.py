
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
from tactigon_shapes.modules.shapes.extension import ShapesPostAction, LoggingQueue
from tactigon_shapes.modules.braccio.extension import BraccioInterface, CommandStatus, Wrist, Gripper
from tactigon_shapes.modules.zion.extension import ZionInterface, Scope, AlarmSearchStatus, AlarmSeverity
from tactigon_shapes.modules.ros2.extension import Ros2Interface
from tactigon_shapes.modules.ros2.models import RosMessageTypes, String, Bool, Float64, Int64
from tactigon_shapes.modules.tskin.models import TSkin, Gesture, Touch, OneFingerGesture, TwoFingerGesture, TSpeechObject, TSpeech, HotWord
from tactigon_shapes.modules.ironboy.extension import IronBoyInterface, IronBoyCommand
from tactigon_shapes.modules.ollama.extension import OllamaInterface
from tactigon_shapes.modules.ollama.models import LLMPromptRequest
from tactigon_shapes.modules.mqtt.extension import MQTTClient
from tactigon_shapes.modules.chords.extension import ChordLLMInterface, ChordMLInterface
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

def braccio_move(braccio: BraccioInterface | None, logging_queue: LoggingQueue, x: float, y: float, z: float):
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

def braccio_wrist(braccio: BraccioInterface | None, logging_queue: LoggingQueue, wrist: Wrist):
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

def braccio_gripper(braccio: BraccioInterface | None, logging_queue: LoggingQueue, gripper: Gripper):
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

def zion_device_last_telemetry(zion: ZionInterface | None, device_id: str, keys: str) -> dict:
    if not zion:
        return {}
    
    data = zion.device_last_telemetry(device_id, keys)

    if not data:
        return {}

    return data

def zion_device_attr(zion: ZionInterface | None, device_id: str, scope: Scope, keys: str) -> dict:
    if not zion:
        return {}
    
    data = zion.device_attr(device_id, scope, keys)

    if not data:
        return {}

    return data

def zion_device_alarm(zion: ZionInterface | None, device_id: str, severity: AlarmSeverity, search_status: AlarmSearchStatus) -> list[dict]:
    if not zion:
        return []
    
    data = zion.device_alarm(device_id, severity, search_status)

    return [alarm.toJSON() for alarm in data]

def zion_send_device_last_telemetry(zion: ZionInterface | None, device_id: str, key: str, data) -> bool:
    if not zion:
        return False

    payload = {}
    payload[key] = data

    return zion.send_device_last_telemetry(device_id, payload)

def zion_delete_device_attr(zion: ZionInterface | None, device_id: str, scope: Scope, keys: str) -> bool:
    if not zion:
        return False

    return zion.delete_device_attr(device_id, scope, keys)

def zion_send_device_attr(zion: ZionInterface | None, device_id: str, scope: Scope, key: str, data) -> bool:
    if not zion:
        return False

    payload = {}
    payload[key] = data

    return zion.send_device_attr(device_id, payload, scope)    

def zion_send_device_alarm(zion: ZionInterface | None, device_id: str, name: str) -> bool:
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

def iron_boy_command(ironboy: IronBoyInterface | None, logging_queue: LoggingQueue, cmd: IronBoyCommand, reps: int = 1):
    if ironboy:
        command = ironboy.command(cmd,reps)

        if not command:
            debug(logging_queue, "command error")
    else:
        debug(logging_queue, "ironboy not configured")

def ollama_prompt(ollama: OllamaInterface | None, prompt: str, context: str = ""):
    if not ollama:
        return

    prompt_object = LLMPromptRequest(
        model=ollama.model,
        prompt=prompt,
    )

    return ollama.prompt(prompt_object)

def ros2_run(ros2: Ros2Interface | None, command: str):
    if not ros2:
        return

    ros2.run(command)

def ros2_publish(ros2: Ros2Interface | None, topic: str, message: RosMessageTypes):
    if not ros2:
        return
    
    ros2.publish(topic, message)

def mqtt_publish(mqtt: MQTTClient | None, topic: str, payload: Any):
    if not mqtt:
        return
    
    mqtt.publish(topic, payload)

def mqtt_register(mqtt: MQTTClient | None):
    if not mqtt:
        return
    
    mqtt.register()

def mqtt_unregister(mqtt: MQTTClient | None):
    if not mqtt:
        return
    
    mqtt.unregister()

def ros2_get_topics(ros2: Ros2Interface | None):
    """
    Returns a list of lists containing the name and the type of the active ROS2 topics.
    """
    if not ros2:
        return []
    
    result = ros2.get_topics()
    return result if result is not None else []

def ros2_get_nodes(ros2: Ros2Interface | None):
    """
    Returns a list of strings containing the name of the active ROS2 nodes.
    """
    if not ros2:
        return []
    
    result = ros2.get_nodes()
    return result if result is not None else []

def ros2_is_ready(ros2: Ros2Interface | None) -> bool:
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

def chords_ml_train(chords_ml: ChordMLInterface | None, description: str, data: pd.DataFrame | None, features: list, targets: list):
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.train(description, data, features, targets)

def chords_ml_retrain(chords_ml: ChordMLInterface | None, model_desc: str, new_description: str, data: pd.DataFrame | None, features: list, targets: list):
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.retrain(model_desc, new_description, data, features, targets)

def chords_ml_predict(chords_ml: ChordMLInterface | None, model_desc: str, data: pd.DataFrame | None) -> dict:
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.predict(model_desc, data)

def chords_ml_get_model_state(chords_ml: ChordMLInterface | None, model_id: str):
    if not chords_ml:
        return None

    return chords_ml.get_model_state(model_id)

def chords_ml_get_models_info(chords_ml: ChordMLInterface | None):
    if not chords_ml:
        return []

    return chords_ml.get_models_info()

def chords_ml_log(chords_ml: ChordMLInterface | None, model_id: str):
    if not chords_ml:
        return None

    return chords_ml.get_log(model_id)

def chords_ml_load_dataframe(chords_ml: ChordMLInterface | None, directory: str, file_path: str) -> pd.DataFrame | None:
    if not chords_ml:
        return None

    return chords_ml.get_dataframe(file_path)

def chords_llm_stream(chords_llm: ChordLLMInterface | None, user_input: str):
    if not chords_llm:
        return None

    return chords_llm.stream(user_input)

def chords_llm_parse_json(chords_llm: ChordLLMInterface | None, llm_output):
    if not chords_llm:
        return None

    return chords_llm.parse_json(llm_output)

def chords_llm_upload(chords_llm: ChordLLMInterface | None, file_path: str) -> bool:
    if not chords_llm:
        return False
    
    return chords_llm.upload(file_path)

def chords_llm_rag(chords_llm: ChordLLMInterface | None) -> bool:
    if not chords_llm:
        return False
    
    return chords_llm.rag()

def chords_llm_get_chat_status(chords_llm: ChordLLMInterface | None) -> ChordLLMAgentStateEnum | None:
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

from numbers import Number
import random

Mano = None
Banco = None
Stop = None
Perfetto = None

def Pesca_Carta():
    global Mano, Banco, Stop, Perfetto
    return random.randint(1, 10)


def tactigon_shape_setup(
        tskin: TSkin | None,
        keyboard: KeyboardController,
        braccio: BraccioInterface | None,
        zion: ZionInterface | None,
        ros2: Ros2Interface | None,
        ironboy: IronBoyInterface | None,
        ollama: OllamaInterface | None,
        mqtt: MQTTClient | None,
        chords_llm: ChordLLMInterface | None,
        chords_ml: ChordMLInterface | None,
        logging_queue: LoggingQueue):

    global Mano, Banco, Perfetto, Stop
    Mano = Pesca_Carta()
    Mano = (Mano if isinstance(Mano, Number) else 0) + Pesca_Carta()
    Banco = Pesca_Carta()
    Banco = (Banco if isinstance(Banco, Number) else 0) + Pesca_Carta()
    debug(logging_queue, ('Il valore della tua Mano è: ' + str(Mano)))
    Perfetto = 0
    debug(logging_queue, "Se vuoi pescare nuovamente, tocca il dispositivo<br> Se intendi, invece, fermarti, tocca e tieni premuto per un po'")

def tactigon_shape_function(
        tskin: TSkin | None,
        keyboard: KeyboardController,
        braccio: BraccioInterface | None,
        zion: ZionInterface | None,
        ros2: Ros2Interface | None,
        ironboy: IronBoyInterface | None,
        ollama: OllamaInterface | None,
        mqtt: MQTTClient | None,
        chords_llm: ChordLLMInterface | None,
        chords_ml: ChordMLInterface | None,
        logging_queue: LoggingQueue):

    global Mano, Banco, Perfetto, Stop
    gesture = tskin.gesture if tskin else None
    touch = tskin.touch if tskin else None
    time.sleep(5)
    if check_touch(touch, "none") and Perfetto == 0:
        Mano = (Mano if isinstance(Mano, Number) else 0) + Pesca_Carta()
        if Mano == 21:
            debug(logging_queue, 'La tua mano vale esattamente 21 punti!')
            Perfetto = 1
        elif Mano > 21:
            debug(logging_queue, 'La tua mano vale più di 21 punti! Hai perso!')
            return False
        else:
            debug(logging_queue, ('Il valore della tua Mano è: ' + str(Mano)))
    elif check_touch(touch, "none") or Perfetto == 1:
        Stop = 1
        while Banco < 17:
            Banco = (Banco if isinstance(Banco, Number) else 0) + Pesca_Carta()
        if Banco > 21:
            debug(logging_queue, 'Il Banco ha superato i 21 punti, hai vinto!')
            return False
        elif Mano > Banco:
            debug(logging_queue, 'La tua mano è superiore a quella del Banco: hai vinto!')
            return False
        else:
            debug(logging_queue, 'La tua mano non è superiore a quella del Banco: hai perso!')
            return False

    return True

def tactigon_shape_close(
        tskin: TSkin | None,
        keyboard: KeyboardController,
        braccio: BraccioInterface | None,
        zion: ZionInterface | None,
        ros2: Ros2Interface | None,
        ironboy: IronBoyInterface | None,
        ollama: OllamaInterface | None,
        mqtt: MQTTClient | None,
        chords_llm: ChordLLMInterface | None,
        chords_ml: ChordMLInterface | None,
        logging_queue: LoggingQueue):

    global Mano, Banco, Perfetto, Stop
    pass