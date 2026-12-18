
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
from tactigon_ironboy.models import IronBoyCommand
from tactigon_shapes.modules.shape.module import ShapeModule
from tactigon_shapes.modules.shape.queue import LoggingQueue
from tactigon_shapes.modules.tskin.models import HotWord
from tactigon_shapes.modules.braccio.models import Wrist, Gripper
from tactigon_shapes.modules.zion.models import Scope, AlarmSeverity, AlarmSearchStatus
from tactigon_shapes.modules.chords.models import ChordLLMAgentStateEnum, ChordsMLModelStateEnum

# ---------- Generated code ---------------

payload = None
ggg = None


def tactigon_shape_setup():
    global payload, ggg
    ggg = ''

ShapeModule.setup = tactigon_shape_setup


def factory_line_senors_errors():
    global payload, ggg
    ggg = payload

ShapeModule.mqtt_register_callback("factory_line_senors_errors", factory_line_senors_errors)


def tactigon_shape_function():
    global payload, ggg
    if ggg != '':
        ShapeModule.debug(ggg)
        ggg = ''
    if ShapeModule.check_touch("Tap"):
        ShapeModule.debug(ShapeModule.check_speech([HotWord("pick"), HotWord("position"), [HotWord("star"), HotWord("circle"), HotWord("square")]]))
    ShapeModule.braccio_gripper(Gripper['OPEN'])
    ShapeModule.iron_boy_command(IronBoyCommand.WAVE, 1)
    ShapeModule.braccio_gripper(Gripper['CLOSE'])

    return True

ShapeModule.function = tactigon_shape_function


def tactigon_shape_close():
    global payload, ggg

ShapeModule.close = tactigon_shape_close
