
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

direction = None


def tactigon_shape_setup():
    global direction
    direction = True

ShapeModule.setup = tactigon_shape_setup


# This is the main function that runs your code. Any
# code blocks you add to this section will be executed.
def tactigon_shape_function():
    global direction
    if ShapeModule.check_touch("SINGLE_TAP"):
        if direction:
            ShapeModule.braccio_gripper(Gripper['OPEN'])
            ShapeModule.braccio_move(0, 100, 100)
            ShapeModule.braccio_move(0, 100, (-20))
            ShapeModule.braccio_gripper(Gripper['CLOSE'])
            ShapeModule.braccio_move(0, 100, 100)
            ShapeModule.braccio_move(100, 0, 100)
            ShapeModule.braccio_move(100, 0, (-20))
            ShapeModule.braccio_gripper(Gripper['OPEN'])
            ShapeModule.braccio_move(100, 0, 100)
            ShapeModule.braccio_gripper(Gripper['CLOSE'])
        else:
            ShapeModule.braccio_gripper(Gripper['OPEN'])
            ShapeModule.braccio_move(100, 0, 100)
            ShapeModule.braccio_move(100, 0, (-20))
            ShapeModule.braccio_gripper(Gripper['CLOSE'])
            ShapeModule.braccio_move(100, 0, 100)
            ShapeModule.braccio_move(0, 100, 100)
            ShapeModule.braccio_move(0, 100, (-20))
            ShapeModule.braccio_gripper(Gripper['OPEN'])
            ShapeModule.braccio_move(0, 100, 100)
            ShapeModule.braccio_gripper(Gripper['CLOSE'])
        direction = not direction

    return True

ShapeModule.function = tactigon_shape_function


def tactigon_shape_close():
    global direction

ShapeModule.close = tactigon_shape_close
