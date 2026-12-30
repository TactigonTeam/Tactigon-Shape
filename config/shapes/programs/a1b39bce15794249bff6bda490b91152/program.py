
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
from tactigon_shapes.modules.chords.models import ChordLLMAgentStateEnum, ChordsMLModelStateEnum

# ---------- Generated code ---------------

from numbers import Number

pos_x = None
pos_y = None
roll = None
pos_z = None
pitch = None


def tactigon_shape_setup():
    global pos_x, pos_y, pos_z, roll, pitch
    pos_x = 0
    pos_y = 100
    pos_z = 100
    roll = 0
    pitch = 0

ShapeModule.setup = tactigon_shape_setup


# This is the main function that runs your code. Any
# code blocks you add to this section will be executed.
def tactigon_shape_function():
    global pos_x, pos_y, pos_z, roll, pitch
    if ShapeModule.check_touch("TAP_AND_HOLD"):
        roll = ShapeModule.tskin_angle("roll")
        pitch = ShapeModule.tskin_angle("pitch")
        if roll < -15:
            pos_x = (pos_x if isinstance(pos_x, Number) else 0) + -20
        elif roll > 15:
            pos_x = (pos_x if isinstance(pos_x, Number) else 0) + 20
        if pitch < -15:
            pos_y = (pos_y if isinstance(pos_y, Number) else 0) + -20
        elif pitch > 15:
            pos_y = (pos_y if isinstance(pos_y, Number) else 0) + 20
        ShapeModule.debug((''.join([str(x) for x in [pos_x, '|', pos_y, '|', pos_z]])))
        ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(pos_x), y=int(pos_y), z=int(pos_z)))
        time.sleep(1)

    return True

ShapeModule.function = tactigon_shape_function


def tactigon_shape_close():
    global pos_x, pos_y, pos_z, roll, pitch

ShapeModule.close = tactigon_shape_close
