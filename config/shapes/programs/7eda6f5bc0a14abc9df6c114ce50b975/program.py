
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

payload = None
origin_x = None
origin_y = None
dest_x = None
dest_y = None
direction = None

def pick_place(origin_x, origin_y, dest_x, dest_y):
    global payload, direction
    ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(origin_x), y=int(origin_y), z=int(100)))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(origin_x), y=int(origin_y), z=int((-20))))
    ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(origin_x), y=int(origin_y), z=int(100)))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(dest_x), y=int(dest_y), z=int(100)))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(dest_x), y=int(dest_y), z=int((-20))))
    ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(dest_x), y=int(dest_y), z=int(100)))
    ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))

def park():
    global payload, origin_x, origin_y, dest_x, dest_y, direction
    ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))


def tactigon_shape_setup():
    global direction, payload, origin_x, origin_y, dest_x, dest_y
    direction = True

ShapeModule.setup = tactigon_shape_setup


# This is the main function that runs your code. Any
# code blocks you add to this section will be executed.
def tactigon_shape_function():
    global direction, payload, origin_x, origin_y, dest_x, dest_y
    if ShapeModule.check_touch("SINGLE_TAP"):
        if direction:
            pick_place(-100, 0, 0, 100)
        else:
            pick_place(0, 100, -100, 0)
        park()
        direction = not direction

    return True

ShapeModule.function = tactigon_shape_function


def tactigon_shape_close():
    global direction, payload, origin_x, origin_y, dest_x, dest_y

ShapeModule.close = tactigon_shape_close


def _braccio_status():
    global direction, payload, origin_x, origin_y, dest_x, dest_y
    ShapeModule.debug(payload)

ShapeModule.ros2_register_callback("_braccio_status", _braccio_status)
