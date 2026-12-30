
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

can_move = None
pos_x = None
pos_z = None
pos_wrist = None
pos_gripper = None
pos_y = None


def tactigon_shape_setup():
    global pos_x, pos_y, pos_z, can_move, pos_wrist, pos_gripper
    can_move = True
    pos_x = 0
    pos_y = 50
    pos_z = 100
    pos_wrist = True
    pos_gripper = True

ShapeModule.setup = tactigon_shape_setup


# This is the main function that runs your code. Any
# code blocks you add to this section will be executed.
def tactigon_shape_function():
    global pos_x, pos_y, pos_z, can_move, pos_wrist, pos_gripper
    if ShapeModule.check_gesture("up"):
        pos_z = 100
        can_move = True
    elif ShapeModule.check_gesture("down"):
        pos_z = -20
        can_move = True
    elif ShapeModule.check_gesture("twist"):
        pos_wrist = not pos_wrist
        if pos_wrist:
            ShapeModule.ros2_publish('/braccio/wrist', BraccioWrist(wrist_state='HORIZONTAL'))
        else:
            ShapeModule.ros2_publish('/braccio/wrist', BraccioWrist(wrist_state='VERTICAL'))
    elif ShapeModule.check_touch("SINGLE_TAP"):
        pos_gripper = not pos_gripper
        if pos_gripper:
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
        else:
            ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
    if can_move:
        ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(pos_x), y=int(pos_y), z=int(pos_z)))
        can_move = False

    return True

ShapeModule.function = tactigon_shape_function


def tactigon_shape_close():
    global pos_x, pos_y, pos_z, can_move, pos_wrist, pos_gripper

ShapeModule.close = tactigon_shape_close
