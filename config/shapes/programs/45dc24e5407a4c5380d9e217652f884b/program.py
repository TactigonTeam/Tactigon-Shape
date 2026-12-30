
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

positions = None
wrist_pos = None


def tactigon_shape_setup():
    global positions, wrist_pos
    positions = []
    wrist_pos = True

ShapeModule.setup = tactigon_shape_setup


# This is the main function that runs your code. Any
# code blocks you add to this section will be executed.
def tactigon_shape_function():
    global positions, wrist_pos
    if ShapeModule.check_touch("SINGLE_TAP"):
        positions = ShapeModule.check_speech([HotWord("pick"), HotWord("position"), [HotWord("star"), HotWord("circle"), HotWord("square")]])
        if len(positions) == 3:
            if positions[-1] == 'star':
                ShapeModule.debug('Pick from star')
                ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int((-100)), y=int(100), z=int(100)))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int((-100)), y=int(100), z=int((-20))))
                ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int((-100)), y=int(100), z=int(100)))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int((-20))))
                ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))
            elif positions[-1] == 'square':
                ShapeModule.debug('Pick from square')
                ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(100), z=int(100)))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(100), z=int((-20))))
                ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(100), y=int(100), z=int(100)))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int((-20))))
                ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
                ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(0), y=int(100), z=int(100)))

    return True

ShapeModule.function = tactigon_shape_function


def tactigon_shape_close():
    global positions, wrist_pos

ShapeModule.close = tactigon_shape_close
