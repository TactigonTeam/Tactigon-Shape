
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
from typing import Annotated
from pydantic import Field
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

coords = None
res = None
obj_name = None
x = None
y = None


def mcp_tool_camera(obj_name: Annotated[str, Field(description="Nome dell'oggetto da cercare")]):
    global a, b, ris_somma, topic, msg, coords, x, y, res
    ShapeModule.debug(obj_name)
    coords = {'x': 20, 'y': 50}
    return coords

ShapeModule.mcp_register_tool("camera", "Questo tool e' capace di trovare le coordinate x, y di un oggetto ripreso dalla telecamera", mcp_tool_camera)


def tactigon_shape_setup():
    global a, b, ris_somma, topic, msg, obj_name, coords, x, y, res

ShapeModule.setup = tactigon_shape_setup


def tactigon_shape_function():
    global a, b, ris_somma, topic, msg, obj_name, coords, x, y, res

    return True

ShapeModule.function = tactigon_shape_function


def mcp_tool_prendi_oggetto(x: Annotated[int, Field(description="Coordinata x in cui si trova l'oggetto")], y: Annotated[int, Field(description="Coordinata y in cui si trova l'oggetto")]):
    global a, b, ris_somma, topic, msg, obj_name, coords, res
    ShapeModule.debug(x)
    ShapeModule.debug(y)
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(x), y=int(y), z=int(100)))
    ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='OPEN'))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(x), y=int(y), z=int(0)))
    ShapeModule.ros2_publish('/braccio/gripper', BraccioGripper(gripper_state='CLOSE'))
    ShapeModule.ros2_publish('/braccio/move', BraccioMove(x=int(x), y=int(y), z=int(100)))
    return res

ShapeModule.mcp_register_tool("prendi_oggetto", "Questo tool e' capace di muovere il braccio robotico, date due coordinate x, y e prendere un oggetto", mcp_tool_prendi_oggetto)


def tactigon_shape_close():
    global a, b, ris_somma, topic, msg, obj_name, coords, x, y, res

ShapeModule.close = tactigon_shape_close
