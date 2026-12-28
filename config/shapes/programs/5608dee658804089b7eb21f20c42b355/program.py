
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

from numbers import Number
import random

prima_mano = None
nuova_carta = None
puo_giocare = None
mazziere_vuole_carte = None
carte_mazziere = None
mie_carte = None

def dai_carta():
    global prima_mano, nuova_carta, puo_giocare, mazziere_vuole_carte, carte_mazziere, mie_carte
    nuova_carta = random.randint(1, 13)
    if nuova_carta > 10:
        nuova_carta = 10
    return nuova_carta


def tactigon_shape_setup():
    global mie_carte, nuova_carta, puo_giocare, mazziere_vuole_carte, carte_mazziere, prima_mano
    prima_mano = True
    puo_giocare = False
    mazziere_vuole_carte = False
    mie_carte = 0
    nuova_carta = 0
    carte_mazziere = 0

ShapeModule.setup = tactigon_shape_setup


# This is the main function that runs your code. Any
# code blocks you add to this section will be executed.
def tactigon_shape_function():
    global mie_carte, nuova_carta, puo_giocare, mazziere_vuole_carte, carte_mazziere, prima_mano
    if puo_giocare:
        if ShapeModule.check_gesture("up"):
            if prima_mano:
                ShapeModule.debug('Dammi le carte')
                for count in range(2):
                    mie_carte = (mie_carte if isinstance(mie_carte, Number) else 0) + dai_carta()
                prima_mano = False
                ShapeModule.debug(('Hai in mano:' + str(mie_carte)))
            else:
                mie_carte = (mie_carte if isinstance(mie_carte, Number) else 0) + dai_carta()
                ShapeModule.debug(('Hai in mano:' + str(mie_carte)))
        elif ShapeModule.check_gesture("up"):
            ShapeModule.debug('Ho finito')
            puo_giocare = False
            mazziere_vuole_carte = True
    elif mazziere_vuole_carte:
        for count2 in range(2):
            carte_mazziere = (carte_mazziere if isinstance(carte_mazziere, Number) else 0) + dai_carta()
        if carte_mazziere < 15:
            carte_mazziere = (carte_mazziere if isinstance(carte_mazziere, Number) else 0) + dai_carta()
        else:
            ShapeModule.debug((''.join([str(x) for x in ['Le tue carte: ', mie_carte, ' carte del mazziere: ', carte_mazziere]])))
            if mie_carte > 21:
                ShapeModule.debug('Ho perso....')
            elif carte_mazziere > 21:
                ShapeModule.debug('Ho vinto io!')
            else:
                if carte_mazziere > mie_carte:
                    ShapeModule.debug('Vince il banco...')
                else:
                    ShapeModule.debug('Ho vinto io!')
            puo_giocare = False
            mazziere_vuole_carte = False
    else:
        if ShapeModule.check_gesture("up"):
            ShapeModule.debug('Nuovo gioco!')
            puo_giocare = True
            mazziere_vuole_carte = False

    return True

ShapeModule.function = tactigon_shape_function


def tactigon_shape_close():
    global mie_carte, nuova_carta, puo_giocare, mazziere_vuole_carte, carte_mazziere, prima_mano

ShapeModule.close = tactigon_shape_close
