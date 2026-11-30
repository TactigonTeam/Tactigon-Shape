#********************************************************************************
# Copyright (c) 2025 Next Industries s.r.l.
#
# This program and the accompanying materials are made available under the
# terms of the Apache 2.0 which is available at http://www.apache.org/licenses/LICENSE-2.0
#
# SPDX-License-Identifier: Apache-2.0
#
# Project Name:
# Tactigon Soul - Shape
# 
# Release date: 30/09/2025
# Release version: 1.0
#
# Contributors:
# - Massimiliano Bellino
# - Stefano Barbareschi
#********************************************************************************/


import logging
import importlib.util
import json
import shutil
import sys
import time
import zipfile

from io import BytesIO
from uuid import UUID, uuid4
from os import path, makedirs
from typing import Tuple, Any, Callable
from types import ModuleType
from flask import Flask
from werkzeug.datastructures import FileStorage
from pynput.keyboard import Controller as KeyboardController


from tactigon_shapes.modules.shapes.context import ShapeContext
from tactigon_shapes.modules.shapes.module import ShapeModule
from tactigon_shapes.modules.shapes.queue import LoggingQueue

from tactigon_shapes.interfaces.interface import ThreadedInterface, InterfaceThread, get_interface
from tactigon_shapes.modules.shapes.models import ShapeConfig, DebugMessage, Program, ShapeConfigWrapper
from tactigon_shapes.modules.braccio.extension import BraccioInterface
from tactigon_shapes.modules.zion.extension import ZionInterface
from tactigon_shapes.modules.tskin.extension import TSkinInterface
from tactigon_shapes.modules.tskin.models import OneFingerGesture, TwoFingerGesture, TSpeechObject
from tactigon_shapes.modules.ironboy.extension import IronBoyInterface
from tactigon_shapes.modules.ollama.extension import OllamaInterface
from tactigon_shapes.modules.mqtt.extension import MQTTClient, mqtt_client
from tactigon_shapes.modules.ros2.extension import Ros2Interface
from tactigon_shapes.modules.ros2.models import Ros2Subscription, RosMessage, get_message_data
from tactigon_shapes.modules.file_manager.extension import FileManager
from tactigon_shapes.modules.chords.extension import ChordLLMInterface, ChordMLInterface

IMPORT_FOLDER_NAME = 'import'
IMPORT_DESCRIPTION = "Please click 'edit code' button and click save to generate the python code."

ShapeFunction = Callable[..., Any]


class ShapeThread(InterfaceThread):
    _context: ShapeContext

    MODULE_NAME: str = "ShapeThreadModule"
    # TOUCH_DEBOUCE_TIME: float = 0.05
    TOUCH_DEBOUNCE_TIMEOUT: float = 0.2
    module: ModuleType

    def __init__(
            self, 
            app: ShapeConfig,
            code_path: str,
        ):

        ShapeContext.load(app)

        mqtt = ShapeContext.get_extension(MQTTClient)
        if app.mqtt_config and mqtt:
            mqtt.set_callback(self.on_message)

        ros2 = ShapeContext.get_extension(Ros2Interface)
        if ros2 and app.ros2_config:
            self._ros2_subscription = app.ros2_config.subscriptions
            ros2.start(app.ros2_config, self.on_ros2_message)

        chords_llm = ShapeContext.get_extension(ChordLLMInterface)
        if chords_llm:
            chords_llm.init(app.prompt, app.knowledge_base)

        InterfaceThread.__init__(self)

        ShapeModule.reset()
        self.load_module(code_path)
    
    def on_ros2_message(self, message: RosMessage):
        if not ShapeContext.get_extension(Ros2Interface) or not self.module:
            return
        
        subscription = next((s for s in self._ros2_subscription if s.topic == message.topic), None)

        if not subscription:
            return
        
        setattr(self.module, subscription.payload_reference, get_message_data(message.msg))
        ShapeContext.call_ros2_callbacks(subscription.function)
        setattr(self.module, subscription.payload_reference, None)
    
    def on_message(self, client: mqtt_client.Client, userdata: dict, message: mqtt_client.MQTTMessage):
        mqtt = ShapeContext.get_extension(MQTTClient)
        if not mqtt or not self.module:
            return
        
        config = mqtt.config
        subscription = next((s for s in config.subscriptions if s.topic == message.topic), None) if config else None

        if not subscription:
            return
        
        setattr(self.module, subscription.payload_reference, json.loads(message.payload))
        ShapeContext.call_mqtt_callbacks(subscription.function)
        setattr(self.module, subscription.payload_reference, None)

    def run(self):
        self._logger.info("Setup")
        self.setup()

        while not self._stop_event.is_set():
            if self.main() is False:
                break

            time.sleep(self.TICK)

        self.close()

    def main(self):
        try:
            return ShapeModule.run_function()
        except Exception as e:
            self._logger.error(e)
            ShapeContext.logging.error(str(e.with_traceback))

        return False

    def setup(self):
        try:
            ShapeModule.run_setup()
        except Exception as e:
            self._logger.error(e)
            ShapeContext.logging.error(str(e))
    
    def close(self):
        try:
            ShapeModule.run_close()
        except Exception as e:
            self._logger.error(e)

        ShapeContext.clear()

    def load_module(self, source: str):
        """
        reads file source and loads it as a module

        :param source: file to load
        :param module_name: name of module to register in sys.modules
        :return: loaded module
        """
        spec = importlib.util.spec_from_file_location(self.MODULE_NAME, source)
        self.module = importlib.util.module_from_spec(spec)  # type: ignore
        sys.modules[self.MODULE_NAME] = self.module
        spec.loader.exec_module(self.module)  # type: ignore


class ShapesExtension(ThreadedInterface[ShapeConfigWrapper, ShapeThread]):
    keyboard: KeyboardController
    current_id: UUID | None = None
    in_flight_log: DebugMessage | None = None

    _logger: logging.Logger

    @property
    def init_state_path(self) -> str:
        return path.join(self._config_path, "init_state.json")

    @property
    def shapes_file_path(self) -> str:
        return path.join(self._config_path, "programs")

    @property
    def can_run(self) -> bool:
        return True

    @property
    def shapes(self) -> list[ShapeConfig]:
        return self._config.shapes if self._config else []

    def post_init(self):
        self.hotkey_list = [("<ctrl>+", "ctrl"), ("<shift>+", "shift"), ("<alt>+", "alt"), ("<ctrl>+<alt>+", "ctrl+alt"), ("<ctrl>+<shift>+", "ctrl+shift")]        
        self.function_list = [("Left arrow", "<left>"), ("Right arrow", "<right>"), ("Up arrow", "<up>"), ("Down arrow", "<down>"), ("Del", "<delete>"), ("Esc", "<esc>"), ("Enter", "<enter>")] + [(F"f{k+1}", F"<f{k+1}>") for k in range(12)]

    def load_context(self, app: Flask):
        ShapeContext.set_extension(TSkinInterface.__name__, get_interface(TSkinInterface, app))
        ShapeContext.set_extension(BraccioInterface.__name__, get_interface(BraccioInterface, app))
        ShapeContext.set_extension(ZionInterface.__name__, get_interface(ZionInterface, app))
        ShapeContext.set_extension(Ros2Interface.__name__, get_interface(Ros2Interface, app))
        ShapeContext.set_extension(IronBoyInterface.__name__, get_interface(IronBoyInterface, app))
        ShapeContext.set_extension(FileManager.__name__, get_interface(FileManager, app))
        ShapeContext.set_extension(ChordLLMInterface.__name__, get_interface(ChordLLMInterface, app))
        ShapeContext.set_extension(ChordMLInterface.__name__, get_interface(ChordMLInterface, app))

    def get_log(self) -> DebugMessage | None:
        if self.in_flight_log:
            return self.in_flight_log
        
        try:
            self.in_flight_log = ShapeContext.logging.get_nowait()
            return self.in_flight_log
        except:
            return None
        
    def logging_read(self):
        self._logger.debug("Logging read acknowledged")
        if self.in_flight_log is None:
            return

        self.in_flight_log = None
        ShapeContext.logging.task_done()

    def get_shape_path(self, program_id: UUID) -> str:
        return path.join(self.shapes_file_path, program_id.hex)

    def get_shape_state_path(self, program_id: UUID) -> str:
        return path.join(self.get_shape_path(program_id), "state.json")

    def get_shape_code_path(self, program_id: UUID) -> str:
        return path.join(self.get_shape_path(program_id), "program.py")

    def get_state(self, program_id: UUID | None) -> dict:
        if program_id:
            try:
                state_file_path = self.get_shape_state_path(program_id)

                with open(state_file_path) as state_json_file:
                    return json.load(state_json_file)

            except FileNotFoundError:
                self._logger.error("Error: The file %s does not exist.", state_file_path)

            except json.JSONDecodeError:
                self._logger.error("Error: The file is not a valid JSON document.")

        with open(self.init_state_path) as state_json_file:
            return json.load(state_json_file)
    
    def get_code(self, program_id: UUID | None) -> str | None:
        if program_id:
            try:
                code_file_path = self.get_shape_code_path(program_id)

                with open(code_file_path) as state_json_file:
                    return state_json_file.read()

            except FileNotFoundError:
                self._logger.error("Error: The file %s does not exist.", code_file_path)

        return None

    def add(self, config: ShapeConfig, program: Program | None = None) -> bool:
        self.save_shape(config)

        if not program:
            program = self.get_shape()

        return self._save_files(config.id, program)

    def save_shape(self, config: ShapeConfig):
        """Inserts or replaces a shape in the configuration and persists it."""
        shapes = [config if s.id == config.id else s for s in self.shapes]

        if not any(s.id == config.id for s in shapes):
            shapes.append(config)

        if config.autostart:
            for s in shapes:
                if s.id != config.id:
                    s.autostart = False

        self.save_config(ShapeConfigWrapper(shapes=shapes))

    def update(self, config: ShapeConfig, program: Program) -> bool:
        if config.description == IMPORT_DESCRIPTION:
            config.description = ""

        self.save_shape(config)
        return self._save_files(config.id, program)

    def remove(self, program_id: UUID):
        self.save_config(ShapeConfigWrapper(shapes=[c for c in self.shapes if c.id != program_id]))

        shutil.rmtree(self.get_shape_path(program_id), ignore_errors=True)
        
    def create_export_folder(self, config: ShapeConfig, export_file_path: str) -> bool:
        try:

            config_output_path = path.join(export_file_path, "config.json")
            
            if not path.exists(export_file_path):
                makedirs(export_file_path)

            # source_python_file = path.join(self.get_shape_path(config.id), "program.py")
            source_state_file = path.join(self.get_shape_path(config.id), "state.json")

            with open(config_output_path, "w") as config_file:
                json.dump(config.toJSON(), config_file, indent=2)

            # shutil.copy(source_python_file, temp_file_path)
            shutil.copy(source_state_file, export_file_path)
            return True
        except Exception as e:
            self._logger.error("Error creating temp file for export: %s", e)
            return False
    
    def export(self, config: ShapeConfig) -> BytesIO:
        memory_file = BytesIO()

        with zipfile.ZipFile(memory_file, 'w', zipfile.ZIP_DEFLATED) as zf:
            with open(path.join(self.get_shape_path(config.id), "state.json")) as state:
                zf.writestr("state.json", state.read())
            
            zf.writestr("config.json", json.dumps(config.toJSON(), indent=2))

        memory_file.seek(0)
        return memory_file

    def unzip_file(self, zip_file_path, extract_to_path):
        """Unzips a zip file to a specified directory."""
        try:
            with zipfile.ZipFile(zip_file_path, 'r') as zip_ref:
                zip_ref.extractall(extract_to_path)
            return True, f"Successfully unzipped {zip_file_path} to {extract_to_path}"
        except FileNotFoundError:
            return False, f"Error: Zip file not found at '{zip_file_path}'"
        except zipfile.BadZipFile:
            return False, f"Error: '{zip_file_path}' is not a valid zip file"
        except Exception as e:
            return False, f"An error occurred during unzipping: {e}"
        
    def import_shape(self, file: FileStorage) -> tuple[ShapeConfig | None, str]:
        zip_bytes = file.read()
        zip_buffer = BytesIO(zip_bytes)
        
        try:
            with zipfile.ZipFile(zip_buffer, "r") as zf:
                file_list = zf.namelist()

                if "config.json" not in file_list or "state.json" not in file_list:
                    return None, "Invalid shape format"
                
                with zf.open("config.json") as config_file, zf.open("state.json") as state_file:
                    data = json.load(config_file)
                    config = ShapeConfig.FromJSON(data)

                    config.id = uuid4()
                    config.autostart = False
                    state_data = json.load(state_file)
                    program = Program(
                        state=state_data,
                        code=None,
                    )

                self.add(config, program)

                return config, f"Shape '{config.name}' imported successfully."
        except Exception as e:
            self._logger.error("Error importing shape: %s", e)
            return None, f"Error importing shape: {e}"

    def find_shape_by_id(self, config_id: UUID) -> ShapeConfig | None:
        return next(filter(lambda x: x.id == config_id, self.shapes), None)

    def find_shape_by_name(self, name: str) -> ShapeConfig | None:
        return next((c for c in self.shapes if c.name.strip().lower() == name.strip().lower()), None)

    def find_shape_by_name_and_not_id(self, name: str, config_id: UUID) -> ShapeConfig | None:
        return next((c for c in self.shapes if c.id != config_id and c.name.strip().lower() == name.strip().lower()), None)

    def get_shape_blocks(self) -> dict:
        tskin_interface = ShapeContext().get_extension(TSkinInterface)
        braccio_interface = ShapeContext().get_extension(BraccioInterface)
        zion_interface = ShapeContext().get_extension(ZionInterface)
        ros2_interface = ShapeContext().get_extension(Ros2Interface)
        ironboy_interface = ShapeContext().get_extension(IronBoyInterface)
        file_manager = ShapeContext().get_extension(FileManager)
        chords_llm = ShapeContext().get_extension(ChordLLMInterface)
        chords_ml = ShapeContext().get_extension(ChordMLInterface)

        return {
            "keyboard": {
                "mod_keys": self.hotkey_list,
                "func_keys": self.function_list,
            },
            "tskin": tskin_interface.get_shape_blocks() if tskin_interface else None,
            "zion": zion_interface.get_shape_blocks() if zion_interface else None,
            "braccio": braccio_interface.get_shape_blocks() if braccio_interface else None,
            "ironboy": ironboy_interface.get_shape_blocks() if ironboy_interface else None,
            "ros2": ros2_interface.get_shape_blocks() if ros2_interface else None,
            "file_manager": file_manager.get_shape_blocks() if file_manager else None,
            "chords_llm": chords_llm.get_shape_blocks() if chords_llm else None,
            "chords_ml": chords_ml.get_shape_blocks() if chords_ml else None,
            "ollama": OllamaInterface.get_shape_blocks()
        }
    
    def get_speech_block_config(self, tspeechobject: TSpeechObject) -> list:
        args = []

        for s in tspeechobject.t_speech:
            TSkinInterface.walk(args, s)

        return args

    def get_shape_config(self, config_id: UUID) -> ShapeConfig | None:
        return next((c for c in self.shapes if c.id == config_id), None)

    def get_first_or_default_config(self) -> ShapeConfig:
        return self.shapes[0] if self.shapes else ShapeConfig.Default()
    
    def get_shape(self, uuid: UUID | None = None) -> Program:
        return Program(
            state=self.get_state(uuid), 
            code=self.get_code(uuid)
        )

    def start(self, config_id: UUID) -> Tuple[bool, str]:
        if self.running:
            self.stop()

        _config = next((c for c in self.shapes if c.id == config_id), None)

        if not _config:
            return (False, "Config not found")

        current_program = self.get_shape(_config.id)
        
        if current_program.code is None:
            return (False, "Code not found")

        self.current_id = _config.id
        try:
            self.thread = ShapeThread(
                code_path=self.get_shape_code_path(_config.id), 
                app=_config,
            ) 
            self._logger.warning("Starting Shape %s, Autostart: %s", _config.name, _config.autostart)
            self.thread.start()
        except Exception as e:
            self._logger.error("Cannot start Shape %s", e)
            ShapeContext.clear()
            self.current_id = None
            if self.thread:
                try:
                    self.thread.stop()
                except:
                    pass
            self.thread = None
            return (False, str(e))
        return (True, "")
    
    def stop(self):
        ThreadedInterface.stop(self)
        # resettare il nome qui spegne lo shape, la shapeapp è gia spenta dal before_request
        self.current_id = None
        self.in_flight_log = None

    def _save_files(self, config_id: UUID, program: Program) -> bool:
        
        folder_path = self.get_shape_path(config_id)
        python_file_path = self.get_shape_code_path(config_id)
        state_file_path = self.get_shape_state_path(config_id)

        if not path.exists(folder_path):
            makedirs(folder_path)

        if program.code:
            with open(python_file_path, "w", newline="", encoding="utf-8") as python_file:
                python_file.write(program.code)

        with open(state_file_path, "w") as state_json_file:
            json.dump(program.state, state_json_file, indent=2)
        
        return True

    def autostart(self) -> bool:
        return False
        # config = next((c for c in self.config if c.autostart), None)

        # if not config:
        #     return False
        
        # if self.ironboy_interface:
        #     self.ironboy_interface.start()
        # if self.braccio_interface:
        #     self.braccio_interface.start()

        # status, error = self.start(config.id)

        # if not status:
        #     self._logger.error("Autostart of '%s' failed: %s", config.name, error)
        #     return False

        # self._logger.info("Shape '%s' autostarted", config.name)
        # return True
