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


import re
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


from tactigon_shapes.modules.shape.context import ShapeContext
from tactigon_shapes.modules.shape.module import ShapeModule, find_required_extensions
from tactigon_shapes.modules.shape.my_blocks import load_blocks
from tactigon_shapes.modules.shape.queue import LoggingQueue

from tactigon_shapes.extensions.extension import get_interface
from tactigon_shapes.extensions.workers import ThreadWorker
from tactigon_shapes.extensions.worker_extension import WorkerExtension
from tactigon_shapes.modules.shape.models import ShapeConfig, DebugMessage, Program, ShapeConfigWrapper
from tactigon_shapes.modules.braccio.extension import Braccio
from tactigon_shapes.modules.zion.extension import Zion
from tactigon_shapes.modules.tskin.extension import TSkin
from tactigon_shapes.modules.tskin.models import OneFingerGesture, TwoFingerGesture, TSpeechObject
from tactigon_shapes.modules.ironboy.extension import IronBoy
from tactigon_shapes.modules.ollama.extension import Ollama
from tactigon_shapes.modules.mqtt.extension import MQTT, mqtt_client
from tactigon_shapes.modules.ros2.extension import ROS2
from tactigon_shapes.modules.ros2.models import Ros2Subscription, RosMessage, get_message_data, import_message_type
from tactigon_shapes.modules.file_manager.extension import FileManager
from tactigon_shapes.modules.chords.extension import ChordLLM, ChordML

IMPORT_FOLDER_NAME = 'import'
IMPORT_DESCRIPTION = "Please click 'edit code' button and click save to generate the python code."

ShapeFunction = Callable[..., Any]


def message_problem(block: dict) -> str | None:
    """Why SHAPE cannot use the message of a block here: not installed, or with other fields."""
    try:
        message = import_message_type(block["message_type"])
    except ValueError as e:
        return str(e)
    if each := block.get("each"):
        item = re.fullmatch(r"sequence<(\w+/\w+)>", message.get_fields_and_field_types().get(each, ""))
        if not item:
            return f"{block['message_type']} has no list {each}"
        message = import_message_type(item[1])
    real = _message_values(message)
    declared = {f.get("path", f["name"]): f["type"] for f in block["fields"]}
    return None if real == declared else f"the fields of {block['message_type']} are {real}"


def _message_values(message: Any) -> dict[str, str]:
    """Every value of a message with its type, also inside other messages: {"id": "uint32", "p1.x": "int32"}"""
    names = {"boolean": "bool", "float": "float32", "double": "float64"}
    values = {}
    for name, kind in message.get_fields_and_field_types().items():
        if re.fullmatch(r"\w+/\w+", kind):
            values |= {f"{name}.{k}": v for k, v in _message_values(import_message_type(kind)).items()}
        else:
            values[name] = names.get(kind, kind)
    return values


class ShapeWorker(ThreadWorker):
    _app: ShapeConfig

    MODULE_NAME: str = "ShapeThreadModule"
    # TOUCH_DEBOUCE_TIME: float = 0.05
    TOUCH_DEBOUNCE_TIMEOUT: float = 0.2
    module: ModuleType

    def __init__(
            self, 
            app: ShapeConfig,
            code_path: str,
        ):
        self._app = app
        ShapeModule.reset()
        self.load_module(code_path)

        with open(code_path, encoding="utf-8") as f:
            required = find_required_extensions(f.read())

        ShapeContext.load(self._app, self.on_message, self.on_ros2_message, required)

        ThreadWorker.__init__(self)
    
    def on_ros2_message(self, message: RosMessage):      
        subscription = self._app.get_ros2_subscription(message.topic)
        
        if not subscription:
            return
        
        setattr(self.module, subscription.payload_reference, get_message_data(message.msg))
        ShapeContext.call_ros2_callbacks(subscription.function)
        setattr(self.module, subscription.payload_reference, None)
    
    def on_message(self, client: mqtt_client.Client, userdata: dict, message: mqtt_client.MQTTMessage):
        subscription = self._app.get_mqtt_subscription(message.topic)

        if not subscription:
            return
        
        setattr(self.module, subscription.payload_reference, json.loads(message.payload))
        ShapeContext.call_mqtt_callbacks(subscription.function)
        setattr(self.module, subscription.payload_reference, None)

    def run(self):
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
            ShapeContext.logging.error(str(e))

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


class Shape(WorkerExtension[ShapeConfigWrapper, ShapeWorker]):
    keyboard: KeyboardController
    current_id: UUID | None = None
    in_flight_log: DebugMessage | None = None

    @property
    def init_state_path(self) -> str:
        return path.join(self._config_path, "init_state.json")

    @property
    def shapes_file_path(self) -> str:
        return path.join(self._config_path, "programs")

    @property
    def my_blocks_path(self) -> str:
        return path.join(self._config_path, "my_blocks")

    @property
    def shapes(self) -> list[ShapeConfig]:
        return self._config.shapes if self._config else []

    def post_init(self):
        self.hotkey_list = [("<ctrl>+", "ctrl"), ("<shift>+", "shift"), ("<alt>+", "alt"), ("<ctrl>+<alt>+", "ctrl+alt"), ("<ctrl>+<shift>+", "ctrl+shift")]        
        self.function_list = [("Left arrow", "<left>"), ("Right arrow", "<right>"), ("Up arrow", "<up>"), ("Down arrow", "<down>"), ("Del", "<delete>"), ("Esc", "<esc>"), ("Enter", "<enter>")] + [(F"f{k+1}", F"<f{k+1}>") for k in range(12)]

    def load_context(self, app: Flask):
        ShapeContext.set_extension_safe(TSkin.__name__, get_interface(TSkin, app))
        ShapeContext.set_extension_safe(Braccio.__name__, get_interface(Braccio, app))
        ShapeContext.set_extension_safe(Zion.__name__, get_interface(Zion, app))
        ShapeContext.set_extension_safe(ROS2.__name__, get_interface(ROS2, app))
        ShapeContext.set_extension_safe(IronBoy.__name__, get_interface(IronBoy, app))
        ShapeContext.set_extension_safe(FileManager.__name__, get_interface(FileManager, app))
        ShapeContext.set_extension_safe(ChordLLM.__name__, get_interface(ChordLLM, app))
        ShapeContext.set_extension_safe(ChordML.__name__, get_interface(ChordML, app))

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
        tskin_interface = ShapeContext().get_extension(TSkin)
        braccio_interface = ShapeContext().get_extension(Braccio)
        zion_interface = ShapeContext().get_extension(Zion)
        ros2_interface = ShapeContext().get_extension(ROS2)
        ironboy_interface = ShapeContext().get_extension(IronBoy)
        file_manager = ShapeContext().get_extension(FileManager)
        chords_llm = ShapeContext().get_extension(ChordLLM)
        chords_ml = ShapeContext().get_extension(ChordML)

        my_blocks, my_blocks_errors = load_blocks(self.my_blocks_path, message_problem)
        for error in my_blocks_errors:
            self._logger.warning("User block refused: %s", error)

        return {
            "my_blocks": my_blocks,
            "my_blocks_errors": my_blocks_errors,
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
            "ollama": Ollama.get_shape_blocks()
        }
    
    def get_speech_block_config(self, tspeechobject: TSpeechObject) -> list:
        args = []

        for s in tspeechobject.t_speech:
            TSkin.walk(args, s)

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

    def create_worker(self, config: ShapeConfigWrapper) -> ShapeWorker:
        shape = next((s for s in config.shapes if s.id == self.current_id), None)

        if not shape:
            raise ValueError(f"Configuration not found for {self.current_id}")

        self._logger.info(f"Starting Shape {shape.name}")
        return ShapeWorker(
            app=shape,
            code_path=self.get_shape_code_path(shape.id),
        )

    def start_shape(self, config_id: UUID) -> Tuple[bool, str]:
        if self.running:
            self.stop()

        if not self.find_shape_by_id(config_id):
            return (False, "Config not found")

        if self.get_code(config_id) is None:
            return (False, "Code not found")

        self.current_id = config_id
        try:
            self.start()
        except Exception as e:
            self._logger.error("Cannot start Shape %s", e)
            ShapeContext.clear()
            self.stop()
            return (False, str(e))

        return (True, "")

    def stop(self):
        super().stop()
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
        config = next((c for c in self.shapes if c.autostart), None)

        if not config:
            return False

        status, error = self.start_shape(config.id)

        if not status:
            self._logger.error("Autostart of '%s' failed: %s", config.name, error)
        else:
            self._logger.info("Shape '%s' autostarted", config.name)
        
        return status
