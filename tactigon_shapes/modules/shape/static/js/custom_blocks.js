/********************************************************************************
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

const RECORDING_BASE_PATH = "Recordings";
const DEFAULT_OPTIONS = [["---", ""]]

function get_options_safe(arr) {
    if (Array.isArray(arr) && arr.length > 0){
        return arr;
    }

    return DEFAULT_OPTIONS;
}


function loadCustomBlocks(data) {
    loadShapesBlocks();
    loadTSkinBlocks(data.tskin);
    loadSpeechBlocks(data.tskin);
    loadKeyboardBlocks(data.keyboard);
    loadZionBlocks(data.zion);
    loadRos2Blocks(data.ros2);
    loadIronBoyBlocks(data.ironboy);
    loadOllamaBlocks(data.ollama);
    loadMQTTBlocks();
    loadMCPBlocks();
    loadDictionaryBlocks();
    loadCameraBlocks();
    loadChordsBlocks(data.chords_ml, data.chords_llm, data.file_manager);
    
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "tactigon_shape_function",
            "message0": "Loop %1 do %2",
            "args0": [
                {
                    "type": "input_dummy",
                    "name": ""
                },
                {
                    "type": "input_statement",
                    "name": "BODY"
                }
            ],
            "colour": 230,
            "tooltip": "Main function",
            "helpUrl": ""
        },
        {
            "type": "tactigon_shape_setup",
            "message0": "Setup %1 do %2",
            "args0": [
                {
                    "type": "input_dummy",
                    "name": ""
                },
                {
                    "type": "input_statement",
                    "name": "setup_code"
                }
            ],
            "inputsInline": false,
            "colour": 230,
            "tooltip": "Setup function",
            "helpUrl": ""
        },
        {
            "type": "tactigon_shape_close",
            "message0": "Close %1 do %2",
            "args0": [
                {
                    "type": "input_dummy",
                    "name": ""
                },
                {
                    "type": "input_statement",
                    "name": "setup_code"
                }
            ],
            "inputsInline": false,
            "colour": 230,
            "tooltip": "Setup function",
            "helpUrl": ""
        }
    ]);
    Blockly.common.defineBlocks(blocksDefinitions);
}

function loadShapesBlocks() {
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "shapes_stop",
            "message0": "Stop shape",
            "args0": [],
            "previousStatement": null,
            "colour": "#EB6152",
            "tooltip": "Stop shape execution",
            "helpUrl": "",
        },
        {
            "type": "shapes_sleep",
            "message0": "Sleep for %1 seconds",
            "args0": [
                {
                    "type": "input_value",
                    "name": "NUM",
                    "check": "Number",
                }
            ],
            "previousStatement": null,
            "nextStatement": null,
            "colour": "#EB6152",
            "tooltip": "Sleep for given seconds",
            "helpUrl": "",
        },
        {
            "type": "tactigon_shape_debug",
            "message0": "Debug %1",
            "args0": [
                {
                    "type": "input_value",
                    "name": "TEXT"
                }
            ],
            "previousStatement": null,
            "nextStatement": null,
            "colour": "#7BAF1E",
            "tooltip": "Send a message to the terminal",
            "helpUrl": ""
        }
    ]);

    Blockly.common.defineBlocks(blocksDefinitions);
}

function loadDictionaryBlocks() {
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "get_dict_property",
            "message0": "Get item %1 from dictionary %2",
            "args0": [
                {
                    "type": "input_value",
                    "name": "key",
                    "check": "String"
                },
                {
                    "type": "input_value",
                    "name": "dictionary"
                }
            ],
            "output": null,
            "colour": '#636363',
            "tooltip": "Get the value for a key in a dictionary",
            "helpUrl": "",
            "inputsInline": true
        },
        {
            "type": "dict_builder",
            "message0": "Create map %1",
            "args0": [
                {
                    "type": "input_statement",
                    "name": "PAIRS"
                }
            ],
            "output": "Dict",
            "colour": "#636363",
            "tooltip": "Create a dictionary",
        },
        {
            "type": "dict_pair",
            "message0": "Key %1 value %2",
            "args0": [
                {
                    "type": "input_value",
                    "name": "dict_key",
                    "check": "String"
                },
                {
                    "type": "input_value",
                    "name": "dict_value"
                }
            ],
            "previousStatement": null,
            "nextStatement": null,
            "colour": "#636363",
            "tooltip": "Create a key-value pair for a dictionary",
        },
        {
            "type": "dict_to_json",
            "message0": "jsonify %1",
            "args0": [
                {
                    "type": "input_value",
                    "name": "dict",
                    "check": "Dict"
                }
            ],
            "output": "JSONString",
            "colour": "#636363",
            "tooltip": "Convert dictionary into json string",
            "inputsInline": true
        },
        {
            "type": "json_to_dict",
            "message0": "Dict from json %1",
            "args0": [
                {
                    "type": "input_value",
                    "name": "json",
                    "check": "String"
                }
            ],
            "output": "Dict",
            "colour": "#636363",
            "tooltip": "Convert json string into dictionary",
            "inputsInline": true
        }
    ]);

    Blockly.common.defineBlocks(blocksDefinitions);
}

function loadTSkinBlocks(tskin) {
    Blockly.Blocks['tskin_gesture_list'] = {
        init: function () {
            this.jsonInit({
                "type": "tskin_gesture_list",
                "message0": "%1 gesture",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "gesture",
                        "options": get_options_safe(tskin?.gestures)
                    }
                ],
                "output": "Boolean",
                "colour": "#EB6152",
                "tooltip": "Possible gesture found by Tactigon Skin",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['tskin_touch_list'] = {
        init: function () {
            this.jsonInit({
                "type": "tskin_touch_list",
                "message0": "%1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "touch",
                        "options": get_options_safe(tskin?.taps)
                    }
                ],
                "output": "Boolean",
                "colour": "#EB6152",
                "tooltip": "Get Tactigon Skin touchpad gesture",
                "helpUrl": ""
            });
        }
    };


    Blockly.Blocks['tskin_take_angle'] = {
        init: function () {
            this.jsonInit({
                "type": "tskin_take_angle",
                "message0": "take  %1 angle",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "angle",
                        "options": [
                            [
                                "Roll",
                                "roll"
                            ],
                            [
                                "Pitch",
                                "pitch"
                            ],
                            [
                                "Yaw",
                                "yaw"
                            ]
                        ]
                    }
                ],
                "output": "Number",
                "colour": "#EB6152",
                "tooltip": "Get Tactigon Skin rotation angle",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['tskin_take_gyro'] = {
        init: function () {
            this.jsonInit({
                "type": "tskin_take_gyro",
                "message0": "take  %1 gyro",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "gyro",
                        "options": [
                            [
                                "x-axis",
                                "x"
                            ],
                            [
                                "y-axis",
                                "y"
                            ],
                            [
                                "z-axis",
                                "z"
                            ]
                        ]
                    }
                ],
                "output": "Number",
                "colour": "#EB6152",
                "tooltip": "Get Tactigon Skin gyroscopic axis",
                "helpUrl": ""
            });
        }
    };
}

function loadSpeechBlocks(tskin) {
    let args = [];
    let message = "Voice command:";

    if (Array.isArray(tskin?.speech)) {
        for (let i = 0; i < tskin.speech.length; i++) {
            message += " %" + (i + 1);

            if (i == 0) {
                const initialOptions = tskin.speech[i]?._init_;

                args.push({
                    "type": "field_dropdown",
                    "name": "FIELD_0",
                    "options": Array.isArray(initialOptions)
                        ? initialOptions.map(k => [k, k])
                        : [["---", ""]]
                });
            } else {
                let optionMapping = {};

                Object.keys(tskin.speech[i] || {}).forEach(element => {
                    const values = tskin.speech[i][element];

                    if (Array.isArray(values)) {
                        optionMapping[element] = values.map(k => [k, k]);
                    } else {
                        console.warn(
                            `Expected an array for speechs[${i}]["${element}"]:`,
                            values
                        );
                        optionMapping[element] = [];
                    }
                });

                args.push({
                    "type": "field_dependent_dropdown",
                    "name": "FIELD_" + i,
                    "parentName": "FIELD_" + (i - 1),
                    "optionMapping": optionMapping,
                    'defaultOptions': [['---', '']],
                });
            }
        }
    } 

    Blockly.Blocks['tskin_listen'] = {
        init: function () {
            this.jsonInit({
                "type": "tskin_listen",
                "message0": message,
                'args0': args,
                "output": "Array",
                "colour": "#EB6152",
                "tooltip": "Use Tactigon Skin to listen for commands",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['tskin_record'] = {
        init: function () {
            this.jsonInit({
                "type": "tskin_record",
                "message0": "Record on %1 for %2 seconds",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "filename",
                        "check": "String"
                    },
                    {
                        "type": "input_value",
                        "name": "seconds",
                        "check": "Number"
                    }
                ],
                "previousStatement": null,
                "nextStatement": null,
                "colour": "#EB6152",
                "tooltip": "Use Tactigon Skin to record audio",
                "helpUrl": ""
            });
        }
    };

    // Blockly.Blocks['tskin_play'] = {
    //     init: function () {
    //         this.jsonInit({
    //             "type": "tskin_play",
    //             "message0": "Play file audio %1",
    //             "args0": [
    //                 {
    //                     "type": "input_value",
    //                     "name": "filename",
    //                     "check": "String"
    //                 }
    //             ],
    //             "previousStatement": null,
    //             "nextStatement": null,
    //             "colour": "#EB6152",
    //             "tooltip": "Use Tactigon Skin to play audio",
    //             "helpUrl": ""
    //         });
    //     }
    // };
}

function loadKeyboardBlocks(keyboard) {
    Blockly.Blocks['keyboard_press'] = {
        init: function () {
            this.jsonInit({
                "type": "keyboard_press",
                "message0": "Press %1",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "NAME",
                        "check": "KeyboardShortcut"
                    }
                ],
                "previousStatement": null,
                "nextStatement": null,
                "colour": "#7F7F7F",
                "tooltip": "Press a key on the keyboard",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['keyboard_funckey'] = {
        init: function () {
            this.jsonInit({
                "type": "keyboard_funckey",
                "message0": "Fn Key: %1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "function_key",
                        "options": get_options_safe(keyboard?.func_keys)
                    }
                ],
                "output": "KeyboardShortcut",
                "colour": "#7F7F7F",
                "tooltip": "Enter a single function key",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['keyboard_mod_plus_funckey'] = {
        init: function () {
            this.jsonInit({
                "type": "keyboard_mod_plus_funckey",
                "message0": "Mod %1 + Fn Key %2",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "mod_key",
                        "options": get_options_safe(keyboard?.mod_keys)
                    },
                    {
                        "type": "field_dropdown",
                        "name": "function_key",
                        "options": get_options_safe(keyboard?.func_keys)
                    }
                ],
                "output": "KeyboardShortcut",
                "colour": "#7F7F7F",
                "tooltip": "Combination of a modifier key and a function key",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['keyboard_mod_plus_mod_plus_funckey'] = {
        init: function () {
            this.jsonInit({
                "type": "keyboard_mod_plus_mod_plus_funckey",
                "message0": "Mod %1 + Mod %2 + Fn Key %3",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "mod_key_1",
                        "options": get_options_safe(keyboard?.mod_keys)
                    },
                    {
                        "type": "field_dropdown",
                        "name": "mod_key_2",
                        "options": get_options_safe(keyboard?.mod_keys)
                    },
                    {
                        "type": "field_dropdown",
                        "name": "function_key",
                        "options": get_options_safe(keyboard?.func_keys)
                    }
                ],
                "output": "KeyboardShortcut",
                "colour": "#7F7F7F",
                "tooltip": "Combination of 2 modifier keys and a function key",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['keyboard_key'] = {
        init: function () {
            this.jsonInit({
                "type": "keyboard_key",
                "message0": "Key: %1",
                "args0": [
                    {
                        "type": "field_input",
                        "name": "LETTER",
                        "text": "a"
                    }
                ],
                "output": "KeyboardShortcut",
                "colour": "#7F7F7F",
                "tooltip": "Enter a single keyboard letter",
                "helpUrl": ""
            })

            var field = this.getField('LETTER');
            field.setValidator(this.validateLetter);
        },
        validateLetter: function (newValue) {
            if (newValue.length === 1 && /^[a-zA-Z0-9]$/.test(newValue)) {
                return newValue.toLowerCase(); // Convert to uppercase for consistency
            }
            return null; // Invalid input
        }
    };

    Blockly.Blocks['keyboard_mod_plus_key'] = {
        init: function () {
            this.jsonInit({
                "type": "keyboard_mod_plus_key",
                "message0": "Mod Key %1 + Key %2",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "mod_key",
                        "options": get_options_safe(keyboard?.mod_keys)
                    },
                    {
                        "type": "field_input",
                        "name": "LETTER",
                        "text": "a"
                    }
                ],
                "output": "KeyboardShortcut",
                "colour": "#7F7F7F",
                "tooltip": "Combination of a modifier key and a letter",
                "helpUrl": ""
            });
            var field = this.getField('LETTER');
            field.setValidator(this.validateLetter);
        },
        validateLetter: function (newValue) {
            if (newValue.length === 1 && /^[a-zA-Z]$/.test(newValue)) {
                return newValue.toLowerCase(); // Convert to uppercase for consistency
            }
            return null; // Invalid input
        }
    };

    Blockly.Blocks['keyboard_mod_plus_mod_plus_key'] = {
        init: function () {
            this.jsonInit({
                "type": "keyboard_mod_plus_mod_plus_key",
                "message0": "Mod Key %1 + Mod Key %2 + Key %3",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "mod_key_1",
                        "options": get_options_safe(keyboard?.mod_keys)
                    },
                    {
                        "type": "field_dropdown",
                        "name": "mod_key_2",
                        "options": get_options_safe(keyboard?.mod_keys)
                    },
                    {
                        "type": "field_input",
                        "name": "LETTER",
                        "text": "a"
                    }
                ],
                "output": "KeyboardShortcut",
                "colour": "#7F7F7F",
                "tooltip": "Combination of 2 modifier keys and a letter",
                "helpUrl": ""
            });

            var field = this.getField('LETTER');
            field.setValidator(this.validateLetter);
        },
        validateLetter: function (newValue) {
            if (newValue.length === 1 && /^[a-zA-Z]$/.test(newValue)) {
                return newValue.toLowerCase(); // Convert to uppercase for consistency
            }
            return null; // Invalid input
        }
    };
}

function loadZionBlocks(zion) {
    Blockly.Blocks['device_list'] = {
        init: function () {
            this.jsonInit({
                "type": "device_list",
                "message0": "Device %1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "device",
                        "options": zion.devices
                    }
                ],
                "output": "ZionDevice",
                "colour": "#EB6152",
                "tooltip": "Devices from Zion",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['scope_list'] = {
        init: function () {
            this.jsonInit({
                "type": "scope_list",
                "message0": "Scope %1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "scope",
                        "options": zion.scopes
                    }
                ],
                "output": "ZionScope",
                "colour": "#EB6152",
                "tooltip": "Attribute scope from Zion",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['alarm_severity_list'] = {
        init: function () {
            this.jsonInit({
                "type": "alarm_severity_list",
                "message0": "Alarm severity %1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "severity",
                        "options": zion.alarmSeverity
                    }
                ],
                "output": "ZionAlarmSeverity",
                "colour": "#EB6152",
                "tooltip": "Alarm severity from Zion",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['alarm_search_status_list'] = {
        init: function () {
            this.jsonInit({
                "type": "alarm_search_status_list",
                "message0": "Alarm search status %1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "search_status",
                        "options": zion.alarmSearchStatus
                    }
                ],
                "output": "ZionAlarmSeachStatus",
                "colour": "#EB6152",
                "tooltip": "Alarm search status from Zion",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['delete_device_attr'] = {
        init: function () {
            this.jsonInit({
                "type": "delete_device_attr",
                "tooltip": "delete attribute from device",
                "helpUrl": "",
                "message0": "Delete Attribute from device: %1 Scope %2 Key %3",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "device",
                        "check": "ZionDevice"
                    },
                    {
                        "type": "input_value",
                        "name": "scope",
                        "check": "ZionScope"
                    },
                    {
                        "type": "input_value",
                        "name": "key",
                        "check": "String"
                    }
                ],
                "output": "Dictionary",
                "colour": '#6665DD'

            });
        }
    };

    Blockly.Blocks['device_last_telemetry'] = {
        init: function () {
            this.jsonInit({
                "type": "device_last_telemetry",
                "message0": "Get device last telemetry %1 (Optional) filter key %2",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "device",
                        "check": "ZionDevice"
                    },
                    {
                        "type": "input_value",
                        "name": "keys",
                        "check": "String"
                    }
                ],
                "output": "Dictionary",
                "colour": '#6665DD',
                "tooltip": "Get last telemetry from device",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['device_attr'] = {
        init: function () {
            this.jsonInit({
                "type": "device_attr",
                "message0": "Get device attribute %1 Scope %2 (Optional) filter key %3",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "device",
                        "check": "ZionDevice"
                    },
                    {
                        "type": "input_value",
                        "name": "scope",
                        "check": "ZionScope"
                    },
                    {
                        "type": "input_value",
                        "name": "keys",
                        "check": "String"
                    }
                ],
                "output": "Dictionary",
                "colour": '#6665DD',
                "tooltip": "Get last telemetry from device",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['device_alarm'] = {
        init: function () {
            this.jsonInit({
                "type": "device_alarm",
                "message0": "Get device alarm %1 Severity %2 Search status %3",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "device",
                        "check": "ZionDevice"
                    },
                    {
                        "type": "input_value",
                        "name": "severity",
                        "check": "ZionAlarmSeverity"
                    },
                    {
                        "type": "input_value",
                        "name": "search_status",
                        "check": "ZionAlarmSeachStatus"
                    }
                ],
                "output": "Array",
                "colour": '#6665DD',
                "tooltip": "Get last telemetry from device",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['send_device_last_telemetry'] = {
        init: function () {
            this.jsonInit({
                "type": "send_device_last_telemetry",
                "message0": "Update telemetry %1 Key %2 Value %3",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "device",
                        "check": "ZionDevice"
                    },
                    {
                        "type": "input_value",
                        "name": "key",
                        "check": "String"
                    },
                    {
                        "type": "input_value",
                        "name": "payload",
                    }
                ],
                "output": "Boolean",
                "colour": '#6665DD',
                "tooltip": "Send telemetry to device",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['send_device_attr'] = {
        init: function () {
            this.jsonInit({
                "type": "send_device_last_telemetry",
                "message0": "Update attribute of device %1 Scope %2 Key %3 Value %4",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "device",
                        "check": "ZionDevice"
                    },
                    {
                        "type": "input_value",
                        "name": "scope",
                        "check": "ZionScope"
                    },
                    {
                        "type": "input_value",
                        "name": "key",
                        "check": "String"
                    },
                    {
                        "type": "input_value",
                        "name": "payload",
                    }
                ],
                "output": "Boolean",
                "colour": '#6665DD',
                "tooltip": "Send attribute to device",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['send_device_alarm'] = {
        init: function () {
            this.jsonInit({
                "type": "send_device_last_telemetry",
                "message0": "Create or update alarm on device %1 alarm %2",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "device",
                        "check": "ZionDevice"
                    },
                    {
                        "type": "input_value",
                        "name": "name",
                        "check": "String"
                    }
                ],
                "output": "Boolean",
                "colour": '#6665DD',
                "tooltip": "Create or update alarm on device",
                "helpUrl": ""
            });
        }
    };
}

function loadRos2Blocks(ros2blocks) {
    const BRACCIO_WRIST_OPTIONS = get_options_safe(ros2blocks?.braccio?.wrist);
    const BRACCIO_GRIPPER_OPTIONS = get_options_safe(ros2blocks?.braccio?.gripper);

    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "ros2_command",
            "message0": "ros2 run %1",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "command",
                    "options": ros2blocks.commands.length > 0 ? ros2blocks.commands : DEFAULT_OPTIONS,
                }
            ],
            "previousStatement": null,
            "nextStatement": null,
            "tooltip": "Start a ROS 2 process",
            "helpUrl": "",
            "colour": 225
        },
        {
            "type": "ros2_subscribe",
            "message0": "On topic %1 type %2 get values in %3",
            "args0": [
                {
                    "type": "input_value",
                    "name": "topic",
                    "check": "String"
                },
                {
                    "type": "input_value",
                    "name": "message_type",
                    "check": "GenericRos2MessageType"
                },
                {
                    "type": "field_variable",
                    "name": "var_name",
                    "variable": "payload"
                }
            ],
            "message1": "do %1",
            "args1": [
                {
                    "type": "input_statement",
                    "name": "function"
                }
            ],
            "tooltip": "Subscribe to a ROS 2 topic and trigger the call on message event",
            "helpUrl": "",
            "colour": 225
        },
        {
            "type": "ros2_message_type",
            "message0": "Type %1",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "message_type",
                    "options": ros2blocks.default_types
                }
            ],
            "output": "GenericRos2MessageType",
            "tooltip": "Select a ROS 2 message type",
            "helpUrl": "",
            "colour": 225
        },
        {
            "type": "ros2_publish",
            "message0": "Publish message %1 on topic %2",
            "args0": [
                {
                    "type": "input_value",
                    "name": "message_type",
                    "check": "Ros2MessageType"
                },
                {
                    "type": "input_value",
                    "name": "topic",
                    "check": "String"
                }
            ],
            "tooltip": "Publish a message to a ROS 2 topic",
            "helpUrl": "",
            "previousStatement": null,
            "nextStatement": null,
            "colour": 225
        },
        {
            "type": "ros2_message_String",
            "message0": "String(data=%1)",
            "args0": [
                {
                    "type": "input_value",
                    "name": "data",
                    "check": "String"
                }
            ],
            "output": "Ros2MessageType",
            "tooltip": "Create a ROS 2 String message",
            "helpUrl": "",
            "colour": 225
        },
        {
            "type": "ros2_message_Bool",
            "message0": "Bool(data=%1)",
            "args0": [
                {
                    "type": "input_value",
                    "name": "data",
                    "check": "Boolean"
                }
            ],
            "output": "Ros2MessageType",
            "tooltip": "Create a ROS 2 Bool message",
            "helpUrl": "",
            "colour": 225
        },
        {
            "type": "ros2_message_Int64",
            "message0": "Int64(data=%1)",
            "args0": [
                {
                    "type": "input_value",
                    "name": "data",
                    "check": "Number"
                }
            ],
            "output": "Ros2MessageType",
            "tooltip": "Create a ROS 2 Int64 message",
            "helpUrl": "",
            "colour": 225
        },
        {
            "type": "ros2_message_Float64",
            "message0": "Float64(data=%1)",
            "args0": [
                {
                    "type": "input_value",
                    "name": "data",
                    "check": "Number"
                }
            ],
            "output": "Ros2MessageType",
            "tooltip": "Create a ROS 2 Float64 message",
            "helpUrl": "",
            "colour": 225
        },
        {
            "type": "ros2_message_BraccioCommand",
            "message0": "BraccioCommand x=%1 y=%2 z=%3 wrist=%4 gripper=%5",
            "args0": [
                {
                    "type": "input_value",
                    "name": "x",
                    "check": "Number"
                },
                {
                    "type": "input_value",
                    "name": "y",
                    "check": "Number"
                },
                {
                    "type": "input_value",
                    "name": "z",
                    "check": "Number"
                },
                {
                    "type": "field_dropdown",
                    "name": "wrist_state",
                    "options": BRACCIO_WRIST_OPTIONS
                },
                {
                    "type": "field_dropdown",
                    "name": "gripper_state",
                    "options": BRACCIO_GRIPPER_OPTIONS
                }
            ],
            "inputsInline": true,
            "output": "Ros2MessageType",
            "tooltip": "Move Braccio to the given position with the given wrist and gripper state",
            "helpUrl": "",
            "colour": "#cb6434"
        },
        {
            "type": "ros2_message_BraccioMove",
            "message0": "BraccioMove x=%1 y=%2 z=%3",
            "args0": [
                {
                    "type": "input_value",
                    "name": "x",
                    "check": "Number"
                },
                {
                    "type": "input_value",
                    "name": "y",
                    "check": "Number"
                },
                {
                    "type": "input_value",
                    "name": "z",
                    "check": "Number"
                }
            ],
            "inputsInline": true,
            "output": "Ros2MessageType",
            "tooltip": "Move Braccio to the given position. Wrist and gripper are unchanged",
            "helpUrl": "",
            "colour": "#cb6434"
        },
        {
            "type": "ros2_message_BraccioWrist",
            "message0": "BraccioWrist %1",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "wrist_state",
                    "options": BRACCIO_WRIST_OPTIONS
                }
            ],
            "output": "Ros2MessageType",
            "tooltip": "Change the Braccio wrist only",
            "helpUrl": "",
            "colour": "#cb6434"
        },
        {
            "type": "ros2_message_BraccioGripper",
            "message0": "BraccioGripper %1",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "gripper_state",
                    "options": BRACCIO_GRIPPER_OPTIONS
                }
            ],
            "output": "Ros2MessageType",
            "tooltip": "Change the Braccio gripper only",
            "helpUrl": "",
            "colour": "#cb6434"
        },
        {
            "type": "ros2_message_BraccioHome",
            "message0": "BraccioHome",
            "output": "Ros2MessageType",
            "tooltip": "Move Braccio to the home position",
            "helpUrl": "",
            "colour": "#cb6434"
        },
        {
            "type": "ros2_message_BraccioOn",
            "message0": "BraccioOn",
            "output": "Ros2MessageType",
            "tooltip": "Turn Braccio motors on",
            "helpUrl": "",
            "colour": "#cb6434"
        },
        {
            "type": "ros2_message_BraccioOff",
            "message0": "BraccioOff",
            "output": "Ros2MessageType",
            "tooltip": "Turn Braccio motors off",
            "helpUrl": "",
            "colour": "#cb6434"
        },
        {
            "type": "ros2_topic_list",
            "tooltip": "Returns a list of the ROS2 active topics",
            "helpUrl": "",
            "message0": "List ROS2 Topics",
            "output": "Array",
            "colour": 225
        },
        {
            "type": "ros2_node_list",
            "tooltip": "Returns a list of the ROS2 active nodes",
            "helpUrl": "",
            "message0": "List ROS2 Nodes",
            "output": "Array",
            "colour": 225
        },
        {
            "type": "ros2_node_ready",
            "tooltip": "",
            "helpUrl": "",
            "message0": "Is ROS2 node ready",
            "output": null,
            "colour": 225,
            "inputsInline": false
        }

    ]);

    Blockly.common.defineBlocks(blocksDefinitions);
}

function loadIronBoyBlocks(ironboy) {
    Blockly.Blocks['ironboy_command'] = {
        init: function () {
            this.jsonInit({
                "type": "ironboy_command",
                "tooltip": "Send Iron Boy command",
                "helpUrl": "Send a move command to Iron Boy",
                "message0": "Send command %1 execute for %2 times",
                "args0": [
                    {
                        "type": "input_value",
                        "name": "command",
                        "check": "IronBoyCommand"
                    },
                    {
                        "type": "input_value",
                        "name": "reps",
                        "check": "Number"
                    }
                ],
                "previousStatement": null,
                "nextStatement": null,
                "colour": 30,
                "inputsInline": true
            });
        }

    }

    Blockly.Blocks['command_list'] = {
        init: function () {
            this.jsonInit({
                "type": "command_list",
                "message0": "Command %1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "command",
                        "options": ironboy.commands
                    }
                ],
                "output": "IronBoyCommand",
                "colour": "#EB6152",
                "tooltip": "Select an Iron Boy movement command",
                "helpUrl": ""
            });
        }
    };
}

function loadOllamaBlocks(ollama) {
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "ollama_prompt",
            "message0": "AI prompt %1",
            "args0": [
                {
                    "type": "input_value",
                    "name": "prompt"
                }
            ],
            "output": "String",
            "colour": "#EB6152",
            "tooltip": "AI response from Ollama",
            "helpUrl": ""
        },
        {
            "type": "ollama_chat_message_role",
            "message0": "AI role %1",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "scope",
                    "options": ollama.roles
                }
            ],
            "output": "OllamaChatRole",
            "colour": "#EB6152",
            "tooltip": "",
            "helpUrl": ""
        },
        {
            "type": "ollama_chat",
            "message0": "AI chat message %1",
            "args0": [
                {
                    "type": "input_value",
                    "name": "messages",
                }
            ],
            "output": "String",
            "colour": "#EB6152",
            "tooltip": "",
            "helpUrl": ""
        },
        {
            "type": "ollama_chat_message",
            "message0": "AI chat message %1 %2",
            "args0": [
                {
                    "type": "input_value",
                    "name": "role",
                    "check": "OllamaChatRole"
                },
                {
                    "type": "input_value",
                    "name": "content",
                }
            ],
            "output": "OllamaChatMessage",
            "colour": "#EB6152",
            "tooltip": "",
            "helpUrl": ""
        }        

    ]);

    Blockly.common.defineBlocks(blocksDefinitions);
}

function loadMQTTBlocks() {
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "mqtt_subscribe",
            "message0": "On message from %1 get values in %2",
            "args0": [
                {
                    "type": "input_value",
                    "name": "topic",
                    "check": "String"
                },
                {
                    "type": "field_variable",
                    "name": "var_name",
                    "variable": "payload"
                }
            ],
            "message1": "do %1",
            "args1": [
                {
                    "type": "input_statement",
                    "name": "function"
                }
            ],
            "tooltip": "Subscribe to a topic and trigger the call on message event",
            "helpUrl": "",
            "colour": 225
        },
        {
            "type": "mqtt_publish",

            "message0": "publish payload %1 on topic %2",
            "args0": [
                {
                    "type": "input_value",
                    "name": "payload"
                },
                {
                    "type": "input_value",
                    "name": "topic",
                    "check": "String"
                }
            ],
            "tooltip": "publish a message to a topic",
            "helpUrl": "",
            "previousStatement": null,
            "nextStatement": null,
            "colour": 225
        },
        {
            "type": "mqtt_register",
            "tooltip": "",
            "helpUrl": "",
            "message0": "Register the device",
            "args0": [],
            "previousStatement": null,
            "nextStatement": null,
            "colour": 225
        },
        {
            "type": "mqtt_unregister",
            "tooltip": "",
            "helpUrl": "",
            "message0": "Unregister the device",
            "args0": [],
            "previousStatement": null,
            "nextStatement": null,
            "colour": 225
        }

    ]);

    Blockly.common.defineBlocks(blocksDefinitions);
}

function loadMCPBlocks() {
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "mcp_tool",
            "message0": "MCP tool %1",
            "args0": [
                {
                    "type": "field_input",
                    "name": "NAME",
                    "text": "my_tool"
                }
            ],
            "message1": "description %1",
            "args1": [
                {
                    "type": "field_input",
                    "name": "DESCRIPTION",
                    "text": ""
                }
            ],
            "message2": "parameters %1",
            "args2": [
                {
                    "type": "input_statement",
                    "name": "PARAMS",
                    "check": "mcp_tool_param"
                }
            ],
            "message3": "do %1",
            "args3": [
                {
                    "type": "input_statement",
                    "name": "BODY"
                }
            ],
            "message4": "return %1",
            "args4": [
                {
                    "type": "input_value",
                    "name": "RETURN",
                    "align": "RIGHT"
                }
            ],
            "colour": "#2f8f83",
            "tooltip": "Define a tool exposed by the MCP server while the shape is running",
            "helpUrl": ""
        },
        {
            "type": "mcp_tool_param",
            "message0": "parameter %1 type %2 description %3",
            "args0": [
                {
                    "type": "field_input",
                    "name": "NAME",
                    "text": "param"
                },
                {
                    "type": "field_dropdown",
                    "name": "TYPE",
                    "options": [
                        ["text", "str"],
                        ["number", "float"],
                        ["integer", "int"],
                        ["boolean", "bool"],
                        ["list", "list"],
                        ["dictionary", "dict"]
                    ]
                },
                {
                    "type": "field_input",
                    "name": "DESCRIPTION",
                    "text": ""
                }
            ],
            "previousStatement": "mcp_tool_param",
            "nextStatement": "mcp_tool_param",
            "colour": "#2f8f83",
            "tooltip": "Tool parameter, usable as a variable inside the tool",
            "helpUrl": "",
            "extensions": ["mcp_tool_param_variable"]
        }
    ]);

    if (!Blockly.Extensions.isRegistered('mcp_tool_param_variable')) {
        Blockly.Extensions.register('mcp_tool_param_variable', function () {
            this.getField('NAME').setValidator(mcpParamNameValidator);
            this.setOnChange(function (e) {
                if (this.isInFlyout || this.workspace.isFlyout) {
                    return;
                }
                if (e.type === Blockly.Events.BLOCK_CREATE && e.ids.includes(this.id)) {
                    onMCPParamCreated(this);
                } else if (e.type === Blockly.Events.BLOCK_CHANGE && e.blockId === this.id && e.element === 'field' && e.name === 'NAME') {
                    syncMCPParamVariable(this, e.oldValue, e.newValue);
                }
            });
        });
    }

    Blockly.common.defineBlocks(blocksDefinitions);
}

function mcpParamNameValidator(name) {
    const clean = name.trim().replace(/[^A-Za-z0-9_]/g, '_');
    if (!clean) {
        return null;
    }
    return /^[0-9]/.test(clean) ? `_${clean}` : clean;
}

function otherMCPParamUses(block, name) {
    return block.workspace.getBlocksByType('mcp_tool_param', false)
        .some((b) => b !== block && b.getFieldValue('NAME').toLowerCase() === name.toLowerCase());
}

function onMCPParamCreated(block) {
    // A new parameter gets a name no other parameter uses, so each one has its own variable.
    const base = block.getFieldValue('NAME');
    let name = base;
    for (let i = 2; otherMCPParamUses(block, name); i++) {
        name = `${base}${i}`;
    }
    if (name !== base) {
        block.setFieldValue(name, 'NAME');  // fires a change event: syncMCPParamVariable creates the variable
    } else if (!block.workspace.getVariable(name)) {
        block.workspace.createVariable(name);
    }
}

function syncMCPParamVariable(block, oldName, newName) {
    // Keep one workspace variable per parameter name, so `get <param>` blocks can be used in the tool body.
    const ws = block.workspace;
    const oldVar = oldName ? ws.getVariable(oldName) : null;
    const newVar = ws.getVariable(newName);
    const oldShared = !oldVar || otherMCPParamUses(block, oldName);

    if (oldVar && oldVar === newVar) {
        if (oldVar.name !== newName) {
            ws.renameVariableById(oldVar.getId(), newName);  // case change only
        }
        return;
    }

    if (!newVar && !oldShared) {
        const tool = block.getRootBlock();
        const usedOnlyHere = ws.getVariableUsesById(oldVar.getId()).every((b) => b.getRootBlock() === tool);
        if (usedOnlyHere) {
            // Rename the parameter's variable, and with it every `get`/`set` block that uses it.
            ws.renameVariableById(oldVar.getId(), newName);
            return;
        }
    }

    if (!newVar) {
        ws.createVariable(newName);
    }
    if (!oldShared && ws.getVariableUsesById(oldVar.getId()).length === 0) {
        ws.deleteVariableById(oldVar.getId());
    }
}

function getMCPToolParams(block) {
    const params = [];
    let param = block.getInputTargetBlock('PARAMS');

    while (param) {
        if (param.type === 'mcp_tool_param' && param.isEnabled()) {
            params.push(param);
        }
        param = param.getNextBlock();
    }

    return params;
}

function mcpToolName(block) {
    return block.getFieldValue('NAME').trim().replace(/[^A-Za-z0-9_]/g, '_');
}

function loadCameraBlocks() {
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "get_marker_id",
            "tooltip": "Returns the pointed marker ID from the payload, otherwhise will return -1",
            "helpUrl": "",
            "message0": "Extract Marker ID from %1",
            "args0": [
                {
                    "type": "input_value",
                    "name": "PAYLOAD"
                }
            ],
            "colour": 225,
            "inputsInline": true,
            "output": "Number"
        }
    ]);

    Blockly.common.defineBlocks(blocksDefinitions);
}

function loadChordsBlocks(chords_ml, chords_llm, file_manager) {
    let directory = [];            
    let df_options = {};
    let rag_options = {};

    file_manager.forEach(el => {
        const basePath = el['directory']['base_path'];
        directory.push([el['directory']['name'], el['directory']['base_path']]);

        df_options[el['directory']['base_path']] = [['---', '']];
        rag_options[el['directory']['base_path']] = [['---', '']];

        el['content'].forEach(f => {
            const extension = f['path'].split('.').pop().toLowerCase();
            const f_path = f['path'].replace(basePath, '').replace(/^\//, '');

            if (chords_ml.valid_extensions.includes(extension)){
                df_options[basePath].push([f_path, f['path']]);
            }
            
            if (chords_llm.valid_extensions.includes(extension)){
                rag_options[basePath].push([f_path, f['path']]);
            }
        });
    });
    
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "chords_ml_train",
            "tooltip": "Sends training data to a new ML model through API call, returns training results as a dictionary.",
            "helpUrl": "",
            "message0": "Train a model with dataset %1 Features %2 Targets %3 Description %4",
            "args0": [
                {
                    "type": "input_value",
                    "name": "data",
                    "check": "DataFrame"
                },
                {
                    "type": "input_value",
                    "name": "features",
                    "check": "Array"
                },
                {
                    "type": "input_value",
                    "name": "targets",
                    "check": "Array"
                },
                {
                    "type": "input_value",
                    "name": "model_description",
                    "check": "String"
                }
            ],
            "previousStatement": null,
            "nextStatement": null,
            "colour": "#8f6329"
        },
        {
            "type": "chords_ml_retrain",
            "tooltip": "Sends training data to an existing ML model through API call, returns training results as a dictionary.",
            "helpUrl": "",
            "message0": "Retrain %1 Model ",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "model",
                    "options": chords_ml.models
                }
            ],
            "message1": "with dataset %1 Features %2 Targets %3",
            "args1": [
                {
                    "type": "input_value",
                    "name": "data",
                    "check": "DataFrame"
                },
                {
                    "type": "input_value",
                    "name": "features",
                    "check": "Array"
                },
                {
                    "type": "input_value",
                    "name": "targets",
                    "check": "Array"
                }
            ],
            "previousStatement": null,
            "nextStatement": null,
            "colour": "#8f6329"
        },
        {
            "type": "chords_ml_predict",
            "tooltip": "Sends inference data to an ML model through API call, returns inference results as a dictionary.",
            "helpUrl": "",
            "message0": "Predict result from %1 using %2",
            "args0": [
                {
                    "type": "input_value",
                    "name": "data",
                    "check": "DataFrame"
                },
                {
                    "type": "field_dropdown",
                    "name": "model",
                    "options": chords_ml.models
                }
            ],
            "output": "Dictionary",
            "colour": "#8f6329"
        },
        {
            "type": "chords_ml_get_model_state",
            "tooltip": "Returns the model state through API call as a dictionary.",
            "helpUrl": "",
            "message0": "Get state of %1",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "model",
                    "options": chords_ml.models
                }
            ],
            "output": "String",
            "colour": "#8f6329"
        },
        {
            "type": "chords_ml_get_models_info",
            "tooltip": "refresh the list of models",
            "helpUrl": "",
            "message0": "Refresh models ",
            "previousStatement": null,
            "nextStatement": null,
            "colour": "#8f6329"
        },
        {
            "type": "chords_ml_log",
            "tooltip": "Returns the training log of the specific model selected as a dictionary.",
            "helpUrl": "",
            "message0": "Get logs of %1 ",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "model",
                    "options": chords_ml.models
                }
            ],
            "output": "Dictionary",
            "colour": "#8f6329"
        },
        {
            "type": "chords_ml_model_state",
            "tooltip": "Attribute state from ML model",
            "helpUrl": "",
            "message0": "%1 state",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "state",
                    "options": chords_ml.model_states
                }
            ],
            "output": "String",
            "colour": "#8f6329"
        },
        {
            "type": "chords_ml_load_dataframe",
            "message0": "From dir: %1 create a dataframe with file: %2",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "directory",
                    "options": directory
                },
                {
                    "type": "field_dependent_dropdown",
                    "name": "filepath",
                    "parentName": "directory",
                    "optionMapping": df_options,
                    "defaultOptions": [['---', '']],
                }
            ],
            "output": "DataFrame",
            "colour": "#8f6329",
            "tooltip": "Load dataframe locally",
            "helpUrl": ""
        },


        {
            "type": "chords_llm_stream",
            "message0": "Send message %1",
            "args0": [
                {
                    "type": "input_value",
                    "name": "user_input",
                    "check": "String"
                }
            ],
            "output": ["ChordLLMStream"],
            "colour": "#8f6329",
            "tooltip": "Invia il testo digitato a chords e restituisce la risposta.",
            "helpUrl": ""
        },
        {
            "type": "chords_llm_parse_json",
            "message0": "Parse response %1 into JSON",
            "args0": [
                {
                    "type": "input_value",
                    "name": "llm_output",
                    "check": "ChordLLMStream"
                }
            ],
            "output": "Dict",
            "colour": "#8f6329",
            "tooltip": "Parse the answer into a JSON object",
            "helpUrl": ""
        },
        {
            "type": "chords_llm_upload",
            "message0": "Upload %1 %2 to chat documents",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "directory",
                    "options": directory
                },
                {
                    "type": "field_dependent_dropdown",
                    "name": "filepath",
                    "parentName": "directory",
                    "optionMapping": rag_options,
                    "defaultOptions": [['---', '']],
                }
            ],
            "previousStatement": null,
            "nextStatement": null,
            "colour": "#8f6329",
            "tooltip": "Upload files to chords chat",
            "helpUrl": ""
        },
        {
            "type": "chords_llm_rag",
            "message0": "Execute RAG",
            "previousStatement": null,
            "nextStatement": null,
            "colour": "#8f6329",
            "tooltip": "Execute the rag in chords",
            "helpUrl": ""
        },
        {
            "type": "chords_llm_agent_state",
            "tooltip": "Attribute state from ML model",
            "helpUrl": "",
            "message0": "%1 state",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "state",
                    "options": chords_llm.agent_states
                }
            ],
            "output": "String",
            "colour": "#8f6329"
        },
        {
            "type": "chords_llm_get_chat_status",
            "tooltip": "Returns the state of the current context",
            "helpUrl": "",
            "message0": "Get RAG Agent state",
            "output": "String",
            "colour": "#8f6329"
        }
    ]);

    Blockly.common.defineBlocks(blocksDefinitions);
}

function defineImportsAndLibraries() {
    return `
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

`;
}

function defineCustomGenerators() {
    Blockly.Python.INDENT = '    ';

    python.pythonGenerator.forBlock['tactigon_shape_setup'] = function (block, generator) {
        var statements_body = Blockly.Python.statementToCode(block, 'setup_code');

        let variables = block.workspace.getAllVariables().map((v) => {
            return v.name;
        }).join(', ');

        if (variables.length > 0) {
            variables = `${Blockly.Python.INDENT}global ${variables}\n`;
        }

        if (!statements_body && variables.length == 0) {
            statements_body = Blockly.Python.INDENT + "pass"
        }

        var code = 'def tactigon_shape_setup():\n' +
            variables +
            statements_body + '\nShapeModule.setup = tactigon_shape_setup\n\n';
        return code;
    };

    python.pythonGenerator.forBlock['tactigon_shape_close'] = function (block, generator) {
        var statements_body = Blockly.Python.statementToCode(block, 'setup_code');

        let variables = block.workspace.getAllVariables().map((v) => {
            return v.name;
        }).join(', ');

        if (variables.length > 0) {
            variables = `${Blockly.Python.INDENT}global ${variables}\n`;
        }

        if (!statements_body && variables.length == 0) {
            statements_body = Blockly.Python.INDENT + "pass"
        }

        var code = 'def tactigon_shape_close():\n' +
            variables +
            statements_body+ '\nShapeModule.close = tactigon_shape_close\n\n';
        return code;
    };

    python.pythonGenerator.forBlock['tactigon_shape_function'] = function (block, generator) {
        var statements_body = Blockly.Python.statementToCode(block, 'BODY');

        let variables = block.workspace.getAllVariables().map((v) => {
            return v.name;
        }).join(', ');

        if (variables.length > 0) {
            variables = `${Blockly.Python.INDENT}global ${variables}\n`;
        }

        if (!statements_body && variables.length == 0) {
            statements_body = Blockly.Python.INDENT + "pass"
        }

        var code = 'def tactigon_shape_function():\n' +
            variables +
            statements_body + '\n' +
            Blockly.Python.INDENT + "return True\n\n" +
            'ShapeModule.function = tactigon_shape_function\n\n';
        return code;
    };

    defineShapesGenerators();
    defineTSkinGenerators();
    defineSpeechGenerators();
    defineKeyboardGenerators();
    defineDictionaryGenerators();
    defineZionGenerators();
    defineRos2Generators();
    defineIronBoyGenerators();
    defineOllamaAIGenerators();
    defineMQTTGenerators();
    defineMCPGenerators();
    defineCameraGenerators();
    defineChordsGenerators();
}

function defineShapesGenerators() {
    python.pythonGenerator.forBlock['tactigon_shape_debug'] = function (block, generator) {
        var message = generator.valueToCode(block, 'TEXT', python.Order.ATOMIC);
        var code = `ShapeModule.debug(${message})\n`;
        return code;
    };

    python.pythonGenerator.forBlock['shapes_sleep'] = function (block, generator) {
        var seconds = generator.valueToCode(block, 'NUM', python.Order.ATOMIC);
        var code = `time.sleep(${seconds})\n`;
        return code;
    };
    
    python.pythonGenerator.forBlock['shapes_stop'] = function () {
        return "return False\n";
    };
}

function defineTSkinGenerators() {
    python.pythonGenerator.forBlock['tskin_gesture_list'] = function (block) {
        var gesture = block.getFieldValue('gesture');
        var code = `ShapeModule.check_gesture("${gesture}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['tskin_take_angle'] = function (block, generator) {
        var angle = block.getFieldValue('angle');
        var code = `ShapeModule.tskin_angle("${angle}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['tskin_take_gyro'] = function (block, generator) {
        var gyro = block.getFieldValue('gyro');
        var code = `ShapeModule.tskin_gyro("${gyro}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['tskin_touch_list'] = function (block, generator) {
        var touchType = block.getFieldValue('touch');

        var code = `ShapeModule.check_touch("${touchType}")`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };
}

function defineSpeechGenerators() {
    python.pythonGenerator.forBlock['tskin_listen'] = function (block) {
        let args = block.inputList[0].fieldRow
            .filter((f) => f.selectedOption && f.selectedOption[1] != "")
            .map((f) => {
                if (f.selectedOption[1] == "---") {
                    return `[${f.optionMapping.position.filter((o) => o[0] != "---").map((o) => `HotWord("${o[0]}")`).join(", ")}]`
                }
                return `HotWord("${f.selectedOption[1]}")`;
            })
            .join(", ");

        var code = `ShapeModule.check_speech([${args}])`
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['tskin_record'] = function (block, generator) {
        let filename = generator.valueToCode(block, 'filename', python.Order.ATOMIC);
        let seconds = generator.valueToCode(block, 'seconds', python.Order.ATOMIC);

        return `ShapeModule.record_audio(os.path.join("${RECORDING_BASE_PATH}", ${filename}), ${seconds})\n`
    };

    // python.pythonGenerator.forBlock['tskin_play'] = function (block, generator) {
    //     let filename = generator.valueToCode(block, 'filename', python.Order.ATOMIC);

    //     return `tskin.play(${filename})\n`
    // };
}

function defineKeyboardGenerators() {
    python.pythonGenerator.forBlock['keyboard_press'] = function (block, generator) {
        var message = generator.valueToCode(block, 'NAME', python.Order.ATOMIC);
        var code = `ShapeModule.keyboard_press(HotKey.parse(${message}))\n`;
        return code;
    };

    python.pythonGenerator.forBlock['keyboard_key'] = function (block) {
        var key = block.getFieldValue('LETTER');
        var code = `'${key}'`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['keyboard_mod_plus_key'] = function (block, generator) {
        var mod = block.getFieldValue('mod_key');
        var key = block.getFieldValue('LETTER');
        var code = `'${mod}${key}'`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['keyboard_mod_plus_mod_plus_key'] = function (block, generator) {
        var mod1 = block.getFieldValue('mod_key_1');
        var mod2 = block.getFieldValue('mod_key_2');
        var key = block.getFieldValue('LETTER');
        var code = `'${mod1}${mod2}${key}'`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['keyboard_funckey'] = function (block) {
        var func = block.getFieldValue('function_key');
        var code = `'${func}'`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['keyboard_mod_plus_funckey'] = function (block, generator) {
        var mod = block.getFieldValue('mod_key');
        var func = block.getFieldValue('function_key');
        var code = `'${mod}${func}'`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['keyboard_mod_plus_mod_plus_funckey'] = function (block, generator) {
        const mod1 = block.getFieldValue('mod_key_1');
        const mod2 = block.getFieldValue('mod_key_2');
        const func = block.getFieldValue('function_key');
        const code = `'${mod1}${mod2}${func}'`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };
}

function defineDictionaryGenerators() {
    python.pythonGenerator.forBlock['get_dict_property'] = function (block, generator) {
        const dict = Blockly.Python.valueToCode(block, 'dictionary', Blockly.Python.ORDER_ATOMIC) || "{}";
        const key = Blockly.Python.valueToCode(block, 'key', Blockly.Python.ORDER_ATOMIC) || "''";

        const code = `${dict}.get(${key}, None)`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['dict_builder'] = function (block) {
        const pairBlock = block.getInputTargetBlock('PAIRS');
        const pairCode = Blockly.Python.blockToCode(pairBlock).slice(0, -2); // remove trailing comma and space
        const code = "{" + pairCode + "}";

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['dict_pair'] = function (block) {
        const key = Blockly.Python.valueToCode(block, 'dict_key', Blockly.Python.ORDER_ATOMIC) || "'data'";
        const value = Blockly.Python.valueToCode(block, 'dict_value', Blockly.Python.ORDER_ATOMIC) || "''";

        const code = `${key}: ${value}, `;
        return code;
    };

    python.pythonGenerator.forBlock['dict_to_json'] = function (block, generator) {
        const dict = Blockly.Python.valueToCode(block, 'dict', Blockly.Python.ORDER_ATOMIC) || "{}";

        const code = `json.dumps(${dict})`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['json_to_dict'] = function (block, generator) {
        const dict = Blockly.Python.valueToCode(block, 'json', Blockly.Python.ORDER_ATOMIC) || "{}";

        const code = `json.loads(${dict})`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };
}

function defineZionGenerators() {
    python.pythonGenerator.forBlock["device_list"] = function (block) {
        var device = block.getFieldValue('device');
        var code = `"${device}"`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock["scope_list"] = function (block) {
        var scope = block.getFieldValue('scope');
        var code = `Scope("${scope}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock["alarm_severity_list"] = function (block) {
        var severity = block.getFieldValue('severity');
        var code = `AlarmSeverity("${severity}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock["alarm_search_status_list"] = function (block) {
        var search_status = block.getFieldValue('search_status');
        var code = `AlarmSearchStatus("${search_status}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['device_last_telemetry'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var keys = generator.valueToCode(block, 'keys', python.Order.ATOMIC);

        var code = `ShapeModule.zion_device_last_telemetry(${device}, ${keys})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['send_device_last_telemetry'] = function (block, generator) {
        const device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        const key = generator.valueToCode(block, 'key', python.Order.ATOMIC);
        const payload = generator.valueToCode(block, 'payload', python.Order.ATOMIC);

        const code = `ShapeModule.zion_send_device_last_telemetry(${device}, ${key}, ${payload})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['send_device_attr'] = function (block, generator) {
        const device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        const scope = generator.valueToCode(block, 'scope', python.Order.ATOMIC);
        const key = generator.valueToCode(block, 'key', python.Order.ATOMIC);
        const payload = generator.valueToCode(block, 'payload', python.Order.ATOMIC);

        const code = `ShapeModule.zion_send_device_attr(${device}, ${scope}, ${key}, ${payload})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };


    python.pythonGenerator.forBlock['device_attr'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var scope = generator.valueToCode(block, 'scope', python.Order.ATOMIC);
        var keys = generator.valueToCode(block, 'keys', python.Order.ATOMIC);

        var code = `ShapeModule.zion_device_attr(${device}, ${scope}, ${keys})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['device_alarm'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var severity = generator.valueToCode(block, 'severity', python.Order.ATOMIC);
        var search_status = generator.valueToCode(block, 'search_status', python.Order.ATOMIC);

        var code = `ShapeModule.zion_device_alarm(${device}, ${severity}, ${search_status})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['send_device_alarm'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var name = generator.valueToCode(block, 'name', python.Order.ATOMIC);

        var code = `ShapeModule.zion_send_device_alarm(${device}, ${name})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['delete_device_attr'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var scope = generator.valueToCode(block, 'scope', python.Order.ATOMIC);
        var key = generator.valueToCode(block, 'key', python.Order.ATOMIC);

        var code = `ShapeModule.zion_delete_device_attr(${device}, ${scope}, ${key})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };
}

function defineRos2Generators() {
    python.pythonGenerator.forBlock['ros2_command'] = function (block, generator) {
        const command = block.getFieldValue('command');
        return `ShapeModule.ros2_run("${command}")\n`;
    };

    python.pythonGenerator.forBlock['ros2_subscribe'] = function (block, generator) {
        let variables = block.workspace.getAllVariables().map((v) => {
            return v.name;
        }).join(', ');

        if (variables.length > 0) {
            variables = `${Blockly.Python.INDENT}global ${variables}\n`;
        }

        const value_topic = generator.valueToCode(block, 'topic', python.Order.ATOMIC);
        // const message_type = generator.valueToCode(block, 'message_type', python.Order.ATOMIC);
        const function_name = clean_topic_names(value_topic);
        const statement_function = generator.statementToCode(block, 'function');

        const code = `def ${function_name}():\n` + 
            variables + 
            statement_function + '\n' +
            `ShapeModule.ros2_register_callback("${function_name}", ${function_name})\n\n`;
        return code;
    }

    python.pythonGenerator.forBlock['ros2_publish'] = function (block, generator) {
        const value_topic = generator.valueToCode(block, 'topic', python.Order.ATOMIC);
        const message_type = generator.valueToCode(block, 'message_type', python.Order.ATOMIC);

        const code = `ShapeModule.ros2_publish(${value_topic}, ${message_type})\n`
        return code;
    }

    python.pythonGenerator.forBlock['ros2_message_type'] = function (block) {
        const command = block.getFieldValue('message_type');
        return [command, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_String'] = function (block, generator) {
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);
        const command = `String(data=${data})`;
        return [command, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_Bool'] = function (block, generator) {
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);
        const command = `Bool(data=${data})`;
        return [command, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_Int64'] = function (block, generator) {
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);
        const command = `Int64(data=${data})`;
        return [command, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_Float64'] = function (block, generator) {
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);
        const command = `Float64(data=${data})`;
        return [command, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_BraccioCommand'] = function (block, generator) {
        const x = generator.valueToCode(block, 'x', python.Order.ATOMIC) || '0';
        const y = generator.valueToCode(block, 'y', python.Order.ATOMIC) || '0';
        const z = generator.valueToCode(block, 'z', python.Order.ATOMIC) || '0';
        const wrist = block.getFieldValue('wrist_state');
        const gripper = block.getFieldValue('gripper_state');
        const command = `BraccioCommand(x=int(${x}), y=int(${y}), z=int(${z}), wrist_state='${wrist}', gripper_state='${gripper}')`;
        return [command, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_BraccioMove'] = function (block, generator) {
        const x = generator.valueToCode(block, 'x', python.Order.ATOMIC) || '0';
        const y = generator.valueToCode(block, 'y', python.Order.ATOMIC) || '0';
        const z = generator.valueToCode(block, 'z', python.Order.ATOMIC) || '0';
        const command = `BraccioMove(x=int(${x}), y=int(${y}), z=int(${z}))`;
        return [command, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_BraccioWrist'] = function (block) {
        const wrist = block.getFieldValue('wrist_state');
        return [`BraccioWrist(wrist_state='${wrist}')`, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_BraccioGripper'] = function (block) {
        const gripper = block.getFieldValue('gripper_state');
        return [`BraccioGripper(gripper_state='${gripper}')`, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_BraccioHome'] = function () {
        return ['BraccioHome()', Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_BraccioOn'] = function () {
        return ['BraccioOn()', Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_message_BraccioOff'] = function () {
        return ['BraccioOff()', Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_topic_list'] = function (block, generator) {
        const code = `ShapeModule.ros2_get_topics()`;
        return [code, python.Order.ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_node_list'] = function (block, generator) {
        const code = `ShapeModule.ros2_get_nodes()`;
        return [code, python.Order.ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_node_ready'] = function (block, generator) {
        const code = `ShapeModule.ros2_is_ready()`;
        return [code, python.Order.ATOMIC];
    };
}

function defineIronBoyGenerators() {
    python.pythonGenerator.forBlock['ironboy_command'] = function (block, generator) {
        const command = generator.valueToCode(block, 'command', python.Order.ATOMIC);
        const reps = generator.valueToCode(block, 'reps', python.Order.ATOMIC);
        const code = `ShapeModule.iron_boy_command(${command}, ${reps})\n`;
        return code;
    };

    python.pythonGenerator.forBlock['command_list'] = function (block) {
        const command = block.getFieldValue('command');
        return [`IronBoyCommand.${command}`, Blockly.Python.ORDER_ATOMIC];
    };
}

function defineOllamaAIGenerators() {
    python.pythonGenerator.forBlock["ollama_prompt"] = function (block, generator) {
        var prompt = generator.valueToCode(block, 'prompt', python.Order.ATOMIC);
        // var context = generator.valueToCode(block, 'context', python.Order.ATOMIC);
        // var code = `ollama_prompt(ollama, ${prompt}, ${context})`;
        var code = `ShapeModule.ollama_prompt(${prompt})`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    // python.pythonGenerator.forBlock["ollama_chat"] = function(block, generator) {
    //     // var prompt = generator.valueToCode(block, 'prompt', python.Order.ATOMIC);
    //     // var context = generator.valueToCode(block, 'context', python.Order.ATOMIC);
    //     // var code = `ollama_prompt(ollama, ${prompt}, ${context})`;
    //     var code = ``;
    //     return [code, Blockly.Python.ORDER_ATOMIC];
    // };

    // python.pythonGenerator.forBlock["ollama_chat_message"] = function(block, generator) {
    //     var code = ``;
    //     return [code, Blockly.Python.ORDER_ATOMIC];
    // };

    // python.pythonGenerator.forBlock["ollama_chat_message_role"] = function(block, generator) {
    //     var code = ``;
    //     return [code, Blockly.Python.ORDER_ATOMIC];
    // };

    // python.pythonGenerator.forBlock['ollama_summarize_text'] = function (block, generator) {
    //     const text = generator.valueToCode(block, 'text', python.Order.ATOMIC);
    //     var code = `summarize_text(ollama,${text},logging_queue)`;
    //     return [code, Blockly.Python.ORDER_ATOMIC];
    // }
}

function defineMQTTGenerators() {
    python.pythonGenerator.forBlock['mqtt_subscribe'] = function (block, generator) {
        let variables = block.workspace.getAllVariables().map((v) => {
            return v.name;
        }).join(', ');

        if (variables.length > 0) {
            variables = `${Blockly.Python.INDENT}global ${variables}\n`;
        }

        const value_topic = generator.valueToCode(block, 'topic', python.Order.ATOMIC);
        const function_name = clean_topic_names(value_topic);
        const statement_function = generator.statementToCode(block, 'function');

        const code = `def ${function_name}():\n` + 
            variables + 
            statement_function + '\n' +
            `ShapeModule.mqtt_register_callback("${function_name}", ${function_name})\n\n`;
        return code;
    }

    python.pythonGenerator.forBlock['mqtt_publish'] = function (block, generator) {
        const value_payload = generator.valueToCode(block, 'payload', python.Order.ATOMIC);
        const value_topic = generator.valueToCode(block, 'topic', python.Order.ATOMIC);

        const code = `ShapeModule.mqtt_publish(${value_topic}, ${value_payload})\n`
        return code;
    }

    python.pythonGenerator.forBlock['mqtt_register'] = function (block, generator) {
        const code = `ShapeModule.mqtt_register()\n`
        return code;
    }

    python.pythonGenerator.forBlock['mqtt_unregister'] = function (block, generator) {
        const code = `ShapeModule.mqtt_unregister()\n`
        return code;
    }
}

function defineMCPGenerators() {
    python.pythonGenerator.forBlock['mcp_tool'] = function (block, generator) {
        const tool_name = mcpToolName(block);
        const function_name = `mcp_tool_${tool_name}`;
        const description = block.getFieldValue('DESCRIPTION').trim();
        const params = getMCPToolParams(block);
        const param_vars = params.map((p) => block.workspace.getVariable(p.getFieldValue('NAME')));
        const param_ids = param_vars.filter((v) => v).map((v) => v.getId());

        const args = params.map((p, i) => {
            const name = param_vars[i] ? generator.getVariableName(param_vars[i].getId()) : p.getFieldValue('NAME');
            const type = p.getFieldValue('TYPE');
            const param_description = p.getFieldValue('DESCRIPTION').trim();

            if (param_description) {
                return `${name}: Annotated[${type}, Field(description=${JSON.stringify(param_description)})]`;
            }
            return `${name}: ${type}`;
        }).join(', ');

        let variables = block.workspace.getAllVariables()
            .filter((v) => !param_ids.includes(v.getId()))
            .map((v) => generator.getVariableName(v.getId()))
            .join(', ');

        if (variables.length > 0) {
            variables = `${generator.INDENT}global ${variables}\n`;
        }

        const statements_body = generator.statementToCode(block, 'BODY');
        const return_value = generator.valueToCode(block, 'RETURN', python.Order.NONE) || 'None';

        const code = `def ${function_name}(${args}):\n` +
            variables +
            statements_body +
            `${generator.INDENT}return ${return_value}\n\n` +
            `ShapeModule.mcp_register_tool("${tool_name}", ${JSON.stringify(description)}, ${function_name})\n\n`;
        return code;
    };

    python.pythonGenerator.forBlock['mcp_tool_param'] = function () {
        return '';
    };
}

function defineChordsGenerators() {

    python.pythonGenerator.forBlock["chords_ml_train"] = function (block, generator) {
        const description = generator.valueToCode(block, 'model_description', python.Order.ATOMIC);
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);
        const features = generator.valueToCode(block, 'features', python.Order.ATOMIC);
        const targets = generator.valueToCode(block, 'targets', python.Order.ATOMIC);

        const code = `ShapeModule.chords_ml_train(${description}, ${data}, ${features}, ${targets})\n`;

        return code
    };

    python.pythonGenerator.forBlock["chords_ml_retrain"] = function (block, generator) {
        const model_desc = block.getFieldValue('model');
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);
        const features = generator.valueToCode(block, 'features', python.Order.ATOMIC);
        const targets = generator.valueToCode(block, 'targets', python.Order.ATOMIC);

        const code = `ShapeModule.chords_ml_retrain('${model_desc}', '${model_desc}', ${data}, ${features}, ${targets})\n`;

        return code
    };

    python.pythonGenerator.forBlock["chords_ml_predict"] = function (block, generator) {
        const model_desc = block.getFieldValue('model');
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);

        const code = `ShapeModule.chords_ml_predict('${model_desc}', ${data})`;
        return [code, python.Order.ATOMIC];
    };

    python.pythonGenerator.forBlock["chords_ml_get_model_state"] = function (block, generator) {
        const model_id = block.getFieldValue('model');
        
        const code = `ShapeModule.chords_ml_get_model_state("${model_id}")`;
        return [code, python.Order.ATOMIC];
    };

    python.pythonGenerator.forBlock["chords_ml_get_models_info"] = function (block, generator) {

        const code = `ShapeModule.chords_ml_get_models_info()\n`;
        return code
    };

    python.pythonGenerator.forBlock["chords_ml_log"] = function (block, generator) {
        const model_id = block.getFieldValue('model');

        const code = `ShapeModule.chords_ml_log("${model_id}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock["chords_ml_model_state"] = function (block, generator) {
        const state = block.getFieldValue('state');
        const code = `ChordsMLModelStateEnum("${state}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock["chords_ml_load_dataframe"] = function (block, generator) {
        const dir = block.getFieldValue('directory');
        const fpath = block.getFieldValue('filepath');
        return [`ShapeModule.chords_llm_load_dataframe("${dir}", "${fpath}")`, python.Order.ATOMIC];
    };
    
    python.pythonGenerator.forBlock['chords_llm_stream'] = function(block, generator) {
        const userInput = generator.valueToCode(block, 'user_input', python.Order.ATOMIC);

        const code = `ShapeModule.chords_llm_stream(${userInput})`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['chords_llm_parse_json'] = function(block, generator) {
        const llmOutput = generator.valueToCode(block, 'llm_output', python.Order.ATOMIC) || 'None';

        const code = `ShapeModule.chords_llm_parse_json(${llmOutput})`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock["chords_llm_upload"] = function (block, generator) {
        const path = block.getFieldValue('filepath');
        const code = `ShapeModule.chords_llm_upload("${path}")\n`;

        return code
    };

    python.pythonGenerator.forBlock["chords_llm_rag"] = function (block, generator) {

        const code = `ShapeModule.chords_llm_rag()\n`;

        return code
    };

    python.pythonGenerator.forBlock["chords_llm_get_chat_status"] = function (block, generator) {

        const code = `ShapeModule.chords_llm_get_chat_status()`;
        return [code, python.Order.ATOMIC];
    };
    
    python.pythonGenerator.forBlock["chords_llm_agent_state"] = function (block, generator) {
        const state = block.getFieldValue('state');
        const code = `ChordLLMAgentStateEnum("${state}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

}

function defineCameraGenerators() {
    python.pythonGenerator.forBlock['get_marker_id'] = function(block, generator) {
        const value_payload = generator.valueToCode(block, 'PAYLOAD', generator.ORDER_MEMBER) || '{}';
        const code = `ShapeModule.get_marker_id(${value_payload})`;

        return [code, generator.ORDER_FUNCTION_CALL];
    };
}

function clean_topic_names(topic) {
    return topic
        .replaceAll("/", "_")
        .replaceAll("\\", "_")
        .replaceAll(" ", "_")
        .replaceAll("'", "");
}