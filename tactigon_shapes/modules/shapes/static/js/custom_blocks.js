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

var recordingBasePath = "./Recordings";
function loadCustomBlocks(response) {
    const gestures = response?.gestures?.length ? response.gestures : [["---", "none"]];
    const modKeys = response ? response.modKeys : [];
    const funcKeys = response ? response.funckeys : [];
    const taps     = response?.taps?.length ? response.taps : [["---", "none"]];
    const wristOptions = response ? response.wristOptions : [];
    const gripperOptions = response ? response.gripperOptions : [];
    const speechs = response?.speechs?.length ? response.speechs : [["---", "none"]];
    const zion = response ? response.zion : [];
    const ros2 = response ? response.ros2 : {};
    const ironboy = response ? response.ironboy : [];
    const ollama = response ? response.ollama : {};
    const file_manager = response ? response.file_manager : {};
    const chords_ml = response ? response.chords_ml : {};
    const chords_llm = response ? response.chords_llm : {};


    loadShapesBlocks();
    loadTSkinBlocks(gestures, taps);
    loadSpeechBlocks(speechs,file_manager);
    loadKeyboardBlocks(funcKeys, modKeys);
    loadBraccioBlocks(wristOptions, gripperOptions);
    loadZionBlocks(zion);
    loadRos2Blocks(ros2);
    loadIronBoyBlocks(ironboy);
    loadOllamaBlocks(ollama);
    loadMQTTBlocks();
    loadDictionaryBlocks();
    loadCameraBlocks();
    loadChordsBlocks(chords_ml, chords_llm, file_manager);
    loadTimestampBlocks(); //blocchi Timestamp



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

// blocchi Timestamp
function loadTimestampBlocks() {
    Blockly.defineBlocksWithJsonArray([
        {
            "type": "get_timestamp",
            "message0": "GET TIMESTAMP | YYYY %1 MM %2 DD %3 \u00A0\u00A0\u00A0\u00A0 HH %4 : MM %5 : SS %6 .sss %7",
            "args0": [
                { "type": "field_checkbox", "name": "year", "checked": true },
                { "type": "field_checkbox", "name": "month", "checked": true },
                { "type": "field_checkbox", "name": "day", "checked": true },
                { "type": "field_checkbox", "name": "hour", "checked": true },
                { "type": "field_checkbox", "name": "minute", "checked": true },
                { "type": "field_checkbox", "name": "second", "checked": true },
                { "type": "field_checkbox", "name": "millisecond", "checked": true }
            ],
            "output": "String",
            "colour": 30,
            "tooltip": "Returns formatted datetime",
            "helpUrl": ""
        }
    ]);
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

function loadTSkinBlocks(gestures, taps, speechs, speech_api) {
    Blockly.Blocks['tskin_gesture_list'] = {
        init: function () {
            this.jsonInit({
                "type": "tskin_gesture_list",
                "message0": "%1 gesture",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "gesture",
                        "options": gestures
                    }
                ],
                "output": "Boolean",
                "colour": "#EB6152",
                "tooltip": "Possible gesture found by Tactigon Skin",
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

    Blockly.Blocks['tskin_touch_list'] = {
        init: function () {
            this.jsonInit({
                "type": "tskin_touch_list",
                "message0": "%1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "touch",
                        "options": taps
                    }
                ],
                "output": "Boolean",
                "colour": "#EB6152",
                "tooltip": "Get Tactigon Skin touchpad gesture",
                "helpUrl": ""
            });
        }
    };
}

function loadSpeechBlocks(speechs, file_manager) {
    let args = [];
    let message = "Voice command:";
    let optionMapping;
    let recordingBasePath;

    if (Array.isArray(speechs)) {
        for (let i = 0; i < speechs.length; i++) {
            message += " %" + (i + 1);

            if (i == 0) {
                const initialOptions = speechs[i]?._init_;

                args.push({
                    "type": "field_dropdown",
                    "name": "FIELD_0",
                    "options": Array.isArray(initialOptions)
                        ? initialOptions.map(k => [k, k])
                        : [["---", ""]]
                });
            } else {
                optionMapping = {};

                Object.keys(speechs[i] || {}).forEach(element => {
                    const values = speechs[i][element];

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
    } else {
        console.warn("speechs is not an array:", speechs);
    }

    const files = Array.isArray(file_manager) ? file_manager : [];

    const recFolder = files.find(
        el => el.directory?.name === "Recordings"
    );

    recordingBasePath =
        recFolder?.directory?.base_path ?? "./Recordings";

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

function loadKeyboardBlocks(funcKeys, modKeys) {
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
                        "options": funcKeys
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
                        "options": modKeys
                    },
                    {
                        "type": "field_dropdown",
                        "name": "function_key",
                        "options": funcKeys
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
                        "options": modKeys
                    },
                    {
                        "type": "field_dropdown",
                        "name": "mod_key_2",
                        "options": modKeys
                    },
                    {
                        "type": "field_dropdown",
                        "name": "function_key",
                        "options": funcKeys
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
                        "options": modKeys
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
                        "options": modKeys
                    },
                    {
                        "type": "field_dropdown",
                        "name": "mod_key_2",
                        "options": modKeys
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

function loadBraccioBlocks(wristOptions, gripperOptions) {
    Blockly.Blocks['braccio_move'] = {
        init: function () {
            this.jsonInit({
                "type": "braccio_move",
                "message0": "Move (x: %1, y: %2, z: %3)",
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
                "previousStatement": null,
                "nextStatement": null,
                "colour": "#cb6434",
                "tooltip": "Move Braccio to the given coordinates",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['braccio_wrist'] = {
        init: function () {
            this.jsonInit({
                "type": "braccio_wrist",
                "message0": "Wrist %1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "wrist",
                        "options": wristOptions
                    }
                ],
                "previousStatement": null,
                "nextStatement": null,
                "colour": "#cb6434",
                "tooltip": "Move Braccio wrist",
                "helpUrl": ""
            });
        }
    };

    Blockly.Blocks['braccio_gripper'] = {
        init: function () {
            this.jsonInit({
                "type": "braccio_gripper",
                "message0": "Gripper %1",
                "args0": [
                    {
                        "type": "field_dropdown",
                        "name": "gripper",
                        "options": gripperOptions
                    }
                ],
                "previousStatement": null,
                "nextStatement": null,
                "colour": "#cb6434",
                "tooltip": "Move Braccio gripper",
                "helpUrl": ""
            });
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
    const blocksDefinitions = Blockly.common.createBlockDefinitionsFromJsonArray([
        {
            "type": "ros2_command",
            "message0": "ros2 run %1",
            "args0": [
                {
                    "type": "field_dropdown",
                    "name": "command",
                    "options": ros2blocks.commands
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
from tactigon_shapes.modules.shapes.extension import ShapesPostAction, LoggingQueue
from tactigon_shapes.modules.braccio.extension import BraccioInterface, CommandStatus, Wrist, Gripper
from tactigon_shapes.modules.zion.extension import ZionInterface, Scope, AlarmSearchStatus, AlarmSeverity
from tactigon_shapes.modules.ros2.extension import Ros2Interface
from tactigon_shapes.modules.ros2.models import RosMessageTypes, String, Bool, Float64, Int64
from tactigon_shapes.modules.tskin.models import TSkin, Gesture, Touch, OneFingerGesture, TwoFingerGesture, TSpeechObject, TSpeech, HotWord
from tactigon_shapes.modules.ironboy.extension import IronBoyInterface, IronBoyCommand
from tactigon_shapes.modules.ollama.extension import OllamaInterface
from tactigon_shapes.modules.ollama.models import LLMPromptRequest
from tactigon_shapes.modules.mqtt.extension import MQTTClient
from tactigon_shapes.modules.chords.extension import ChordLLMInterface, ChordMLInterface
from tactigon_shapes.modules.chords.models import ChordLLMAgentStateEnum, ChordsMLModelStateEnum
from pynput.keyboard import Controller as KeyboardController, HotKey, KeyCode
from typing import Union, Any

logger = logging.getLogger(__name__)

def check_gesture(gesture: Gesture | None, gesture_to_find: str) -> bool:
    if not gesture:
        return False
    
    return gesture.gesture == gesture_to_find

def check_touch(touch: Touch | None, finger_gesture: str) -> bool:
    if not touch:
        return False
    _g_one = None
    try:
        _g_one = OneFingerGesture[finger_gesture]
        if touch.one_finger == _g_one:
            return True
    except:
        pass
    _g_two = None
    try:
        _g_two = TwoFingerGesture[finger_gesture]
        if touch.two_finger == _g_two:
            return True
    except:
        pass
    return False

def check_speech(tskin: TSkin | None, logging_queue: LoggingQueue, hotwords: list[Union[HotWord, list[HotWord]]]):
    def build_tspeech(hws: list[Union[HotWord, list[HotWord]]]) -> TSpeechObject | None:
        if not hws:
            return None

        hw, *rest = hws

        return TSpeechObject(
            [
                TSpeech(hw, build_tspeech(rest))
            ]
        )

    tspeech = build_tspeech(hotwords)

    if tskin and tspeech and tskin.can_listen:
        debug(logging_queue, f"Waiting for command...")
        r = tskin.listen(tspeech)
        if r:
            debug(logging_queue, "listening....")
            t = None
            while True:
                t = tskin.transcription

                if t:
                    break

                text_so_far = tskin.text_so_far
                if text_so_far:
                    debug(logging_queue, f"listening: {text_so_far}")
                    
                time.sleep(tskin.TICK)

            if t and t.path is not None:
                debug(logging_queue, f"Command found: {[hw.word for hw in t.path]}")
                return [hw.word for hw in t.path]

    debug(logging_queue, "Cannot listen...")
    return []

def keyboard_press(keyboard: KeyboardController, commands: list[KeyCode]):
    for k in commands:
        _k = k.char if isinstance(k, KeyCode) and k.char else k
        keyboard.press(_k)
    for k in commands[::-1]:
        _k = k.char if isinstance(k, KeyCode) and k.char else k
        keyboard.release(_k)

def braccio_move(braccio: BraccioInterface | None, logging_queue: LoggingQueue, x: float, y: float, z: float):
    if braccio:
        res = braccio.move(x, y, z)
        if res:
            if res[0]:
                debug(logging_queue, f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                debug(logging_queue, f"Braccio command error: {res[1].name}")
        else:
            debug(logging_queue, "Braccio not connected")
    else:
        debug(logging_queue, "Braccio not configured")

def braccio_wrist(braccio: BraccioInterface | None, logging_queue: LoggingQueue, wrist: Wrist):
    if braccio:
        res = braccio.wrist(wrist)
        if res:
            if res[0]:
                debug(logging_queue, f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                debug(logging_queue, f"Braccio command error: {res[1].name}")
        else:
            debug(logging_queue, "Braccio not connected")
    else:
        debug(logging_queue, "Braccio not configured")

def braccio_gripper(braccio: BraccioInterface | None, logging_queue: LoggingQueue, gripper: Gripper):
    if braccio:
        res = braccio.gripper(gripper)
        if res:
            if res[0]:
                debug(logging_queue, f"Braccio command executed in {round(res[2], 2)}s.")
            else:
                debug(logging_queue, f"Braccio command error: {res[1].name}")
        else:
            debug(logging_queue, "Braccio not connected")
    else:
        debug(logging_queue, "Braccio not configured")

def zion_device_last_telemetry(zion: ZionInterface | None, device_id: str, keys: str) -> dict:
    if not zion:
        return {}
    
    data = zion.device_last_telemetry(device_id, keys)

    if not data:
        return {}

    return data

def zion_device_attr(zion: ZionInterface | None, device_id: str, scope: Scope, keys: str) -> dict:
    if not zion:
        return {}
    
    data = zion.device_attr(device_id, scope, keys)

    if not data:
        return {}

    return data

def zion_device_alarm(zion: ZionInterface | None, device_id: str, severity: AlarmSeverity, search_status: AlarmSearchStatus) -> list[dict]:
    if not zion:
        return []
    
    data = zion.device_alarm(device_id, severity, search_status)

    return [alarm.toJSON() for alarm in data]

def zion_send_device_last_telemetry(zion: ZionInterface | None, device_id: str, key: str, data) -> bool:
    if not zion:
        return False

    payload = {}
    payload[key] = data

    return zion.send_device_last_telemetry(device_id, payload)

def zion_delete_device_attr(zion: ZionInterface | None, device_id: str, scope: Scope, keys: str) -> bool:
    if not zion:
        return False

    return zion.delete_device_attr(device_id, scope, keys)

def zion_send_device_attr(zion: ZionInterface | None, device_id: str, scope: Scope, key: str, data) -> bool:
    if not zion:
        return False

    payload = {}
    payload[key] = data

    return zion.send_device_attr(device_id, payload, scope)    

def zion_send_device_alarm(zion: ZionInterface | None, device_id: str, name: str) -> bool:
    if not zion:
        return False

    return zion.upsert_device_alarm(device_id, name, name) 

def debug(logging_queue: LoggingQueue, msg: Any):
    logger.info(f"messaggio da debuggare : {msg}")
    if isinstance(msg,(float)):
        rounded=round(msg,4)
        logging_queue.debug(str(rounded))
    elif isinstance(msg, types.GeneratorType):
        for line in msg:
            logging_queue.prompt(line)
    else:
        logging_queue.debug(str(msg).replace("\\n","<br>"))

def iron_boy_command(ironboy: IronBoyInterface | None, logging_queue: LoggingQueue, cmd: IronBoyCommand, reps: int = 1):
    if ironboy:
        command = ironboy.command(cmd,reps)

        if not command:
            debug(logging_queue, "command error")
    else:
        debug(logging_queue, "ironboy not configured")

def ollama_prompt(ollama: OllamaInterface | None, prompt: str, context: str = ""):
    if not ollama:
        return

    prompt_object = LLMPromptRequest(
        model=ollama.model,
        prompt=prompt,
    )

    return ollama.prompt(prompt_object)

def ros2_run(ros2: Ros2Interface | None, command: str):
    if not ros2:
        return

    ros2.run(command)

def ros2_publish(ros2: Ros2Interface | None, topic: str, message: RosMessageTypes):
    if not ros2:
        return
    
    ros2.publish(topic, message)

def mqtt_publish(mqtt: MQTTClient | None, topic: str, payload: Any):
    if not mqtt:
        return
    
    mqtt.publish(topic, payload)

def mqtt_register(mqtt: MQTTClient | None):
    if not mqtt:
        return
    
    mqtt.register()

def mqtt_unregister(mqtt: MQTTClient | None):
    if not mqtt:
        return
    
    mqtt.unregister()

def ros2_get_topics(ros2: Ros2Interface | None):
    """
    Returns a list of lists containing the name and the type of the active ROS2 topics.
    """
    if not ros2:
        return []
    
    result = ros2.get_topics()
    return result if result is not None else []

def ros2_get_nodes(ros2: Ros2Interface | None):
    """
    Returns a list of strings containing the name of the active ROS2 nodes.
    """
    if not ros2:
        return []
    
    result = ros2.get_nodes()
    return result if result is not None else []

def ros2_is_ready(ros2: Ros2Interface | None) -> bool:
    if not ros2:
        return True # Avoid blocking if ros2 is not configured
    return ros2.is_ros2_node_ready()
        
def get_marker_id(payload) -> int:
    try:
        _parsed_id = int(payload.get('id', -1))
        marker_id = _parsed_id if 0 <= _parsed_id <= 999 else -1
    except (ValueError, TypeError, AttributeError):
        marker_id = -1
    return marker_id

def chords_ml_train(chords_ml: ChordMLInterface | None, description: str, data: pd.DataFrame | None, features: list, targets: list):
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.train(description, data, features, targets)

def chords_ml_retrain(chords_ml: ChordMLInterface | None, model_desc: str, new_description: str, data: pd.DataFrame | None, features: list, targets: list):
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.retrain(model_desc, new_description, data, features, targets)

def chords_ml_predict(chords_ml: ChordMLInterface | None, model_desc: str, data: pd.DataFrame | None) -> dict:
    if not chords_ml:
        return {}

    if data is None:
        return {}

    return chords_ml.predict(model_desc, data)

def chords_ml_get_model_state(chords_ml: ChordMLInterface | None, model_id: str):
    if not chords_ml:
        return None

    return chords_ml.get_model_state(model_id)

def chords_ml_get_models_info(chords_ml: ChordMLInterface | None):
    if not chords_ml:
        return []

    return chords_ml.get_models_info()

def chords_ml_log(chords_ml: ChordMLInterface | None, model_id: str):
    if not chords_ml:
        return None

    return chords_ml.get_log(model_id)

def chords_ml_load_dataframe(chords_ml: ChordMLInterface | None, directory: str, file_path: str) -> pd.DataFrame | None:
    if not chords_ml:
        return None

    return chords_ml.get_dataframe(file_path)

def chords_llm_stream(chords_llm: ChordLLMInterface | None, user_input: str):
    if not chords_llm:
        return None

    return chords_llm.stream(user_input)

def chords_llm_parse_json(chords_llm: ChordLLMInterface | None, llm_output):
    if not chords_llm:
        return None

    return chords_llm.parse_json(llm_output)

def chords_llm_upload(chords_llm: ChordLLMInterface | None, file_path: str) -> bool:
    if not chords_llm:
        return False
    
    return chords_llm.upload(file_path)

def chords_llm_rag(chords_llm: ChordLLMInterface | None) -> bool:
    if not chords_llm:
        return False
    
    return chords_llm.rag()

def chords_llm_get_chat_status(chords_llm: ChordLLMInterface | None) -> ChordLLMAgentStateEnum | None:
    if not chords_llm:
        return None

    status = chords_llm.chat_status()

    return status.status if status else None 

def record_audio(tskin: TSkin | None, logging_queue: LoggingQueue, filename: str, duration: float):
    if tskin and tskin.can_listen:
        debug(logging_queue, f"Recording audio for {duration} seconds...")
        if tskin.record(filename, duration):
            while tskin.is_recording:
                time.sleep(tskin.TICK)
            debug(logging_queue, f"Recording finished. Audio saved to {filename}.")
            return True

    return False

# blocchi Timestamp
def get_timestamp(y, mo, d, h, mi, s, ms):
    now = datetime.now()
    
    date_parts = []
    if y: date_parts.append(now.strftime("%Y"))
    if mo: date_parts.append(now.strftime("%m"))
    if d: date_parts.append(now.strftime("%d"))

    time_parts = []
    if h: time_parts.append(now.strftime("%H"))
    if mi: time_parts.append(now.strftime("%M"))
    if s: time_parts.append(now.strftime("%S"))

    result = "/".join(date_parts)
    time_str = ":".join(time_parts)

    if ms:
        ms_str = f".{now.strftime('%f')[:3]}"
        time_str = f"{time_str}{ms_str}" if time_str else ms_str

    if result and time_str:
        return f"{result} {time_str}"
    return result or time_str

# ---------- Generated code ---------------

`;
}

function defineCustomGenerators() {
    Blockly.Python.INDENT = '    ';

    python.pythonGenerator.forBlock['tactigon_shape_setup'] = function (block, generator) {
        var statements_body = Blockly.Python.statementToCode(block, 'setup_code');

        if (!statements_body) {
            statements_body = Blockly.Python.INDENT + "pass"
        }

        let variables = block.workspace.getAllVariables().map((v) => {
            return v.name;
        }).join(', ');

        if (variables.length > 0) {
            variables = `${Blockly.Python.INDENT}global ${variables}\n`;
        }

        var code = 'def tactigon_shape_setup(\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'tskin: TSkin | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'keyboard: KeyboardController,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'braccio: BraccioInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'zion: ZionInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ros2: Ros2Interface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ironboy: IronBoyInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ollama: OllamaInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'mqtt: MQTTClient | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'chords_llm: ChordLLMInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'chords_ml: ChordMLInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'logging_queue: LoggingQueue):\n\n' +
            variables +
            statements_body;
        return code;
    };

    python.pythonGenerator.forBlock['tactigon_shape_close'] = function (block, generator) {
        var statements_body = Blockly.Python.statementToCode(block, 'setup_code');

        if (!statements_body) {
            statements_body = Blockly.Python.INDENT + "pass"
        }

        let variables = block.workspace.getAllVariables().map((v) => {
            return v.name;
        }).join(', ');

        if (variables.length > 0) {
            variables = `${Blockly.Python.INDENT}global ${variables}\n`;
        }

        var code = 'def tactigon_shape_close(\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'tskin: TSkin | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'keyboard: KeyboardController,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'braccio: BraccioInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'zion: ZionInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ros2: Ros2Interface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ironboy: IronBoyInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ollama: OllamaInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'mqtt: MQTTClient | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'chords_llm: ChordLLMInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'chords_ml: ChordMLInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'logging_queue: LoggingQueue):\n\n' +
            variables +
            statements_body;
        return code;
    };

    python.pythonGenerator.forBlock['tactigon_shape_function'] = function (block, generator) {
        var statements_body = Blockly.Python.statementToCode(block, 'BODY');

        if (!statements_body) {
            statements_body = Blockly.Python.INDENT + "pass"
        }

        let variables = block.workspace.getAllVariables().map((v) => {
            return v.name;
        }).join(', ');

        if (variables.length > 0) {
            variables = `${Blockly.Python.INDENT}global ${variables}\n`;
        }

        var code = 'def tactigon_shape_function(\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'tskin: TSkin | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'keyboard: KeyboardController,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'braccio: BraccioInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'zion: ZionInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ros2: Ros2Interface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ironboy: IronBoyInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'ollama: OllamaInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'mqtt: MQTTClient | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'chords_llm: ChordLLMInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'chords_ml: ChordMLInterface | None,\n' +
            Blockly.Python.INDENT + Blockly.Python.INDENT + 'logging_queue: LoggingQueue):\n\n' +
            variables +
            Blockly.Python.INDENT + "gesture = tskin.gesture if tskin else None\n" +
            Blockly.Python.INDENT + "touch = tskin.touch if tskin else None\n" +
            statements_body + '\n' +
            Blockly.Python.INDENT + "return True\n";
        return code;
    };

    defineShapesGenerators();
    defineTSkinGenerators();
    defineSpeechGenerators();
    defineKeyboardGenerators();
    defineBraccioGenerators();
    defineDictionaryGenerators();
    defineZionGenerators();
    defineRos2Generators();
    defineIronBoyGenerators();
    defineOllamaAIGenerators();
    defineMQTTGenerators();
    defineCameraGenerators();
    defineChordsGenerators();
    defineTimestampGenerators(); // blocchi Timestamp

}

function defineTimestampGenerators() {
    python.pythonGenerator.forBlock['get_timestamp'] = function(block, generator) {
        const y = block.getFieldValue('year') === 'TRUE' ? 'True' : 'False';
        const mo = block.getFieldValue('month') === 'TRUE' ? 'True' : 'False';
        const d = block.getFieldValue('day') === 'TRUE' ? 'True' : 'False';
        const h = block.getFieldValue('hour') === 'TRUE' ? 'True' : 'False';
        const mi = block.getFieldValue('minute') === 'TRUE' ? 'True' : 'False';
        const s = block.getFieldValue('second') === 'TRUE' ? 'True' : 'False';
        const ms = block.getFieldValue('millisecond') === 'TRUE' ? 'True' : 'False';

        const code = `get_timestamp(${y}, ${mo}, ${d}, ${h}, ${mi}, ${s}, ${ms})`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };
}

function defineShapesGenerators() {
    python.pythonGenerator.forBlock['tactigon_shape_debug'] = function (block, generator) {
        var message = generator.valueToCode(block, 'TEXT', python.Order.ATOMIC);
        var code = `debug(logging_queue, ${message})\n`;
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
        var code = `check_gesture(gesture, "${gesture}")`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['tskin_take_angle'] = function (block, generator) {
        var angle = block.getFieldValue('angle');
        var code = `tskin.angle.${angle} if tskin.angle else 0`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['tskin_take_gyro'] = function (block, generator) {
        var gyro = block.getFieldValue('gyro');
        var code = `tskin.gyro.${gyro} if tskin.gyro else 0`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['tskin_touch_list'] = function (block, generator) {
        var touchType = block.getFieldValue('touch');

        var code = `check_touch(touch, "${touchType}")`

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

        var code = `check_speech(tskin, logging_queue, [${args}])`
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['tskin_record'] = function (block, generator) {
        let filename = generator.valueToCode(block, 'filename', python.Order.ATOMIC);
        let seconds = generator.valueToCode(block, 'seconds', python.Order.ATOMIC);

        return `record_audio(tskin,logging_queue,os.path.join("${recordingBasePath}", ${filename}), ${seconds})\n`
    };

    // python.pythonGenerator.forBlock['tskin_play'] = function (block, generator) {
    //     let filename = generator.valueToCode(block, 'filename', python.Order.ATOMIC);

    //     return `tskin.play(${filename})\n`
    // };
}

function defineKeyboardGenerators() {
    python.pythonGenerator.forBlock['keyboard_press'] = function (block, generator) {
        var message = generator.valueToCode(block, 'NAME', python.Order.ATOMIC);
        var code = `keyboard_press(keyboard, HotKey.parse(${message}))\n`;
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

function defineBraccioGenerators() {
    python.pythonGenerator.forBlock['braccio_move'] = function (block, generator) {
        const x = generator.valueToCode(block, 'x', python.Order.ATOMIC);
        const y = generator.valueToCode(block, 'y', python.Order.ATOMIC);
        const z = generator.valueToCode(block, 'z', python.Order.ATOMIC);
        const code = `braccio_move(braccio, logging_queue, ${x}, ${y}, ${z})\n`;
        return code;
    };

    python.pythonGenerator.forBlock['braccio_wrist'] = function (block, generator) {
        const x = block.getFieldValue('wrist');
        const code = `braccio_wrist(braccio, logging_queue, Wrist['${x}'])\n`;
        return code;
    };

    python.pythonGenerator.forBlock['braccio_gripper'] = function (block, generator) {
        const x = block.getFieldValue('gripper');
        const code = `braccio_gripper(braccio, logging_queue, Gripper['${x}'])\n`;
        return code;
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

        var code = `zion_device_last_telemetry(zion, ${device}, ${keys})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['send_device_last_telemetry'] = function (block, generator) {
        const device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        const key = generator.valueToCode(block, 'key', python.Order.ATOMIC);
        const payload = generator.valueToCode(block, 'payload', python.Order.ATOMIC);

        const code = `zion_send_device_last_telemetry(zion, ${device}, ${key}, ${payload})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['send_device_attr'] = function (block, generator) {
        const device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        const scope = generator.valueToCode(block, 'scope', python.Order.ATOMIC);
        const key = generator.valueToCode(block, 'key', python.Order.ATOMIC);
        const payload = generator.valueToCode(block, 'payload', python.Order.ATOMIC);

        const code = `zion_send_device_attr(zion, ${device}, ${scope}, ${key}, ${payload})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };


    python.pythonGenerator.forBlock['device_attr'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var scope = generator.valueToCode(block, 'scope', python.Order.ATOMIC);
        var keys = generator.valueToCode(block, 'keys', python.Order.ATOMIC);

        var code = `zion_device_attr(zion, ${device}, ${scope}, ${keys})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['device_alarm'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var severity = generator.valueToCode(block, 'severity', python.Order.ATOMIC);
        var search_status = generator.valueToCode(block, 'search_status', python.Order.ATOMIC);

        var code = `zion_device_alarm(zion, ${device}, ${severity}, ${search_status})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['send_device_alarm'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var name = generator.valueToCode(block, 'name', python.Order.ATOMIC);

        var code = `zion_send_device_alarm(zion, ${device}, ${name})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['delete_device_attr'] = function (block, generator) {
        var device = generator.valueToCode(block, 'device', python.Order.ATOMIC);
        var scope = generator.valueToCode(block, 'scope', python.Order.ATOMIC);
        var key = generator.valueToCode(block, 'key', python.Order.ATOMIC);

        var code = `zion_delete_device_attr(zion,${device},${scope},${key})`

        return [code, Blockly.Python.ORDER_ATOMIC];
    };
}

function defineRos2Generators() {
    python.pythonGenerator.forBlock['ros2_command'] = function (block, generator) {
        const command = block.getFieldValue('command');
        return `ros2_run(ros2, "${command}")\n`;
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

        const code = `def ${function_name}(logging_queue: LoggingQueue):\n` + variables + statement_function;
        return code;
    }

    python.pythonGenerator.forBlock['ros2_publish'] = function (block, generator) {
        const value_topic = generator.valueToCode(block, 'topic', python.Order.ATOMIC);
        const message_type = generator.valueToCode(block, 'message_type', python.Order.ATOMIC);

        const code = `ros2_publish(ros2, ${value_topic}, ${message_type})\n`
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

    python.pythonGenerator.forBlock['ros2_topic_list'] = function (block, generator) {
        const code = `ros2_get_topics(ros2)`;
        return [code, python.Order.ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_node_list'] = function (block, generator) {
        const code = `ros2_get_nodes(ros2)`;
        return [code, python.Order.ATOMIC];
    };

    python.pythonGenerator.forBlock['ros2_node_ready'] = function (block, generator) {
        const code = `ros2_is_ready(ros2)`;
        return [code, python.Order.ATOMIC];
    };
}

function defineIronBoyGenerators() {
    python.pythonGenerator.forBlock['ironboy_command'] = function (block, generator) {
        const command = generator.valueToCode(block, 'command', python.Order.ATOMIC);
        const reps = generator.valueToCode(block, 'reps', python.Order.ATOMIC);
        const code = `iron_boy_command(ironboy, logging_queue, ${command}, ${reps})\n`;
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
        var code = `ollama_prompt(ollama, ${prompt})`;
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

        const code = `def ${function_name}(logging_queue: LoggingQueue):\n` + variables + statement_function;
        return code;
    }

    python.pythonGenerator.forBlock['mqtt_publish'] = function (block, generator) {
        const value_payload = generator.valueToCode(block, 'payload', python.Order.ATOMIC);
        const value_topic = generator.valueToCode(block, 'topic', python.Order.ATOMIC);

        const code = `mqtt_publish(mqtt, ${value_topic}, ${value_payload})\n`
        return code;
    }

    python.pythonGenerator.forBlock['mqtt_register'] = function (block, generator) {
        const code = `mqtt_register(mqtt)\n`
        return code;
    }

    python.pythonGenerator.forBlock['mqtt_unregister'] = function (block, generator) {
        const code = `mqtt_unregister(mqtt)\n`
        return code;
    }
}

function defineChordsGenerators() {

    python.pythonGenerator.forBlock["chords_ml_train"] = function (block, generator) {
        const description = generator.valueToCode(block, 'model_description', python.Order.ATOMIC);
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);
        const features = generator.valueToCode(block, 'features', python.Order.ATOMIC);
        const targets = generator.valueToCode(block, 'targets', python.Order.ATOMIC);

        const code = `chords_ml_train(chords_ml, ${description}, ${data}, ${features}, ${targets})\n`;

        return code
    };

    python.pythonGenerator.forBlock["chords_ml_retrain"] = function (block, generator) {
        const model_desc = block.getFieldValue('model');
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);
        const features = generator.valueToCode(block, 'features', python.Order.ATOMIC);
        const targets = generator.valueToCode(block, 'targets', python.Order.ATOMIC);

        const code = `chords_ml_retrain(chords_ml, '${model_desc}', ${data}, ${features}, ${targets})\n`;

        return code
    };

    python.pythonGenerator.forBlock["chords_ml_predict"] = function (block, generator) {
        const model_desc = block.getFieldValue('model');
        const data = generator.valueToCode(block, 'data', python.Order.ATOMIC);

        const code = `chords_ml_predict(chords_ml, '${model_desc}', ${data})`;
        return [code, python.Order.ATOMIC];
    };

    python.pythonGenerator.forBlock["chords_ml_get_model_state"] = function (block, generator) {
        const model_id = block.getFieldValue('model');
        
        const code = `chords_ml_get_model_state(chords_ml, "${model_id}")`;
        return [code, python.Order.ATOMIC];
    };

    python.pythonGenerator.forBlock["chords_ml_get_models_info"] = function (block, generator) {

        const code = `chords_ml_get_models_info(chords_ml)\n`;
        return code
    };

    python.pythonGenerator.forBlock["chords_ml_log"] = function (block, generator) {
        const model_id = block.getFieldValue('model_id');

        const code = `chords_ml_log(chords_ml, "${model_id}")`;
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
        return [`chords_ml_load_dataframe(chords_ml, "${dir}", "${fpath}")`, python.Order.ATOMIC];
    };
    
    python.pythonGenerator.forBlock['chords_llm_stream'] = function(block, generator) {
        const userInput = generator.valueToCode(block, 'user_input', python.Order.ATOMIC);

        const code = `chords_llm_stream(chords_llm, ${userInput})`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock['chords_llm_parse_json'] = function(block, generator) {
        const llmOutput = generator.valueToCode(block, 'llm_output', python.Order.ATOMIC) || 'None';

        const code = `chords_llm_parse_json(chords_llm, ${llmOutput})`;
        return [code, Blockly.Python.ORDER_ATOMIC];
    };

    python.pythonGenerator.forBlock["chords_llm_upload"] = function (block, generator) {
        const path = block.getFieldValue('filepath');
        const code = `chords_llm_upload(chords_llm, "${path}")\n`;

        return code
    };

    python.pythonGenerator.forBlock["chords_llm_rag"] = function (block, generator) {

        const code = `chords_llm_rag(chords_llm)\n`;

        return code
    };

    python.pythonGenerator.forBlock["chords_llm_get_chat_status"] = function (block, generator) {

        const code = `chords_llm_get_chat_status(chords_llm)`;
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
        const code = `get_marker_id(${value_payload})`;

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