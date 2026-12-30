# blocco in edit.jinja

chiamato dinamicamente
...
                <block type="ollama_chat_message_role">
                </block> #}
            </category>
        {% endif %}
        <sep></sep>
        {% if blocks_config.my_blocks %}
        <category name="I miei blocchi" colour="160" custom="MY_BLOCKS"></category>
        {% endif %}
        <category name="ROS 2" colour="#5b6da5">
            <block type="ros2_command">
...

e poi caricati da:
<script>
    function initializeBlockly() {
        var options = {
            toolbox: document.getElementById("toolbox"),
            media: "{{ url_for('shapes.static', filename='media/') }}",
            collapse: false,
            comments: false,
            disable: false,
            maxBlocks: Infinity,
            trashcan: true,
            horizontalLayout: false,
            toolboxPosition: 'start',
            css: true,
            rtl: false,
            scrollbars: false,
            sounds: true,
            oneBasedIndex: true,
            grid: {
                spacing: 20,
                length: 3,
                colour: '#ccc',
                snap: true
            },
            zoom: {
                controls: true,
                wheel: true,
                pinch: true,
                startScale: 1.3
            },
            move: {
                scrollbars: {
                    horizontal: true,
                    vertical: true
                },
                drag: true,
                wheel: false
            }
        };

        var workspace = Blockly.inject('blocklyDiv', options);
        workspace.registerToolboxCategoryCallback('MY_BLOCKS', () =>
            Object.values(myBlocks).map((b) => ({ kind: 'block', ...myBlockExample(b) })));

        {% if state %}
            var initState = JSON.parse({{ state | tojson }});
            Blockly.serialization.workspaces.load(initState, workspace);
        {% endif %}

        return workspace;
    }

----

in config/shape/my_blocks

{
  "schema": "shape-block-2",
  "id": "n_example_node_when_605d3290",
  "action": "when",
  "topic": "example_publish",
  "message_type": "std_msgs/String",
  "fields": [
    {
      "name": "data",
      "type": "string"
    }
  ],
  "label": "Quando arriva un testo da example_node, salvalo in"
}

---
{
  "schema": "shape-block-2",
  "id": "n_example_node_send_f2b5e25e",
  "action": "send",
  "topic": "example_subscription",
  "message_type": "std_msgs/String",
  "fields": [
    {
      "name": "data",
      "type": "string"
    }
  ],
  "label": "Invia a example_node il testo"
}

---
nel codice generato:


# ---------- Generated code ---------------

risposta_data = None


def tactigon_shape_setup():
    global risposta_data

ShapeModule.setup = tactigon_shape_setup


def tactigon_shape_function():
    global risposta_data
    ShapeModule.ros2_publish('example_subscription', ShapeModule.ros2_message('std_msgs/String', data=str('ciao')))
    time.sleep(2)

    return True

ShapeModule.function = tactigon_shape_function


def my_block_n_example_node_when_605d3290():
    global risposta_data
    risposta_data = my_block_n_example_node_when_605d3290_message['data']
    ShapeModule.debug(risposta_data)

ShapeModule.ros2_register_callback("my_block_n_example_node_when_605d3290", my_block_n_example_node_when_605d3290)


def tactigon_shape_close():
    global risposta_data

ShapeModule.close = tactigon_shape_close

---

# in custm_block.js

function loadCustomBlocks(data) {
    ...
    loadMyBlocks(data.my_blocks);
    ...
// Blocks declared by the user, one JSON file each (see my_blocks.py)
const MY_BLOCK_PREFIX = "my_block_";
const MY_BLOCK_RESERVED = ["data", "code", "debug", "main", "touch", "gesture"]; // refused by the editor as variable names
let myBlocks = {};

// Blockly would write "id" as "id2" in the code, because Python already uses it: better a name that stays the same
function myBlockVariable(name) {
    if (name == "data") return "value";
    const taken = MY_BLOCK_RESERVED.includes(name) || python.pythonGenerator.RESERVED_WORDS_.includes(`,${name},`);
    return taken ? `${name}_value` : name;
}

function loadMyBlocks(blocks) {
    myBlocks = Object.fromEntries((blocks || []).map((b) => [MY_BLOCK_PREFIX + b.id, b]));

    const definitions = Object.entries(myBlocks).map(([type, b]) => {
        const single = b.fields.length == 1;
        const base = {
            "type": type,
            "colour": 160,
            "tooltip": `${b.topic} (${b.message_type})`,
            "helpUrl": "",
            "message0": [b.label, ...b.fields.map((f, i) => single ? `%${i + 1}` : `${f.name} %${i + 1}`)].join(" ")
        };

        if (b.action == "send") {
            return {
                ...base,
                "args0": b.fields.map((f) => f.values
                    ? { "type": "field_dropdown", "name": f.name, "options": f.values.map((v) => [v, v]) }
                    : { "type": "input_value", "name": f.name }),
                "inputsInline": true,
                "previousStatement": null,
                "nextStatement": null
            };
        }

        // One row for the simple values, then one for each group: "p1  x [p1_x]  y [p1_y]"
        const groups = {};
        b.fields.forEach((f) => (groups[f.path ? f.path.split(".").slice(0, -1).join(".") : ""] ??= []).push(f));
        const rows = [[b.label, groups[""] || []], ...Object.entries(groups).filter(([name]) => name)];
        const block = { ...base };
        rows.forEach(([text, fields], row) => {
            block[`message${row}`] = [text, ...fields.map((f, i) => single && !f.path ? `%${i + 1}` : `${(f.path || f.name).split(".").pop()} %${i + 1}`)].join(" ");
            block[`args${row}`] = fields.map((f) => ({
                "type": "field_variable",
                "name": f.name,
                "variable": myBlockVariable(f.name)
            }));
            if (rows.length > 1) {
                block[`message${row}`] += ` %${fields.length + 1}`;
                block[`args${row}`].push({ "type": "input_dummy" });
            }
        });
        block[`message${rows.length}`] = "do %1";
        block[`args${rows.length}`] = [{ "type": "input_statement", "name": "function" }];
        return block;
    });

    Blockly.common.defineBlocks(Blockly.common.createBlockDefinitionsFromJsonArray(definitions));
}

// The block as it is in the menu: boxes to fill in and, if declared, the SHAPE text block already joined
function myBlockExample(b) {
    const block = { type: MY_BLOCK_PREFIX + b.id };
    if (b.action != "send") return block;

    block.inputs = {};
    for (const f of b.fields.filter((f) => !f.values)) {
        const type = f.type == "string" ? "text" : f.type == "bool" ? "logic_boolean" : "math_number";
        block.inputs[f.name] = b.transform && f.type == "string"
            ? { block: { type: "text_changeCase", fields: { CASE: b.transform.toUpperCase() }, inputs: { TEXT: { shadow: { type } } } } }
            : { shadow: { type } };
    }
    return block;
}

function defineMyBlocksGenerators() {
    for (const [type, b] of Object.entries(myBlocks)) {
        python.pythonGenerator.forBlock[type] = b.action == "send" ? myBlockSend : myBlockWhen;
    }
}

function myBlockSend(block, generator) {
    const b = myBlocks[block.type];
    const args = b.fields.map((f) => {
        if (f.values) return `, ${f.name}=${generator.quote_(block.getFieldValue(f.name))}`;
        const value = generator.valueToCode(block, f.name, python.Order.NONE);
        const cast = { string: "str", bool: "bool" }[f.type] || (f.type.startsWith("float") ? "float" : "int");
        return value ? `, ${f.name}=${cast}(${value})` : "";
    }).join("");
    return `ShapeModule.ros2_publish(${generator.quote_(b.topic)}, ShapeModule.ros2_message(${generator.quote_(b.message_type)}${args}))\n`;
}

function myBlockWhen(block, generator) {
    const b = myBlocks[block.type];
    const names = block.workspace.getAllVariables().map((v) => generator.getVariableName(v.getId())).join(', ');
    const indent = Blockly.Python.INDENT;
    const message = `${block.type}_message`;
    const value = (f) => {
        const [first, ...inside] = (f.path || f.name).split(".");
        return [b.each ? `${message}_item.${first}` : `${message}[${generator.quote_(first)}]`, ...inside].join(".");
    };
    const body = b.fields.map((f) => `${indent}${generator.getVariableName(block.getFieldValue(f.name))} = ${value(f)}\n`).join("") +
        (generator.statementToCode(block, 'function') || `${indent}pass\n`);

    return `def ${block.type}():\n` +
        (names ? `${indent}global ${names}\n` : "") +
        (b.each ? `${indent}for ${message}_item in ${message}[${generator.quote_(b.each)}]:\n` + generator.prefixLines(body, indent) : body) + '\n' +
        `ShapeModule.ros2_register_callback("${block.type}", ${block.type})\n\n`;
}

function getMyBlocks(workspace, action) {
    return workspace.getAllBlocks(false).filter((block) => myBlocks[block.type]?.action == action);
}

---


# valutazione finale

The whole "Blocchi da un nodo" pipeline is built as a selector and wrapper around existing ROS 2 topics, not a code generator:The AI only picks from a fixed menu. As your richieste.jsonl showed, propose_blocks just returns a node name and a blocks selector (from the nodes currently available: camera_tracking, example_node, and test_node). It does not write new code, custom descriptions, or new behavior.SHAPE only knows two block shapes. In custom_blocks.js, every shape-block-2 JSON file in my_blocks/ compiles into one of two hardcoded templates:send: publishes a message (ShapeModule.ros2_publish(...)) with an optional transform (like upper/lower case) on outgoing string inputs only.when: subscribes to a topic (ShapeModule.ros2_register_callback(...)), copies message fields into Blockly variables (looping if each is set), and runs whatever you snap into do.Every block is verified against a real ROS 2 message. message_problem in extension.py refuses any block whose message type isn't installed or whose fields don't match the real .msg definition.What it can vs. cannot createWorksDoes not workWrappers for topics of Python ROS 2 nodes in ros/nodes (with messages in ros/msgs)Arbitrary custom logic inside a block (e.g., "receive text, uppercase it, and print")Text, numbers, and booleans in both directionsInventing a new ROS 2 node or topic that doesn't existCompound data (like points with x, y) and lists of them, incoming (when) onlyOutgoing compound/list messages, or image topicsPicking/labeling blocks via Italian natural language (works best when the node has a README table of topics)

## valutazione finale scritta da un umano

la creazione dei blocchi non genera codice nuovo da 0, quello che fa è legarsi a nodi/tipi di messaggi gia esistenti e wrappa un possibile invio o ricezione su un topic in un singolo blocco
a tutti gli effetti crea per ogni nodo esterno un nuovo publish e receive. il vantaggio piu grande è lo scompattamento del payload in automatico