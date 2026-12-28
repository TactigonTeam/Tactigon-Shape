import queue
import threading
import tkinter as tk
from tkinter import ttk, messagebox

import rclpy
from rclpy.node import Node

from braccio_ros_msgs.msg import (
    BraccioCommand,
    BraccioMove,
    BraccioWrist,
    BraccioGripper,
    BraccioHome,
    BraccioOn,
    BraccioOff,
    BraccioResponse,
)


COMMAND_TOPIC = '/braccio/command'
MOVE_TOPIC = '/braccio/move'
WRIST_TOPIC = '/braccio/wrist'
GRIPPER_TOPIC = '/braccio/gripper'
HOME_TOPIC = '/braccio/home'
ON_TOPIC = '/braccio/on'
OFF_TOPIC = '/braccio/off'
STATUS_TOPIC = '/braccio/status'

WRIST_STATES = ('HORIZONTAL', 'VERTICAL')
GRIPPER_STATES = ('OPEN', 'CLOSE')


class BraccioTesterNode(Node):
    def __init__(self, responses: 'queue.Queue[str]'):
        super().__init__('braccio_tester')
        self._responses = responses

        self._command_pub = self.create_publisher(BraccioCommand, COMMAND_TOPIC, 10)
        self._move_pub = self.create_publisher(BraccioMove, MOVE_TOPIC, 10)
        self._wrist_pub = self.create_publisher(BraccioWrist, WRIST_TOPIC, 10)
        self._gripper_pub = self.create_publisher(BraccioGripper, GRIPPER_TOPIC, 10)
        self._home_pub = self.create_publisher(BraccioHome, HOME_TOPIC, 10)
        self._on_pub = self.create_publisher(BraccioOn, ON_TOPIC, 10)
        self._off_pub = self.create_publisher(BraccioOff, OFF_TOPIC, 10)

        self.create_subscription(BraccioResponse, STATUS_TOPIC, self._on_response, 10)

    def _on_response(self, msg: BraccioResponse):
        self._responses.put(f'success={msg.success} status={msg.status} move_time={msg.move_time:.2f}s')

    def publish_command(self, x: int, y: int, z: int, wrist: str, gripper: str):
        self._command_pub.publish(BraccioCommand(x=x, y=y, z=z, wrist_state=wrist, gripper_state=gripper))

    def publish_move(self, x: int, y: int, z: int):
        self._move_pub.publish(BraccioMove(x=x, y=y, z=z))

    def publish_wrist(self, wrist: str):
        self._wrist_pub.publish(BraccioWrist(wrist_state=wrist))

    def publish_gripper(self, gripper: str):
        self._gripper_pub.publish(BraccioGripper(gripper_state=gripper))

    def publish_home(self):
        self._home_pub.publish(BraccioHome())

    def publish_on(self):
        self._on_pub.publish(BraccioOn())

    def publish_off(self):
        self._off_pub.publish(BraccioOff())


class App(tk.Tk):
    def __init__(self, node: BraccioTesterNode, responses: 'queue.Queue[str]'):
        super().__init__()
        self._node = node
        self._responses = responses
        self.title('Braccio Tester')
        self.resizable(False, False)
        self._build_ui()
        self.after(100, self._poll_responses)

    def _build_ui(self):
        pad = {'padx': 10, 'pady': 6}

        self._x = tk.StringVar(value='0')
        self._y = tk.StringVar(value='100')
        self._z = tk.StringVar(value='100')
        self._wrist = tk.StringVar(value=WRIST_STATES[0])
        self._gripper = tk.StringVar(value=GRIPPER_STATES[0])

        # ── Position / command ──────────────────────────────────────────
        move_frame = ttk.LabelFrame(self, text=f'Position ({MOVE_TOPIC}, {COMMAND_TOPIC})')
        move_frame.pack(fill='x', **pad)

        for col, (label, var) in enumerate((('X', self._x), ('Y', self._y), ('Z', self._z))):
            ttk.Label(move_frame, text=label).grid(row=0, column=col * 2, padx=(8, 2), pady=6)
            ttk.Entry(move_frame, textvariable=var, width=7).grid(row=0, column=col * 2 + 1, padx=(0, 8), pady=6)

        ttk.Button(move_frame, text='Move only', command=self._on_move).grid(row=0, column=6, padx=6)

        ttk.Label(move_frame, text='Wrist').grid(row=1, column=0, columnspan=2, pady=6)
        ttk.Combobox(move_frame, textvariable=self._wrist, values=WRIST_STATES, state='readonly', width=12).grid(
            row=1, column=2, columnspan=2, pady=6
        )
        ttk.Label(move_frame, text='Gripper').grid(row=1, column=4, columnspan=1, pady=6)
        ttk.Combobox(move_frame, textvariable=self._gripper, values=GRIPPER_STATES, state='readonly', width=8).grid(
            row=1, column=5, pady=6
        )
        ttk.Button(move_frame, text='Full command', command=self._on_command).grid(row=1, column=6, padx=6)

        # ── Wrist / gripper only ─────────────────────────────────────────
        part_frame = ttk.LabelFrame(self, text=f'Wrist ({WRIST_TOPIC}) / Gripper ({GRIPPER_TOPIC}) only')
        part_frame.pack(fill='x', **pad)

        for state in WRIST_STATES:
            ttk.Button(part_frame, text=f'Wrist {state}', command=lambda s=state: self._on_wrist(s)).pack(
                side='left', padx=6, pady=6
            )
        for state in GRIPPER_STATES:
            ttk.Button(part_frame, text=f'Gripper {state}', command=lambda s=state: self._on_gripper(s)).pack(
                side='left', padx=6, pady=6
            )

        # ── Home / on / off ──────────────────────────────────────────────
        ctrl_frame = ttk.LabelFrame(self, text='Home / Motors')
        ctrl_frame.pack(fill='x', **pad)

        ttk.Button(ctrl_frame, text='Home', command=self._node.publish_home).pack(side='left', padx=6, pady=6)
        ttk.Button(ctrl_frame, text='On', command=self._node.publish_on).pack(side='left', padx=6, pady=6)
        ttk.Button(ctrl_frame, text='Off', command=self._node.publish_off).pack(side='left', padx=6, pady=6)

        # ── Log ─────────────────────────────────────────────────────────
        log_frame = ttk.LabelFrame(self, text=f'Log (responses on {STATUS_TOPIC})')
        log_frame.pack(fill='both', expand=True, **pad)

        self._log = tk.Text(log_frame, height=10, width=70, state='disabled', wrap='word')
        self._log.pack(fill='both', expand=True, padx=4, pady=4)

    def _log_message(self, text: str):
        self._log.configure(state='normal')
        self._log.insert('end', text + '\n')
        self._log.see('end')
        self._log.configure(state='disabled')

    def _poll_responses(self):
        while True:
            try:
                self._log_message(f'<< {self._responses.get_nowait()}')
            except queue.Empty:
                break
        self.after(100, self._poll_responses)

    def _coordinates(self) -> tuple[int, int, int] | None:
        try:
            return int(self._x.get()), int(self._y.get()), int(self._z.get())
        except ValueError:
            messagebox.showwarning('Invalid coordinates', 'X, Y e Z devono essere numeri interi.')
            return None

    def _on_move(self):
        coords = self._coordinates()
        if coords:
            self._node.publish_move(*coords)
            self._log_message(f'>> move {coords}')

    def _on_command(self):
        coords = self._coordinates()
        if coords:
            self._node.publish_command(*coords, self._wrist.get(), self._gripper.get())
            self._log_message(f'>> command {coords} wrist={self._wrist.get()} gripper={self._gripper.get()}')

    def _on_wrist(self, state: str):
        self._node.publish_wrist(state)
        self._log_message(f'>> wrist {state}')

    def _on_gripper(self, state: str):
        self._node.publish_gripper(state)
        self._log_message(f'>> gripper {state}')


def main():
    rclpy.init()
    responses: 'queue.Queue[str]' = queue.Queue()
    node = BraccioTesterNode(responses)

    # Spin rclpy in a background thread so the GUI stays responsive
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    app = App(node, responses)
    app.mainloop()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
