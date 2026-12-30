from dataclasses import dataclass
from enum import Enum

class Wrist(Enum):
    HORIZONTAL = 90
    VERTICAL = 0

class Gripper(Enum):
    OPEN = 0
    CLOSE = 73

class Command(Enum):
    MOVE = "P"
    HOME = "H"
    TURN_ON = "1"
    TURN_OFF = "0"

class CommandStatus(Enum):
    EXECUTING = "100"
    OK = "0"
    ERROR_1 = "1"
    ERROR_2 = "2"
    OUT_OF_RANGE = "3"
    TIMEOUT = "99"
    DISCONNECTED = "98"

@dataclass
class BraccioPosition:
    base: float
    shoulder: float
    elbow: float
    wrist: float
    wrist_rotation: Wrist
    gripper: Gripper

    def toString(self) -> str:
        return f"{self.base},{self.shoulder},{self.elbow},{self.wrist},{self.wrist_rotation.value},{self.gripper.value}"

@dataclass
class BraccioCommand:
    command: Command
    position: BraccioPosition | None = None

    @classmethod
    def Move(cls, position: BraccioPosition):
        return cls(Command.MOVE, position)

    @classmethod
    def Home(cls):
        return cls(Command.HOME)

    @classmethod
    def On(cls):
        return cls(Command.TURN_ON)

    @classmethod
    def Off(cls):
        return cls(Command.TURN_OFF)

    def toString(self) -> str:
        pos_string = "," + self.position.toString() if self.position else ""
        return f"{self.command.value}{pos_string}"

@dataclass
class BraccioRosConfig:
    debug: bool = False
    address: str = ""
    command_topic: str = "/braccio/command"
    move_topic: str = "/braccio/move"
    wrist_topic: str = "/braccio/wrist"
    gripper_topic: str = "/braccio/gripper"
    home_topic: str = "/braccio/home"
    on_topic: str = "/braccio/on"
    off_topic: str = "/braccio/off"
    status_topic: str = "/braccio/status"
    command_timeout: float = 10

    @classmethod
    def FromJSON(cls, json: dict):
        return cls(
            json.get("debug", False),
            json["address"],
            json.get("command_topic", "/braccio/command"),
            json.get("move_topic", "/braccio/move"),
            json.get("wrist_topic", "/braccio/wrist"),
            json.get("gripper_topic", "/braccio/gripper"),
            json.get("home_topic", "/braccio/home"),
            json.get("on_topic", "/braccio/on"),
            json.get("off_topic", "/braccio/off"),
            json.get("status_topic", "/braccio/status"),
            json.get("command_timeout", 10),
        )

    def toJSON(self) -> dict:
        return dict(
            debug=self.debug,
            address=self.address,
            command_topic=self.command_topic,
            move_topic=self.move_topic,
            wrist_topic=self.wrist_topic,
            gripper_topic=self.gripper_topic,
            home_topic=self.home_topic,
            on_topic=self.on_topic,
            off_topic=self.off_topic,
            status_topic=self.status_topic,
            command_timeout=self.command_timeout,
        )
