import json
import math

from geometry_msgs.msg import Point, Vector3
from magv_vln_msgs.msg import PositionCommand
from state import State


class PositionController:
    def __init__(self, pub_discrete):
        self.pub_discrete = pub_discrete

    def forward(self, state: State, distance: float):
        x = state.x + distance * math.cos(state.yaw)
        y = state.y + distance * math.sin(state.yaw)
        z = state.z
        goal = PositionCommand(position=Point(x, y, z), velocity=Vector3(0, 0, 0), yaw=state.yaw, yaw_dot=0.0)
        self.pub_discrete.publish(goal)

    def turn(self, state: State, dyaw: float):
        # degree to radian
        dyaw = dyaw * math.pi / 180.0
        yaw = state.yaw + dyaw
        goal = PositionCommand(
            position=Point(state.x, state.y, state.z), velocity=Vector3(0, 0, 0), yaw=yaw, yaw_dot=0.0
        )
        self.pub_discrete.publish(goal)

    def move(self, state: State, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, dyaw: float = 0.0):
        dyaw_rad = dyaw * math.pi / 180.0
        x = state.x + dx
        y = state.y + dy
        z = state.z + dz
        yaw = state.yaw + dyaw_rad
        goal = PositionCommand(position=Point(x, y, z), velocity=Vector3(0, 0, 0), yaw=yaw, yaw_dot=0.0)
        self.pub_discrete.publish(goal)

    def execute_command(self, state: State, command_json) -> bool:
        try:
            command = json.loads(command_json) if isinstance(command_json, str) else command_json
            function_name = command.get("function")
            args = command.get("args", {})

            if hasattr(self, function_name) and callable(getattr(self, function_name)):
                method = getattr(self, function_name)
                method(state, **args)
                return True
            else:
                print(f"Unknown function: {function_name}")
                return False
        except Exception as e:
            print(f"Error executing command: {e}")
            return False


class VelocityController:
    pass
