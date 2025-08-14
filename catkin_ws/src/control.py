import inspect
import json
import math

import rospy
from constant import MAX_ANGLE, MAX_DISTANCE
from geometry_msgs.msg import Point, Vector3
from magv_vln_msgs.msg import PositionCommand
from state import State
from logger_config import log   

class ActionResult:
    SUCCESS = "Success"
    FAIL = "Fail"
    STOP = "Stop"


class PositionController:
    available_methods = ["forward", "turn", "move", "move_point"]

    def __init__(self, pub_discrete):
        self.pub_discrete = pub_discrete

    def forward(self, state: State, distance: float):
        """
        Move the drone forward by a specified distance.

        Args:
            distance (float): Move forward in meters. Positive value means forward.
                Negative value means backward. value range: [-5, 5]
        """
        distance = min(distance, MAX_DISTANCE)
        x = state.x + distance * math.cos(state.yaw)
        y = state.y + distance * math.sin(state.yaw)
        z = state.z
        goal = PositionCommand(position=Point(x, y, z), velocity=Vector3(0, 0, 0), yaw=state.yaw, yaw_dot=0.0)
        self.pub_discrete.publish(goal)
        rospy.sleep(3.0)

    def turn(self, state: State, dyaw: float):
        """
        Turn the drone by a specified angle.

        Args:
            dyaw (float): Turn in degrees. value range: [-180, 180]
        """
        dyaw = min(dyaw, MAX_ANGLE)
        # degree to radian
        dyaw = dyaw * math.pi / 180.0
        yaw = state.yaw + dyaw
        goal = PositionCommand(
            position=Point(state.x, state.y, state.z), velocity=Vector3(0, 0, 0), yaw=yaw, yaw_dot=0.0
        )
        self.pub_discrete.publish(goal)
        rospy.sleep(3.0)

    def move(self, state: State, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, dyaw: float = 0.0):
        """
        Move the drone to a specified position and orientation.

        Args:
            dx (float): Move in x axis in meters. value range: [-5, 5]
            dy (float): Move in y axis in meters. value range: [-5, 5]
            dz (float): Move in z axis in meters. value range: [-5, 5]
            dyaw (float): Turn in degrees. value range: [-180, 180]
        """
        dx, dy, dz = min(dx, MAX_DISTANCE), min(dy, MAX_DISTANCE), min(dz, MAX_DISTANCE)
        dyaw = min(dyaw, MAX_ANGLE)
        dyaw_rad = dyaw * math.pi / 180.0
        x = state.x + dx
        y = state.y + dy
        z = state.z + dz
        yaw = state.yaw + dyaw_rad
        goal = PositionCommand(position=Point(x, y, z), velocity=Vector3(0, 0, 0), yaw=yaw, yaw_dot=0.0)
        self.pub_discrete.publish(goal)
        rospy.sleep(3.0)
        
        
    def move_point(self, state: State, x: float = 0.0, y: float = 0.0, z: float = 0.0, yaw: float = 0.0):
        """
        Move the drone to a specified absolute position and orientation.

        Args:
            state: Current drone state (for consistency with other methods)
            x (float): Target x coordinate in meters
            y (float): Target y coordinate in meters  
            z (float): Target z coordinate in meters
            yaw (float): Target yaw angle in degrees
        """
        log("Moving to absolute point: x=%.2f, y=%.2f, z=%.2f, yaw=%.2f", x, y, z, yaw)
        
        # 角度转换（如果需要）
        yaw_rad = yaw * math.pi / 180.0 if yaw != 0 else 0.0
        
        goal = PositionCommand(position=Point(x, y, z), velocity=Vector3(0, 0, 0), yaw=yaw_rad, yaw_dot=0.0)
        self.pub_discrete.publish(goal)
        rospy.sleep(3.0)

    @classmethod
    def available_actions(cls):
        actions = []

        for attr_name in cls.available_methods:
            attr = getattr(cls, attr_name)
            if callable(attr) and not attr_name.startswith("_") and attr_name != "execute_command":
                # 获取函数签名
                sig = inspect.signature(attr)
                parameters = {}
                sig_str = ""

                # 提取参数信息（跳过self和state参数）
                for param_name, param in sig.parameters.items():
                    if param_name not in ["self", "state"]:
                        param_info = {
                            "type": param.annotation.__name__ if param.annotation != inspect.Parameter.empty else "Any",
                            "default": param.default if param.default != inspect.Parameter.empty else None,
                            "required": param.default == inspect.Parameter.empty,
                        }
                        parameters[param_name] = param_info
                        sig_str += f"{param_name}: {param_info['type']}, "

                sig_str = "(" + sig_str[:-2] + ")"
                docstring = inspect.getdoc(attr) or "No description available"

                actions.append(
                    {"function": attr_name, "args": parameters, "signature": sig_str, "docstring": docstring}
                )

        return actions

    def execute_command(self, state: State, command_json) -> ActionResult:
        try:
            command = json.loads(command_json) if isinstance(command_json, str) else command_json
            function_name = command.get("function")
            args = command.get("args", {})

            if hasattr(self, function_name) and callable(getattr(self, function_name)):
                method = getattr(self, function_name)
                method(state, **args)
                return ActionResult.SUCCESS
            else:
                rospy.logerr(f"Unknown function: {function_name}")
                return ActionResult.FAIL
        except Exception as e:
            rospy.logerr(f"Error executing command: {e}")
            return ActionResult.FAIL


class VelocityController:
    pass
