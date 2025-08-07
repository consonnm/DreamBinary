import math

from geometry_msgs.msg import Point, Vector3
from magv_vln_msgs.msg import PositionCommand
from state import State


class PositionController:
    def __init__(self, pub_discrete):
        self.pub_discrete = pub_discrete

    def move(self, state: State, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0):
        x = state.x + dx * math.cos(state.yaw)
        y = state.y + dy * math.sin(state.yaw)
        z = state.z + dz
        goal = PositionCommand(position=Point(x, y, z), velocity=Vector3(0, 0, 0), yaw=state.yaw, yaw_dot=0.0)
        self.pub_discrete.publish(goal)

    def turn(self, state: State, dyaw: float = 0.0):
        # degree to radian
        dyaw = dyaw * math.pi / 180.0
        yaw = state.yaw + dyaw
        goal = PositionCommand(
            position=Point(state.x, state.y, state.z), velocity=Vector3(0, 0, 0), yaw=yaw, yaw_dot=0.0
        )
        self.pub_discrete.publish(goal)


class VelocityController:
    pass
