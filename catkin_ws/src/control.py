import inspect
import json
import math

import rospy
from constant import MAX_ANGLE, MAX_DISTANCE
from geometry_msgs.msg import Point, Vector3, Twist
from magv_vln_msgs.msg import PositionCommand
from state import State
from logger_config import log   

class ActionResult:
    SUCCESS = "Success"
    FAIL = "Fail"
    STOP = "Stop"




class VelocityController:
    available_methods = ["forward", "turn", "move", "stop"]

    def __init__(self, pub_velocity):
        self.pub_velocity = pub_velocity
        self.stop_threshold = 2.0  # 2s timeout
        self.last_cmd_time = rospy.Time.now()
    
    def _normalize_angle(self, angle):
        """Normalize angle to [-π, π] range"""
        return (angle + math.pi) % (2 * math.pi) - math.pi
    
    def _clamp(self, value, min_val, max_val):
        """Clamp value to [min_val, max_val] range"""
        return max(min_val, min(value, max_val))
    
    def _get_nearest_cardinal_direction(self, current_yaw):
        """
        获取最接近的标准方向角度
        
        Args:
            current_yaw (float): 当前的yaw角度
            
        Returns:
            float: 最接近的标准方向角度
        """
        # 标准方向：0弧度(右), π/2弧度(上), π弧度(左), -π/2弧度(下)
        cardinal_directions = [0, math.pi/2, math.pi, -math.pi/2]
        
        # 找到最接近的标准方向
        min_diff = float('inf')
        target_direction = 0
        
        for direction in cardinal_directions:
            # 计算角度差，考虑角度的周期性
            diff = abs((current_yaw - direction + math.pi) % (2*math.pi) - math.pi)
            if diff < min_diff:
                min_diff = diff
                target_direction = direction
                
        return target_direction
    
    def quaternion_to_yaw(self, orientation):
        """将四元数转换为yaw角"""
        x = orientation.x
        y = orientation.y
        z = orientation.z
        w = orientation.w

        # 计算yaw角
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return yaw

    def forward(self, state: State, speed: float = 1.0):
        """
        Move forward with specified speed in vehicle frame.
        
        Args:
            speed (float): Forward speed in m/s. Range: [-5, 5]
        """
        speed = self._clamp(speed, -5.0, 5.0)
        
        cmd = Twist()
        cmd.linear.x = speed
        cmd.linear.y = 0.0
        cmd.angular.z = 0.0
        
        self.pub_velocity.publish(cmd)
        self.last_cmd_time = rospy.Time.now()

    def turn(self, state: State, angular_speed: float = 0.5, target_yaw: float = None):
        """
        Turn with specified angular speed or to target yaw angle.
        
        Args:
            angular_speed (float): Angular speed in rad/s. Positive for counter-clockwise. Range: [-π, π]
            target_yaw (float): Target yaw angle in rad. If provided, performs precise turn to target.
        """
        # 如果没有指定目标角度，执行简单的角速度控制
        if target_yaw is None:
            angular_speed = self._clamp(angular_speed, -math.pi, math.pi)
            
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.angular.z = angular_speed
            
            self.pub_velocity.publish(cmd)
            self.last_cmd_time = rospy.Time.now()
            return
            
        # 执行精确转向到目标角度
        self._execute_precise_turn(state, target_yaw, abs(angular_speed))
        
    def _execute_precise_turn(self, state: State, target_yaw: float, angular_speed: float = 0.5):
        """
        执行精确转向到目标角度
        
        Args:
            state: 当前状态
            target_yaw: 目标角度
            angular_speed: 角速度大小
        """
        import time
        
        error_threshold = 0.02  # 误差阈值
        max_correction_attempts = 10  # 最大矫正次数
        
        # 计算初始转向参数
        initial_yaw_error = self._normalize_angle(target_yaw - state.yaw)
        turn_angle = abs(initial_yaw_error)
        turn_speed = angular_speed if initial_yaw_error > 0 else -angular_speed
        
        # 计算执行时间
        execution_time = turn_angle / angular_speed
        log("Calculated turn time: %.2f seconds for angle %.2f rad", execution_time, turn_angle)
        
        correction_attempts = 0
        
        while correction_attempts <= max_correction_attempts:
            # 执行转向命令
            log("Starting turn execution (attempt %d/%d)", correction_attempts + 1, max_correction_attempts + 1)
            
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.angular.z = turn_speed
            self.pub_velocity.publish(cmd)
            
            # 等待相应时间
            time.sleep(execution_time)
            
            # 停止转向
            self.stop(state)
            log("Turn command completed, stopping vehicle")
            
            # 等待里程计更新
            state.wait_for_odometry_update()
            
            # 判断转向误差
            current_yaw = state.yaw
            angle_error = abs(self._normalize_angle(current_yaw - target_yaw))
            log("Turn completed. Current yaw: %.3f, Target yaw: %.3f, Error: %.3f", 
                 current_yaw, target_yaw, angle_error)
            
            # 检查是否符合误差要求
            if angle_error <= error_threshold:
                log("Turn completed successfully within error threshold")
                break
            
            correction_attempts += 1
            if correction_attempts <= max_correction_attempts:
                # 计算矫正参数
                correction_angle = self._normalize_angle(target_yaw - current_yaw)
                # 根据矫正角度的符号确定转向方向，使用固定的角速度幅值
                turn_speed = angular_speed if correction_angle > 0 else -angular_speed
                execution_time = abs(correction_angle) / angular_speed
                log("Angle error %.3f exceeds threshold %.3f, performing correction (angle: %.3f, time: %.2f)",
                             angle_error, error_threshold, correction_angle, execution_time)
            else:
                log("Maximum correction attempts reached, accepting current position")
                break

    def move(self, state: State, x: float, y: float, z: float = None, yaw: float = 0.0):
        """
        使用速度控制移动到指定位置：先转向后前进
        
        Args:
            x (float): 目标x坐标
            y (float): 目标y坐标
            z (float): 目标z坐标 (忽略)
            yaw (float): 目标朝向 (忽略，自动计算)
        """
        import time
        
        # 1. 计算目标方向
        dx = x - state.x
        dy = y - state.y
        target_yaw = math.atan2(dy, dx)        
        
        # 2. 先转向到目标方向
        self.turn(state, angular_speed=0.5, target_yaw=target_yaw)
        
        # 等待转向完成后的里程计更新
        state.wait_for_odometry_update()
        
        # 3. 精确前进控制
        position_threshold = 0.05  # 位置误差阈值5cm
        max_attempts = 5
        
        for attempt in range(max_attempts):
            # 重新计算当前位置到目标的距离
            current_dx = x - state.x
            current_dy = y - state.y
            current_distance = math.sqrt(current_dx*current_dx + current_dy*current_dy)
            
            log("Attempt %d: Current distance to target: %.3f meters", attempt + 1, current_distance)
            
            if current_distance <= position_threshold:
                log("Successfully arrived at target position (%.3f, %.3f)", x, y)
                break
                
            if current_distance > position_threshold:
                # 重新计算方向（可能因为里程计更新导致方向有偏差）
                current_target_yaw = math.atan2(current_dy, current_dx)
                current_yaw_error = self._normalize_angle(current_target_yaw - state.yaw)
                
                # 如果方向偏差较大，重新调整方向
                if abs(current_yaw_error) > 0.05:  # 大于约3度
                    log("Correcting direction: yaw error %.3f rad", current_yaw_error)
                    self.turn(state, angular_speed=0.3, target_yaw=current_target_yaw)
                    state.wait_for_odometry_update()
                    # 重新计算距离（转向后可能有变化）
                    current_dx = x - state.x
                    current_dy = y - state.y
                    current_distance = math.sqrt(current_dx*current_dx + current_dy*current_dy)
                
                # 使用保守的前进策略
                if current_distance > 0.2:  # 距离大于20cm，正常速度
                    move_speed = 0.8
                    move_distance = min(current_distance * 0.8, 0.5)  # 每次最多前进50cm
                elif current_distance > 0.1:  # 距离10-20cm，中等速度
                    move_speed = 0.4
                    move_distance = current_distance * 0.9
                else:  # 距离小于10cm，慢速精确控制
                    move_speed = 0.2
                    move_distance = current_distance
                
                move_time = move_distance / move_speed
                
                log("Moving forward %.3f meters (speed: %.2f m/s, time: %.2f s)", 
                    move_distance, move_speed, move_time)
                self.forward(state, speed=move_speed)
                time.sleep(move_time)
                self.stop(state)
                
                # 等待里程计更新
                state.wait_for_odometry_update()
            else:
                log("Reached target within threshold")
                break
                
        # 最终校验
        final_dx = x - state.x
        final_dy = y - state.y
        final_distance = math.sqrt(final_dx*final_dx + final_dy*final_dy)
        
        if final_distance <= position_threshold:
            log("Successfully reached target position (%.3f, %.3f), error: %.3f m", 
                         x, y, final_distance)
        else:
            log("Failed to reach target precisely. Final error: %.3f m", final_distance)

    def stop(self, state: State):
        """
        Stop the vehicle by sending zero velocities.
        """
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.linear.y = 0.0
        cmd.angular.z = 0.0
        
        self.pub_velocity.publish(cmd)
        self.last_cmd_time = rospy.Time.now()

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
