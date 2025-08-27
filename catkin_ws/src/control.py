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
    available_methods = ["forward", "turn", "move", "stop", "obstacle_avoidance"]

    def __init__(self, pub_velocity):
        self.pub_velocity = pub_velocity
        self.stop_threshold = 2.0  # 2s timeout
        self.last_cmd_time = rospy.Time.now()
        self.cmd_publish_rate = 10  # 10Hz 发布频率
        
        # 避障参数
        self.avoidance_forward_distance = 1.5  # 每次前进距离
        self.avoidance_turn_angle = math.pi / 2  # 90度转向
    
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

    def forward(self, state: State, speed: float = 1.0, target_distance: float = None):
        """
        Move forward with specified speed or to target distance.
        
        Args:
            speed (float): Forward speed in m/s. Range: [-5, 5]
            target_distance (float): Target distance in meters. If provided, performs precise forward movement.
        """
        # 如果没有指定目标距离，执行简单的速度控制
        if target_distance is None:
            speed = self._clamp(speed, -5.0, 5.0)
            
            cmd = Twist()
            cmd.linear.x = speed
            cmd.linear.y = 0.0
            cmd.linear.z = 0.0
            cmd.angular.x = 0.0
            cmd.angular.y = 0.0
            cmd.angular.z = 0.0
            
            self.pub_velocity.publish(cmd)
            self.last_cmd_time = rospy.Time.now()
            return
            
        # 执行精确前进到目标距离
        self._execute_precise_forward(state, target_distance, abs(speed))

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
            cmd.linear.z = 0.0
            cmd.angular.x = 0.0
            cmd.angular.y = 0.0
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
        # log("Calculated turn time: %.2f seconds for angle %.2f rad", execution_time, turn_angle)
        
        correction_attempts = 0
        
        while correction_attempts <= max_correction_attempts:
            # 执行转向命令
            # log("Starting turn execution (attempt %d/%d)", correction_attempts + 1, max_correction_attempts + 1)
            
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.linear.z = 0.0
            cmd.angular.x = 0.0
            cmd.angular.y = 0.0
            cmd.angular.z = turn_speed
            self.pub_velocity.publish(cmd)
            
            # 等待相应时间
            time.sleep(execution_time)
            
            # 停止转向
            self.stop(state)
            # log("Turn command completed, stopping vehicle")
            
            # 等待里程计更新
            state.wait_for_odometry_update()
            
            # 判断转向误差
            current_yaw = state.yaw
            angle_error = abs(self._normalize_angle(current_yaw - target_yaw))
            # log("Turn completed. Current yaw: %.3f, Target yaw: %.3f, Error: %.3f", 
            #      current_yaw, target_yaw, angle_error)
            
            # 检查是否符合误差要求
            if angle_error <= error_threshold:
                # log("Turn completed successfully within error threshold")
                break
            
            correction_attempts += 1
            if correction_attempts <= max_correction_attempts:
                # 计算矫正参数
                correction_angle = self._normalize_angle(target_yaw - current_yaw)
                # 根据矫正角度的符号确定转向方向，使用固定的角速度幅值
                turn_speed = angular_speed if correction_angle > 0 else -angular_speed
                execution_time = abs(correction_angle) / angular_speed
                # log("Angle error %.3f exceeds threshold %.3f, performing correction (angle: %.3f, time: %.2f)",
                #              angle_error, error_threshold, correction_angle, execution_time)
            else:
                # log("Maximum correction attempts reached, accepting current position")
                break

    def _execute_precise_forward(self, state: State, target_distance: float, speed: float = 0.5):
        """
        执行精确前进到目标距离
        
        Args:
            state: 当前状态
            target_distance: 目标距离（米）
            speed: 前进速度
        """
        import time
        
        error_threshold = 0.05  # 位置误差阈值5cm
        max_correction_attempts = 10  # 最大矫正次数
        
        # 记录起始位置
        start_x = state.x
        start_y = state.y
        
        correction_attempts = 0
        
        while correction_attempts <= max_correction_attempts:
            log("Forward 尝试 %d: 当前位置 (%.3f, %.3f), 起始位置 (%.3f, %.3f)", 
                correction_attempts, state.x, state.y, start_x, start_y)
            log("目标距离: %.3f m", target_distance)
            # 计算当前已移动的距离
            current_dx = state.x - start_x
            current_dy = state.y - start_y
            moved_distance = math.sqrt(current_dx*current_dx + current_dy*current_dy)
            remaining_distance = target_distance - moved_distance
            
            log("已移动距离: %.3f m, 剩余距离: %.3f m", moved_distance, remaining_distance)
            
            # 检查是否已达到目标距离
            if abs(remaining_distance) <= error_threshold:
                log("前进完成，距离误差 %.3f m 在阈值 %.3f m 内", abs(remaining_distance), error_threshold)
                break
            
            # 使用固定加速度3 m/s²精确计算移动时间
            acceleration = 3.0  # 固定加速度 3 m/s²
            move_speed = speed if remaining_distance > 0 else -speed
            distance_to_move = abs(remaining_distance)
            
            # 计算加速到目标速度所需的时间和距离
            accel_time = abs(move_speed) / acceleration
            accel_distance = 0.5 * acceleration * accel_time * accel_time
            
            if distance_to_move <= 2 * accel_distance:
                # 短距离：只有加速和减速阶段，无匀速阶段
                # 使用 s = 0.5 * a * t² 求解，其中最大速度为 sqrt(a * s)
                max_achievable_speed = math.sqrt(acceleration * distance_to_move / 2)
                actual_speed = min(abs(move_speed), max_achievable_speed)
                execution_time = 2 * math.sqrt(distance_to_move / acceleration)
                move_speed = actual_speed if remaining_distance > 0 else -actual_speed
            else:
                # 长距离：加速 + 匀速 + 减速
                const_speed_distance = distance_to_move - 2 * accel_distance
                const_speed_time = const_speed_distance / abs(move_speed)
                execution_time = 2 * accel_time + const_speed_time

            

            log("执行前进: 速度 %.3f m/s, 执行时间 %.3f s", move_speed, execution_time)
            
            # 执行前进命令
            cmd = Twist()
            cmd.linear.x = move_speed
            cmd.linear.y = 0.0
            cmd.linear.z = 0.0
            cmd.angular.x = 0.0
            cmd.angular.y = 0.0
            cmd.angular.z = 0.0
            # 持续发送命令直到完成
            self._continuous_publish_cmd(cmd, execution_time)
            
            # 停止移动
            self.stop(state)
            log("前进命令执行完毕，已停止")
            
            # 等待里程计更新
            log("等待里程计更新...")
            state.wait_for_odometry_update()
            log("里程计更新完成")
            
            correction_attempts += 1
            if correction_attempts > max_correction_attempts:
                log("达到最大尝试次数 %d，停止前进矫正", max_correction_attempts)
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
        
        position_threshold = 0.05  # 位置误差阈值5cm
        max_attempts = 3  # 最大重复尝试次数
        
        for attempt in range(max_attempts):
            # log("Move attempt %d/%d", attempt + 1, max_attempts)
            # log("MOVE Current Position: (%.3f, %.3f, %.3f, %.3f), Target Position: (%.3f, %.3f, %.3f, %.3f)", 
            #     state.x, state.y, state.z, state.yaw, x, y, z if z is not None else 0.0, yaw)
            # 1. 计算目标方向
            dx = x - state.x
            dy = y - state.y
            current_distance = math.sqrt(dx*dx + dy*dy)
            
            # 检查是否已到达目标
            if current_distance <= position_threshold:
                # log("Successfully arrived at target position (%.3f, %.3f), error: %.3f m", 
                #     x, y, current_distance)
                break
                
            target_yaw = math.atan2(dy, dx)        
            
            # 2. 先转向到目标方向
            self.turn(state, angular_speed=1, target_yaw=target_yaw)
            # log("Turned to face target direction (%.3f rad)", target_yaw)
            # log("Current position: (%.3f, %.3f), Target position: (%.3f, %.3f)", state.x, state.y, x, y)
            state.wait_for_odometry_update()
            # log("MOVE Current Position after turn: (%.3f, %.3f, %.3f, %.3f), Target Position: (%.3f, %.3f, %.3f, %.3f)", 
            #     state.x, state.y, state.z, state.yaw, x, y, z if z is not None else 0.0, yaw)
            # 3. 重新计算距离（转向后可能有变化）并使用精确前进
            dx = x - state.x
            dy = y - state.y
            target_distance = math.sqrt(dx*dx + dy*dy)
            self.forward(state, speed=0.5, target_distance=target_distance)
            # log("Current position after forward: (%.3f, %.3f, %.3f, %.3f), Target position: (%.3f, %.3f, %.3f, %.3f)", 
            #     state.x, state.y, state.z, state.yaw, x, y, z if z is not None else 0.0, yaw)
            # 校验本次尝试的结果
            final_dx = x - state.x
            final_dy = y - state.y
            final_distance = math.sqrt(final_dx*final_dx + final_dy*final_dy)
            
            # log("Attempt %d completed. Position error: %.3f m", attempt + 1, final_distance)
            
            if final_distance <= position_threshold:
                break

    def stop(self, state: State):
        """
        Stop the vehicle by sending zero velocities.
        """
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.linear.y = 0.0
        cmd.linear.z = 0.0
        cmd.angular.x = 0.0
        cmd.angular.y = 0.0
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

            
    def execute_obstacle_avoidance(self, state: State):
        """
        执行90度绕行避障的所有步骤 - 顺序完成所有避障动作
        """
        log("=== 开始执行避障序列 ===")
        
        # 记录当前朝向用于最后恢复
        start_yaw = state.yaw
        log("记录初始朝向: %.3f 弧度 (%.1f°)", start_yaw, math.degrees(start_yaw))
        
        try:
            # 步骤1: 右转90度
            log("=== 步骤1: 右转90° ===")
            target_yaw = self._normalize_angle(start_yaw - self.avoidance_turn_angle)
            log("目标朝向: %.3f 弧度 (%.1f°)", target_yaw, math.degrees(target_yaw))
            self._execute_precise_turn(state, target_yaw, 1.0)
            log("右转完成，当前朝向: %.3f 弧度 (%.1f°)", state.yaw, math.degrees(state.yaw))
            
            # 步骤2: 前进0.8m
            log("=== 步骤2: 前进0.8m ===")
            self._execute_precise_forward(state, 0.8, 0.5)
            log("第一段前进完成")
            
            # 步骤3: 左转90度
            log("=== 步骤3: 左转90° ===")
            target_yaw = self._normalize_angle(state.yaw + self.avoidance_turn_angle)
            self._execute_precise_turn(state, target_yaw, 1.0)
            log("第一次左转完成")
            
            # 步骤4: 前进2.5m
            log("=== 步骤4: 前进2.5m ===")
            self._execute_precise_forward(state, 2.5, 0.5)
            log("第二段前进完成")
            
            # 步骤5: 左转90度
            log("=== 步骤5: 左转90° ===")
            target_yaw = self._normalize_angle(state.yaw + self.avoidance_turn_angle)
            self._execute_precise_turn(state, target_yaw, 1.0)
            log("第二次左转完成")
            
            # 步骤6: 前进0.8m
            log("=== 步骤6: 前进0.8m ===")
            self._execute_precise_forward(state, 0.8, 0.5)
            log("第三段前进完成")
            
            # 步骤7: 右转90度恢复原始方向
            log("=== 步骤7: 右转90°恢复方向 ===")
            target_yaw = start_yaw
            self._execute_precise_turn(state, target_yaw, 1.0)
            log("方向恢复完成")
            
        except Exception as e:
            log("避障执行过程中出现异常: %s", str(e))
            
        # 最终停止
        log("=== 避障序列完成，停止车辆 ===")
        self.stop(state)
            

    
    def _continuous_publish_cmd(self, cmd, duration):
        """
        持续发送速度命令直到指定时间结束，防止小车因超时而停止
        
        Args:
            cmd: Twist消息
            duration: 持续时间(秒)
        """
        import time
        
        rate = rospy.Rate(self.cmd_publish_rate)  # 10Hz发布频率
        start_time = time.time()
        
        while (time.time() - start_time) < duration and not rospy.is_shutdown():
            self.pub_velocity.publish(cmd)
            self.last_cmd_time = rospy.Time.now()
            rate.sleep()
        
        # log("Command published for %.2f seconds", time.time() - start_time)
