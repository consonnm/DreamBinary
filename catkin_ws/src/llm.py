import json
import re  
from typing import Optional

import rospy

from openai import OpenAI
from logger_config import log

class LLM:
    def __init__(self, base_url, model_name):
        self.base_url = base_url
        self.model_name = model_name
        self.client = OpenAI(
            api_key="EMPTY",
            base_url=f"{self.base_url}/v1",
        )
        
        
        self.analyze_instruction_prompt = """
You are a navigation instruction parser. Parse the instruction into simple action-target pairs.

Instruction: {}

## CRITICAL CONSTRAINTS:
- Actions are STRICTLY LIMITED to: "TURN", "GOTO", "STOP" - NO OTHER ACTIONS ALLOWED
- You MUST NOT generate actions like "GO STRAIGHT", "MOVE FORWARD", "GO", etc.
- Any forward movement to a target is ALWAYS "GOTO"

## Core Rules:
1. Extract only the essential navigation targets and turns
2. Ignore modifiers like "bypass pedestrians", "avoid obstacles" - these are execution details
3. Each task has only two fields: "action" and "target"
4. Actions are STRICTLY: "TURN", "GOTO", "STOP" - NO EXCEPTIONS
5. Targets for TURN: "left", "right", "back"
6. Targets for GOTO: "tree", "bench", "traffic_cone", "billboard", "trash", "barrel", "fire_hydrant", "tractor_trailer"

## Parsing Patterns:
- "move forward to X" → GOTO X
- "go straight to X" → GOTO X
- "move to X" → GOTO X
- "turn right/left/back" → TURN right/left/back
- "head to your right" → TURN right
- "go to X, then Y" → GOTO X, GOTO Y
- "past X and stop at Y" → GOTO X, GOTO Y (ignore "past")
- "bypass pedestrians and go to X" → GOTO X (ignore obstacles)

## Examples:
Input: "move forward and stop at the tree"
Output: [{{"action": "GOTO", "target": "tree"}}, {{"action": "STOP", "target": ""}}]

Input: "turn back, go straight to the tree, turn right, move until reach the bench"
Output: [{{"action": "TURN", "target": "back"}}, {{"action": "GOTO", "target": "tree"}}, {{"action": "TURN", "target": "right"}}, {{"action": "GOTO", "target": "bench"}}, {{"action": "STOP", "target": ""}}]

REMEMBER: ONLY use "TURN", "GOTO", "STOP" as actions. Return ONLY the JSON array:
"""

        # 到达检测的提示词 - 只检测非常近的目标
        self.arrival_detection_prompt = """
You are a visual navigation assistant. Look at the provided image and determine if the drone has ACTUALLY REACHED the specified target (very close proximity).

Target: {}

## STRICT Arrival Detection Rules:
1. The target must be EXTREMELY CLOSE and occupy a significant portion of the image
2. The target should appear LARGE and DETAILED in the view, indicating the drone is RIGHT NEXT to it
3. Only return true if the drone is practically AT the target location
4. For trees: Tree trunk must be very large and detailed, filling significant portion of frame
5. For benches: Bench details (seats, back, legs) must be clearly visible and close
6. For traffic cones: Cone must appear large and detailed, showing texture/surface details
7. For billboards: Must be able to read text clearly, sign fills major portion of view
8. For trash bins: Container details and texture must be clearly visible and large
9. For barrels: Drum surface details and edges must be sharp and prominent
10. For fire hydrants: Individual components (valves, outlets, bolts) must be clearly distinguishable

## CRITICAL: Be VERY strict - only return true when the drone is practically touching the target. Distance objects should return false even if clearly visible.

Return your response in JSON format:
{{"arrived": true/false, "confidence": 0.0-1.0, "reason": "explanation of decision"}}

Only return JSON, no other text.
"""
        
        # 目标位置判断的提示词 - 在较远距离检测位置用于角度调整
        self.target_position_prompt = """
You are a visual navigation assistant. Look at the provided image and determine the position of the specified target relative to the camera view. This is used for heading adjustment when the target is at medium/far distance.

Target: {}

## Position Detection Rules:
1. Look for the target object in the image - it can be at any distance (near, medium, or far)
2. Imagine dividing the image width into thirds: LEFT (0-33%), CENTER (33%-67%), RIGHT (67%-100%)
3. Locate the target object and identify where its CENTER POINT is positioned
4. LEFT: Target's center point is in the leftmost third of the image
5. CENTER: Target's center point is in the middle third of the image  
6. RIGHT: Target's center point is in the rightmost third of the image
7. Be precise - if the target appears to be clearly offset from the center, classify it as LEFT or RIGHT
8. Only use CENTER if the target is truly near the middle of the image horizontally

## Special Target Characteristics:
- **ArUco marker**: Look for a square or rectangular black and white geometric pattern marker. In real camera views, it may appear compressed, deformed, or at an angle. Key identifying features:
  - High-contrast black and white geometric shapes (squares, rectangles)
  - Distinctive pattern that looks artificial/digital compared to natural objects
  - May appear as compressed black/white blocks or shapes due to camera perspective
  - Often mounted on walls, poles, or surfaces at various angles
  - Pattern remains recognizable even when viewed from different angles or distances
  - Stands out as an obviously man-made geometric design against natural backgrounds

## Important:
- This is for HEADING CORRECTION, not arrival detection
- Target can be far away - still determine its position for navigation
- Focus on the CENTER POINT of the target object, not its overall span
- Be strict about LEFT/RIGHT classification - avoid defaulting to CENTER
- If target is clearly offset from image center, classify as LEFT or RIGHT
- If target is not visible at all, return "NOT_FOUND"

Return your response in JSON format:
{{"position": "LEFT/CENTER/RIGHT/NOT_FOUND", "confidence": 0.0-1.0, "reason": "explanation of position decision"}}

Only return JSON, no other text.
"""
        
        # 目标与障碍物区分的提示词
        self.target_obstacle_detection_prompt = """
You are a visual navigation assistant. The robot's sensors detected a nearby obstacle. Look at the provided image and determine if there is the specified target VERY CLOSE to the camera, or if the detected obstacle is something else.

Target: {}

## Detection Rules:
1. Robot sensors detected an obstacle VERY CLOSE to the camera
2. Look for objects that appear LARGE and CLOSE in the image (occupying significant portion of the frame)
3. IGNORE distant objects - even if you see the target far away, focus only on close objects
4. For CLOSE TARGET identification:
   - Trees: Large tree trunk filling significant portion of frame, bark texture clearly visible
   - Benches: Bench seat/backrest very close, material details clearly visible
   - Traffic cones: Large orange cone in foreground, reflective strips/texture clearly visible
   - Billboards: Sign very close, text clearly readable, fills major portion of view
   - Trash bins: Container very close, lid/opening details clearly visible
   - Barrels: Drum very close, surface details and edges sharp and prominent
   - Fire hydrants: Very close hydrant, individual valves/outlets clearly distinguishable
   - Tractor trailer: Vehicle/trailer very close, details clearly visible

## CRITICAL Instructions:
- If you see the target but it's DISTANT/SMALL in the image, return "OBSTACLE" 
- Only return "TARGET" if the target object is VERY CLOSE and LARGE in the frame
- The detected obstacle is something close - focus on foreground objects only
- Distant targets should be ignored for this detection

Return your response in JSON format:
{{"type": "TARGET/OBSTACLE", "confidence": 0.0-1.0, "reason": "explanation of identification focusing on close vs distant objects"}}

Only return JSON, no other text.
"""
        
    def _extract_json_from_response(self, response: str):
        """从LLM响应中提取JSON"""
        try:
            # 尝试直接解析整个响应
            return json.loads(response)
        except:
            # 查找JSON部分
            json_pattern = r'(\{.*\}|\[.*\])'
            matches = re.findall(json_pattern, response, re.DOTALL)
            if matches:
                try:
                    return json.loads(matches[0])
                except:
                    pass
            
            # 如果都失败了，返回默认值
            if '[' in response:
                return []
            else:
                return {}
    
    
    
    def parse_instruction(self, instruction: str):
        prompt = self.analyze_instruction_prompt.format(instruction)
        response = self.client.chat.completions.create(
            model=self.model_name,
            messages=[{"role": "user", "content": prompt}],
        )
        content = response.choices[0].message.content
        
        log("Parsed instruction: %s", content)
        parsed_result = self._extract_json_from_response(content)
        log("Extracted JSON: %s", parsed_result)
        return parsed_result

    def check_arrival(self, base64_image: str, target: str):
        """
        检查是否已到达指定目标
        
        Args:
            base64_image (str): Base64编码的图像
            target (str): 目标对象名称 (如 "tree", "bench", "traffic_cone" 等)
            
        Returns:
            dict: 包含到达状态、置信度和原因的字典
                {
                    "arrived": bool,
                    "confidence": float (0.0-1.0),
                    "reason": str
                }
        """
        if not base64_image:
            return {"arrived": False, "confidence": 0.0, "reason": "No image provided"}
        # if base64_image:
        #     # save base64 image to file, debug
        #     import base64
        #     import time
        #     with open(f"/user_log/{time.time()}.jpg", "wb") as f:
        #         f.write(base64.b64decode(base64_image))
        
        
        
        prompt = self.arrival_detection_prompt.format(target)
        
        user_message = [
            {"type": "text", "text": prompt},
            {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{base64_image}"}}
        ]
        
        
        # 使用单独的对话来避免污染主要的历史记录
        response = self.client.chat.completions.create(
            model=self.model_name,
            messages=[{"role": "user", "content": user_message}],
        )
        content = response.choices[0].message.content
        log("Arrival detection response: %s", content)
        
        # 解析JSON响应
        result = self._extract_json_from_response(content)
        
        # 确保返回格式正确
        if isinstance(result, dict) and "arrived" in result:
            return {
                "arrived": bool(result.get("arrived", False)),
                "confidence": float(result.get("confidence", 0.0)),
                "reason": str(result.get("reason", "No reason provided"))
            }
        else:
            return {"arrived": False, "confidence": 0.0, "reason": "Invalid response format"}

    def detect_target_position(self, base64_image: str, target: str):
        """
        检测目标在图像中的位置（左中右）
        
        Args:
            base64_image (str): Base64编码的图像
            target (str): 目标对象名称
            
        Returns:
            dict: 包含位置、置信度和原因的字典
                {
                    "position": str ("LEFT"/"CENTER"/"RIGHT"),
                    "confidence": float (0.0-1.0),
                    "reason": str
                }
        """
        if not base64_image:
            return {"position": "CENTER", "confidence": 0.0, "reason": "No image provided"}
        
        prompt = self.target_position_prompt.format(target)
        
        user_message = [
            {"type": "text", "text": prompt},
            {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{base64_image}"}}
        ]
        
        try:
            response = self.client.chat.completions.create(
                model=self.model_name,
                messages=[{"role": "user", "content": user_message}],
            )
            content = response.choices[0].message.content
            log("Target position detection response: %s", content)
            
            # 解析JSON响应
            result = self._extract_json_from_response(content)
            log("Extracted JSON: %s", result)
            # 确保返回格式正确
            if isinstance(result, dict) and "position" in result:
                position = result.get("position", "CENTER").upper()
                if position not in ["LEFT", "CENTER", "RIGHT", "NOT_FOUND"]:
                    position = "CENTER"
                    
                return {
                    "position": position,
                    "confidence": float(result.get("confidence", 0.0)),
                    "reason": str(result.get("reason", "No reason provided"))
                }
            else:
                return {"position": "CENTER", "confidence": 0.0, "reason": "Invalid response format"}
                
        except Exception as e:
            log("Error in target position detection: %s", str(e))
            return {"position": "CENTER", "confidence": 0.0, "reason": f"Detection error: {str(e)}"}

    def identify_target_or_obstacle(self, base64_image: str, target: str):
        """
        区分近距离物体是目标还是障碍物
        
        Args:
            base64_image (str): Base64编码的图像
            target (str): 目标对象名称
            
        Returns:
            dict: 包含类型、置信度和原因的字典
                {
                    "type": str ("TARGET"/"OBSTACLE"),
                    "confidence": float (0.0-1.0),
                    "reason": str
                }
        """
        if not base64_image:
            return {"type": "OBSTACLE", "confidence": 0.0, "reason": "No image provided"}
        
        prompt = self.target_obstacle_detection_prompt.format(target)
        
        user_message = [
            {"type": "text", "text": prompt},
            {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{base64_image}"}}
        ]
        
        try:
            response = self.client.chat.completions.create(
                model=self.model_name,
                messages=[{"role": "user", "content": user_message}],
            )
            content = response.choices[0].message.content
            log("Target/Obstacle identification response: %s", content)
            
            # 解析JSON响应
            result = self._extract_json_from_response(content)
            
            # 确保返回格式正确
            if isinstance(result, dict) and "type" in result:
                object_type = result.get("type", "OBSTACLE").upper()
                if object_type not in ["TARGET", "OBSTACLE"]:
                    object_type = "OBSTACLE"
                    
                return {
                    "type": object_type,
                    "confidence": float(result.get("confidence", 0.0)),
                    "reason": str(result.get("reason", "No reason provided"))
                }
            else:
                return {"type": "OBSTACLE", "confidence": 0.0, "reason": "Invalid response format"}
                
        except Exception as e:
            log("Error in target/obstacle identification: %s", str(e))
            return {"type": "OBSTACLE", "confidence": 0.0, "reason": f"Identification error: {str(e)}"}

