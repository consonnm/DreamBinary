import json
import re  
from typing import Optional

import rospy

from control import PositionController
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
        
        # self.system_prompt = (
        #     "You are a helpful assistant. Control the drone to achieve the destination following the instruction. "
        #     "The destination is the black and white pixel marker place. "
        #     "The provided image is the current view of the drone.\n"
        #     "You can use the following commands to control the drone:\n"
        #     "{}\n\n"
        #     "Note:\n"
        #     "1. Please use the available commands to control the drone.\n"
        #     "2. It is recommended to use the smaller value and more times to control the drone.\n"
        #     "3. If `destination score` is provided, it represents the degree of proximity to the destination. "
        #     "A larger score means closer to the destination, so you can make smaller movements. "
        #     "Please just return the command in json format, do not include any other text.\n"
        #     "Example:\n"
        #     '{{"function": "function_name", "args": {{"arg_name": "arg_value"}}}}'
        # ).format("\n".join(str(action) for action in PositionController.available_actions()))
        
        # self.history = [{"role": "system", "content": self.system_prompt}]
        # self.limit = 3
        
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

        # 到达检测的提示词
        self.arrival_detection_prompt = """
You are a visual navigation assistant. Look at the provided image and determine if the drone has reached the specified target.

Target: {}

## Detection Rules:
1. The target should be clearly visible and prominent in the image
2. The target should appear close/large in the view, indicating the drone is near it
3. For trees: Look for tree trunks, branches, and foliage that fill a significant portion of the view
4. For benches: Look for bench structures, seats, or backs that are clearly visible and close
5. For traffic cones: Look for orange cone shapes that appear large in the frame
6. For billboards: Look for large flat rectangular signs or advertising displays
7. For trash bins: Look for cylindrical or rectangular containers
8. For barrels: Look for cylindrical drum-like objects
9. For fire hydrants: Look for red/yellow cylindrical objects with outlets

Return your response in JSON format:
{{"arrived": true/false, "confidence": 0.0-1.0, "reason": "explanation of decision"}}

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
    
    # def gen(self, prompt: str, base64_image: Optional[str] = None):
    #     user_message = [{"type": "text", "text": prompt}]

    #     if base64_image:
    #         # save base64 image to file, debug
    #         import base64
    #         import time

    #         with open(f"/user_log/{time.time()}.jpg", "wb") as f:
    #             f.write(base64.b64decode(base64_image))
    #         user_message.append({"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{base64_image}"}})

    #     self.history.append({"role": "user", "content": user_message})

    #     response = self.client.chat.completions.create(
    #         model=self.model_name,
    #         messages=self.history,
    #     )
    #     content = response.choices[0].message.content
    #     self.history.append({"role": "assistant", "content": content})
    #     if len(self.history) > self.limit:
    #         self.history.pop(1)  # first user message
    #         self.history.pop(1)  # first assistant message
    #     return content
    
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
        if base64_image:
            # save base64 image to file, debug
            import base64
            import time
            with open(f"/user_log/{time.time()}.jpg", "wb") as f:
                f.write(base64.b64decode(base64_image))
        
        
        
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



# if __name__ == "__main__":
#     llm = LLM(base_url="http://localhost:1234", model_name="data/Qwen/Qwen2.5-VL-3B-Instruct-AWQ")
#     print(llm.gen("What is the capital of France?"))