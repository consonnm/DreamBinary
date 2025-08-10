from typing import Optional

from constant import MAX_DISTANCE
from control import PositionController
from openai import OpenAI


class LLM:
    def __init__(self, base_url, model_name):
        self.base_url = base_url
        self.model_name = model_name
        self.client = OpenAI(
            api_key="EMPTY",
            base_url=f"{self.base_url}/v1",
        )
        self.system_prompt = (
            "You are a helpful assistant. Control the drone to complete the task "
            "following the instruction. The image is the current view of the drone.\n"
            "You can use the following commands to control the drone:\n"
            "{}\n\n"
            "If the drone is stopping in `a black and white pixel marker place` currently, "
            'please return \'{{"function": "stop"}}\'.\n\n'
            "Note:\n"
            "1. Please use the available commands to control the drone.\n"
            "2. Move no more than {} meters each time, avoiding the drone crash.\n"
            "3. It is recommended to use the smaller value and more times to control the drone.\n"
            "4. Please check if it is time to stop strictly.\n\n"
            "Please just return the command in json format, do not include any other text.\n"
            "Example:\n"
            '{{"function": "function_name", "args": {{"arg_name": "arg_value"}}}}'
        ).format(["\n".join(str(action) for action in PositionController.available_actions())], MAX_DISTANCE)

        self.history = [{"role": "system", "content": self.system_prompt}]
        self.limit = 3

    def gen(self, prompt: str, base64_image: Optional[str] = None):
        user_message = [{"type": "text", "text": prompt}]

        if base64_image:
            # save base64 image to file, debug
            import base64
            import time

            with open(f"/user_log/{time.time()}.jpg", "wb") as f:
                f.write(base64.b64decode(base64_image))
            user_message.append({"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{base64_image}"}})

        self.history.append({"role": "user", "content": user_message})

        response = self.client.chat.completions.create(
            model=self.model_name,
            messages=self.history,
        )
        content = response.choices[0].message.content
        self.history.append({"role": "assistant", "content": content})
        if len(self.history) > self.limit:
            self.history.pop(1)  # first user message
            self.history.pop(1)  # first assistant message
        return content


if __name__ == "__main__":
    llm = LLM(base_url="http://localhost:1234", model_name="data/Qwen/Qwen2.5-VL-3B-Instruct-AWQ")
    print(llm.gen("What is the capital of France?"))
