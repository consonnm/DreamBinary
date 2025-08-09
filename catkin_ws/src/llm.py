import requests


class LLM:
    def __init__(self, base_url, model_name):
        self.base_url = base_url
        self.model_name = model_name

    def gen(self, prompt, max_tokens=512, temperature=0.7):
        url = f"{self.base_url}/v1/completions"
        headers = {"Content-Type": "application/json"}
        data = {"model": self.model_name, "prompt": prompt, "max_tokens": max_tokens, "temperature": temperature}

        response = requests.post(url, headers=headers, json=data)
        response.raise_for_status()

        result = response.json()
        return result["choices"][0]["text"]


if __name__ == "__main__":
    llm = LLM(base_url="http://localhost:1234", model_name="data/Qwen/Qwen2.5-VL-3B-Instruct-AWQ")
    print(llm.gen("What is the capital of France?"))


