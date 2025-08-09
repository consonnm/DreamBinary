from openai import OpenAI


class LLM:
    def __init__(self, base_url, model_name):
        self.base_url = base_url
        self.model_name = model_name
        self.client = OpenAI(
            api_key="EMPTY",
            base_url=f"{self.base_url}/v1",
        )

    def gen(self, prompt):
        response = self.client.chat.completions.create(
            model=self.model_name,
            messages=[
                {"role": "system", "content": "You are a helpful assistant."},
                {"role": "user", "content": prompt},
            ],
        )
        return response.choices[0].message.content


if __name__ == "__main__":
    llm = LLM(base_url="http://localhost:1234", model_name="data/Qwen/Qwen2.5-VL-3B-Instruct-AWQ")
    print(llm.gen("What is the capital of France?"))


