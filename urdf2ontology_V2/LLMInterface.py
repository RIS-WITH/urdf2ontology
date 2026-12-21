import ollama
import json
import time
import re

class LLMInterface():
    def __init__(self, model, temperature):
        self.model = model
        self.temperature = temperature
        self.tasks = []
        self.preload_model()
        self.ontology_handler = None
        self.urdf_handler = None
        self.metrics_log = []  # <--- Stores timing records
    
    def preload_model(self):
        ollama.generate(model=self.model,
                        options={"temperature": self.temperature},
                        stream=False,
                        keep_alive=1)
        print(f" ========= model {self.model} loaded ==========")

    def call(self, system_prompt: str, user_prompt: str, task_name: str, json_output: bool = True):
        response = ollama.generate(
            model=self.model,
            system=system_prompt,
            prompt=user_prompt,
            options={"temperature": self.temperature},
            keep_alive=60
        )
        self._extract_metrics(response, task_name, system_prompt, user_prompt)
        if json_output:
            return self._extract_json_from_response(response["response"])
        else:
            return response["response"]
            
    def save_metrics(self, output_path: str):
        """Saves collected timing metrics to a JSON file."""
        with open(output_path, "w") as f:
            json.dump(self.metrics_log, f, indent=4)
        print(f"📊 Saved timing report to {output_path}")

    def _extract_metrics(self, response: dict, task_name: str, system_prompt: str, user_prompt: str):
        # Extract Ollama timings (nanoseconds -> seconds)
        prompt_eval_sec = response.get("prompt_eval_duration", 0) / 1e9
        eval_sec = response.get("eval_duration", 0) / 1e9
        prompt_tokens = response.get("prompt_eval_count", 0)
        eval_tokens = response.get("eval_count", 0)

        print(f"Input Tokens Count: {prompt_tokens} (in {prompt_eval_sec:.3f} s)")
        print(f"Output Tokens Count: {eval_tokens} (in {eval_sec:.3f} s)")

        # Save metrics entry
        self.metrics_log.append({
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "task_name": task_name,
            "prompt_eval_duration_sec": round(prompt_eval_sec, 4),
            "generation_duration_sec": round(eval_sec, 4),
            "total_duration_sec": round(prompt_eval_sec + eval_sec, 4),
            "prompt_tokens": prompt_tokens,
            "completion_tokens": eval_tokens,
            "task_prompt": system_prompt,
            "user_prompt": user_prompt,
            "generation": response["response"]
        })

    def _extract_json_from_response(self, raw_response: str):
        json_answer = None

        code_block_match = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", raw_response, re.DOTALL)
        
        if code_block_match:
            try:
                json_answer = json.loads(code_block_match.group(1).strip())
            except json.JSONDecodeError:
                pass

        if json_answer is None:
            outer_braces = re.search(r"(\{.*\})", raw_response, re.DOTALL)
            if outer_braces:
                try:
                    json_answer = json.loads(outer_braces.group(1).strip())
                except json.JSONDecodeError:
                    print(f"[ERROR] Found structural braces but failed parsing content for entry.")

        return json_answer