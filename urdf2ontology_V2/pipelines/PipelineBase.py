from copy import deepcopy

from urdf2ontology_V2.LLMInterface import LLMInterface
from urdf2ontology_V2.UrdfTree import URDFTree
from urdf2ontology_V2.tasks import VotingTask
from urdf2ontology_V2.AbstractedRobot import AbstractedRobot

class PipelineBase():
    def __init__(self,urdf_tree: URDFTree, keyword: str, ontology_handler, paths):
        self.urdf_tree = urdf_tree
        self.keyword = keyword
        self.ontology_handler = ontology_handler
        self.llm_module = LLMInterface("gpt-oss:20b", 0.7) #"gpt-oss:20b", "qwen3:14b" (reasoning), "llama3.1:8b-instruct-q8_0" mistral-nemo:12b (non-reasoning)
        self.paths = paths
        self.abstracted_robot = AbstractedRobot(urdf_tree)

    def run_task(self, task: VotingTask.VotingTask, inputs: list, batch_size: int = 10000, verbose: bool = False):
        if isinstance(inputs, dict):
            candidates = list(deepcopy(inputs).items())
        else:
            candidates = deepcopy(inputs)

        task_name = task.__class__.__name__
        keyword = task.keyword

        task.init_votes()

        for i in range(0, task.nb_runs):
            print(f"\033[34m=========== run n° {i+1}/{task.nb_runs} for task {task_name} ===========\033[0m")
            
            if(len(candidates) == 0):
                print(f"[INFO] No more candidates to process for task {task_name}. Ending early.")
                break

            nb_batches = (len(candidates) + batch_size - 1) // batch_size
            nb_elements_per_batch = (len(candidates) + nb_batches - 1) // nb_batches
            batches = [candidates[i:i + nb_elements_per_batch] for i in range(0, len(candidates), nb_elements_per_batch)]

            for batch_index, batch in enumerate(batches):
                print(f"\033[32m--- Processing Batch {batch_index + 1}/{nb_batches} (Batch Size: {len(batch)}) ---\033[0m")
                user_input = task.user_prompt(batch)

                for attempt in range(1, 4):
                    json_answer = self.llm_module.call(task.system_prompt(), user_input, f"{self.keyword}_{task_name}_run_{i}_batch_{batch_index}", True)

                    if json_answer is not None:
                        task.add_votes(json_answer)
                        break
                    print(f"[WARNING] Invalid JSON; attempt {attempt}/3")
                else:
                    raise ValueError(f"Invalid JSON for run {i + 1}, batch {batch_index + 1}")

            task.update_votes(candidates)
            task.update_candidates(candidates)

            print(f"Candidates remaining after run {i+1}: {len(candidates)}")
            if verbose:
                print(f"Current votes: {task.vote_counter}")

        return task.get_results()