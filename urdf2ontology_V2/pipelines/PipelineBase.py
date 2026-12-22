from copy import deepcopy
import json
import os
from pathlib import Path
import tempfile
from typing import Any, Callable, Optional

from urdf2ontology_V2.LLMInterface import LLMInterface
from urdf2ontology_V2.UrdfTree import URDFTree
from urdf2ontology_V2.tasks import VotingTask
from urdf2ontology_V2.tasks.ClassificationTask import ClassificationTask
from urdf2ontology_V2.AbstractedRobot import AbstractedRobot

class PipelineBase():
    def __init__(self,urdf_tree: URDFTree, keyword: str, ontology_handler, paths):
        self.urdf_tree = urdf_tree
        self.keyword = keyword
        self.ontology_handler = ontology_handler
        self._llm_module = None
        self.paths = paths
        self.abstracted_robot = AbstractedRobot(urdf_tree)

    @property
    def llm_module(self):
        if self._llm_module is None:
            self._llm_module = LLMInterface("gpt-oss:20b", 0.7)
        return self._llm_module

    @llm_module.setter
    def llm_module(self, value):
        self._llm_module = value

    def run_or_load_task_result(
        self, stage: str, inputs: Any, execute: Callable[[], Any], load: bool,
        validate: Optional[Callable[[Any], None]] = None,
    ) -> Any:
        if load:
            result = self.load_task_result(stage, inputs)
        else:
            result = execute()
        if validate is not None:
            validate(result)
        if not load and self.paths is not None:
            self.save_task_result(stage, inputs, result)
        return result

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

            batches = task.create_batches(candidates, batch_size)
            if not batches or any(not batch for batch in batches):
                raise ValueError(f"{task_name} returned an empty batch plan")
            nb_batches = len(batches)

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
                    print(
                        f"[WARNING] Invalid JSON for run {i + 1}, batch {batch_index + 1} "
                        "after 3 attempts. Skipping this batch without votes."
                    )

            task.update_votes(candidates)
            task.update_candidates(candidates)

            print(f"Candidates remaining after run {i+1}: {len(candidates)}")
            if verbose and hasattr(task, "vote_counter"):
                print(f"Current votes: {task.vote_counter}")

        return task.get_results()

    def run_classification_task(self, task: ClassificationTask, inputs: dict, batch_size: int = 10000, verbose: bool = False):
        """
        Refine each target from its initial class through direct subclasses.

        Inputs map target IDs to task-specific data. Return a mapping
        from each ID to its most specific majority-supported ontology class.
        """
        if not isinstance(inputs, dict):
            raise TypeError("Classification inputs must map target IDs to task data")
        if task.nb_runs < 1:
            raise ValueError("Classification requires at least one voting run")
        if batch_size < 1:
            raise ValueError("batch_size must be positive")

        root = task.initial_concept
        states = {target: root for target in inputs}
        visited = {target: {root} for target in inputs}
        groups = {root: dict(inputs)} if inputs else {}
        if verbose:
            print(f"[INFO] Starting classification at '{root}' for {len(inputs)} target(s).")

        depth = 0
        while groups:
            if verbose:
                print(f"[INFO] Classification depth {depth}: {len(groups)} parent group(s).")
            next_groups = {}
            for parent, items in groups.items():
                children = sorted({
                    concept for concept in (self.ontology_handler.classes.getDown(parent, 1) or [])
                    if concept != parent
                })
                if verbose:
                    print(f"[INFO] Parent '{parent}': targets {list(items)}; subclasses {children}.")
                if not children:
                    if verbose:
                        print(f"[INFO] No subclasses for '{parent}'; targets remain at this class.")
                    continue
                task.refine_task(parent, [parent] + children)
                results = self.run_task(task, items, batch_size=batch_size, verbose=verbose)
                if set(results) != set(items):
                    raise ValueError(f"Classification results do not match targets under '{parent}'")
                for target, concept in results.items():
                    if concept == parent:
                        if verbose:
                            print(f"[INFO] Target '{target}' remains at '{parent}'.")
                        continue
                    if concept not in children:
                        raise ValueError(f"Invalid subclass '{concept}' for '{parent}'")
                    if concept in visited[target]:
                        raise ValueError(f"Ontology cycle detected at '{concept}' for '{target}'")
                    if verbose:
                        print(f"[INFO] Target '{target}': '{parent}' -> '{concept}'.")
                    states[target] = concept
                    visited[target].add(concept)
                    next_groups.setdefault(concept, {})[target] = items[target]
            groups = next_groups
            depth += 1

        if verbose:
            print(f"[INFO] Classification complete: {states}")
        return states

    def _checkpoint_path(self, stage: str) -> Path:
        if self.paths is None or "evaluation" not in self.paths:
            raise ValueError("Checkpoints require paths['evaluation']")
        for name in (self.urdf_tree.robot_name, self.keyword, stage):
            if (
                not isinstance(name, str) or not name or name in (".", "..")
                or "/" in name or "\\" in name
            ):
                raise ValueError(f"Invalid checkpoint identifier: {name!r}")
        return Path(self.paths["evaluation"]) / "checkpoints" / self.urdf_tree.robot_name / self.keyword / f"{stage}.json"

    def save_task_result(self, stage: str, inputs: Any, result: Any) -> None:
        """Atomically save a JSON-compatible stage result and its inputs."""
        path = self._checkpoint_path(stage)
        payload = {
            "version": 1,
            "robot": self.urdf_tree.robot_name,
            "keyword": self.keyword,
            "stage": stage,
            "inputs": inputs,
            "result": result,
        }
        content = json.dumps(payload, indent=2, allow_nan=False)
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=path.parent, delete=False
        ) as temp:
            temp_path = Path(temp.name)
            try:
                temp.write(content + "\n")
                temp.flush()
                os.replace(temp_path, path)
            finally:
                temp_path.unlink(missing_ok=True)
        print(f"[INFO] Saved {stage} checkpoint: {path}")

    def load_task_result(self, stage: str, inputs: Any) -> Any:
        """Load a stage result only if its identity and inputs still match."""
        path = self._checkpoint_path(stage)
        with path.open(encoding="utf-8") as file:
            payload = json.load(file)
        if not isinstance(payload, dict) or any(
            payload.get(key) != value
            for key, value in {
                "version": 1,
                "robot": self.urdf_tree.robot_name,
                "keyword": self.keyword,
                "stage": stage,
            }.items()
        ) or "result" not in payload or "inputs" not in payload:
            raise ValueError(f"Invalid checkpoint metadata: {path}")
        normalized_inputs = json.loads(json.dumps(inputs, allow_nan=False))
        if payload["inputs"] != normalized_inputs:
            raise ValueError(f"Checkpoint input mismatch for '{stage}': {path}")
        print(f"[INFO] Loaded {stage} checkpoint: {path}")
        return payload["result"]