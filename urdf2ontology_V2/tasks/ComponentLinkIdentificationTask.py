from typing import List, Any
import json
import random
from collections import Counter

from urdf2ontology_V2.UrdfTree import URDFLink
from urdf2ontology_V2.tasks.VotingTask import VotingTask

class ComponentLinkIdentificationTask(VotingTask):

    def __init__(self, nb_runs: int, keyword: str):
        super().__init__(nb_runs, keyword)
        
        self.vote_counter = Counter()
        self.run_votes = set()
        self.completed_runs = 0
        
        self.json_format = f"""
{{
    "{keyword}s":
    {{
        "a_link_name": {{"confidence": real, "justification": "string"}},
        "another_link_name": {{"confidence": real, "justification": "string"}}
    }}
}}
"""
        
        self.category_definitions = {
            "sensor": (
                "Devices, transducers, or sub-assemblies dedicated to perceiving physical parameters or environmental interaction forces."
            ),
            "end_effector": (
                "Manipulation hardware linked to physical interaction with objects or the workspace, that is not used for locomotion."
            ),
            "locomotion": (
                "Structural or active kinematic components directly involved in moving the robot through its environment."
            ),
            "body_part": (
                "Structural links or articulated limb segments that provide physical support linkage, or enclosure for the robot's physical interaction with the environment."
            )
        }

        current_definition = self.category_definitions.get(keyword)

        self.system_prompt_str = f"""
You are an expert in robot kinematics and URDF-to-Ontology abstraction.
Task: You will be provided with a list of leaf links coming from an URDF model. Identify all URDF leaf links that represent or belong to a {self.keyword} instance, as functional origins, internal assemblies or interaction frames. You should not select any link that corresponds to visual, collision or dummy frames.

Definition:
{current_definition}

Input Format: 
List of URDF leaf links: ["leaf_1", "leaf_2", ...]

Output Format:
Respond strictly in JSON following this structure: {self.json_format}
For each justification attribute, provide a single, self-sufficient, clear sentence explaining the reason for your choice.
Do not include any extra text or markdown formatting.
"""
                
    def system_prompt(self) -> str:
        return self.system_prompt_str
        
    def user_prompt(self, links: list) -> str:
      
        self.batch_link_names = [
            link.name if isinstance(link, URDFLink) else link for link in links
        ]
        links = json.dumps(self.batch_link_names)
        
        message = f"""
Below are the URDF leaf links of the robot.

Input data: 
{links}"""

        return message

    def init_votes(self):
        """
        Reset the votes and completed run count.
        """
        self.vote_counter = Counter()
        self.run_votes = set()
        self.completed_runs = 0

    def add_votes(self, votes: Any):
        """
        Collect valid votes for the current batch.
        """
        key = f"{self.keyword}s"
        if not isinstance(votes, dict) or not isinstance(votes.get(key), dict):
            raise ValueError(f"Invalid model response: expected a dictionary under '{key}'")
        for link_name in votes[key]:
            if link_name in self.batch_link_names:
                self.run_votes.add(link_name)
            else:
                print(f"[WARNING] Model selected link outside current batch: '{link_name}'")

    def update_votes(self, candidates: List[Any]):
        """
        Count each selected candidate once after all batches have been processed.
        """
        candidate_names = {
            candidate.name if isinstance(candidate, URDFLink) else candidate
            for candidate in candidates
        }
        self.vote_counter.update(self.run_votes & candidate_names)
        self.run_votes.clear()
        self.completed_runs += 1

    def update_candidates(self, candidates: List[Any]):
        """
        Remove candidates that have reached or cannot reach consensus.
        """
        majority_threshold = (self.nb_runs // 2) + 1
        remaining_runs = self.nb_runs - self.completed_runs
        remaining_candidates = []
        for candidate in candidates:
            name = candidate.name if isinstance(candidate, URDFLink) else candidate
            count = self.vote_counter[name]
            if count < majority_threshold and count + remaining_runs >= majority_threshold:
                remaining_candidates.append(candidate)
        candidates[:] = remaining_candidates
        random.shuffle(candidates)  # Shuffle to avoid bias in processing order

    def get_results(self) -> List[str]:
        """
        Get the results of the voting task (links that reached consensus).
        """
        majority_threshold = (self.nb_runs // 2) + 1
        
        final_validated_links = []
        for link, vote_count in self.vote_counter.items():
            if vote_count >= majority_threshold:
                final_validated_links.append(link)
        
        print(f"Validated {len(final_validated_links)} {self.keyword}s via consensus (Threshold: >= {majority_threshold}/{self.nb_runs} votes).")
        return final_validated_links
    
    def create_batches(self, candidates: List[Any], batch_size: int) -> List[List[Any]]:
        return self._balanced_batches(candidates, batch_size)