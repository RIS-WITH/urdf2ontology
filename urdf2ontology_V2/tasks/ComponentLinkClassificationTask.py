from typing import List, Dict, Any
from collections import Counter
import json

from urdf2ontology_V2.tasks.ClassificationTask import ClassificationTask

class ComponentLinkClassificationTask(ClassificationTask):

    def __init__(self, nb_runs: int, keyword: str):
        super().__init__(nb_runs, keyword)
        self.parent_context = self.initial_concept
        self.valid_types = [self.parent_context]
        self.init_votes()

        self.json_format = """
{
    "classifications": {
        "a_leaf_name": {
            "type": "TypeFromAllowedList", 
            "justification": "Clear single-sentence justification"
        }
    }
}"""

        self.system_prompt_str = f"""You are an expert in robot kinematics and URDF-to-Ontology abstraction.

Task: You will be provided with target {self.keyword} link chains containing link names and kinematic details.
Assign a functional sub-type to each {self.keyword} based ONLY on explicit, unambiguous evidence in the provided data.

Context: All target elements are confirmed instances/children of the parent category. 

Classification Rules:
1. Strict Grounding (No Over-Interpretation): Classify an entity into a specific sub-type ONLY if explicit naming or structural evidence strictly confirms it.
   - For Sensors: Generic names do NOT necessarily provide enough evidence to infer sub-types. Use the broader concept or the parent fallback unless explicit modalities are in the data.
   - For End-Effectors: Do not infer specific actuation types unless explicitly stated.
   - For Locomotion: Do not infer specific propulsion mechanics unless explicit keywords or joint types confirm it.
   - For Body Parts: Do not infer specialized skeletal roles unless explicitly named.
2. Evidence-Based Selection: Select the type that accurately reflects the kinematic chain's functional purpose as supported directly by link names, joint types, or attachment contexts.
3. Strict Fallback Rule: If the input data is ambiguous, generic, or lacks explicit subtype evidence, you MUST fall back to the parent category provided in the input. NEVER invent, assume, or extrapolate details not present in the input.
4. Constraint: Choose exactly ONE type from the allowed list.
5. Key Continuity: You MUST use the exact target ID key provided in the input JSON for each entry in 'classifications'.

Input Format:
Parent category: ParentCategoryName
Allowed types: [Type1, Type2, ...]
Dict of URDF leaf links related to their chain: {{"leaf_1": ["link1", "leaf_1"], "leaf_2": ["link2", "leaf_2"]}}

Output Format:
Respond strictly in JSON following this structure: {self.json_format}
For each justification attribute, provide a single, self-sufficient, clear sentence explaining the reason for your choice.
Do not include any extra text or markdown formatting."""

    @property
    def initial_concept(self) -> str:
        return self._camel_case_keyword(self.keyword)

    def refine_task(self, parent_type: str, allowed_types: List[str]):
        self.parent_context = parent_type
        self.valid_types = allowed_types

    def system_prompt(self) -> str:
        return self.system_prompt_str

    def user_prompt(self, chains) -> str:
        batch = dict(chains)
        self.batch_ids = set(batch)
        self.target_ids.update(batch)
        return f"""
Below are the identified target {self.parent_context} components with their associated kinematic subchain context.

Input data:
Parent category: {self.parent_context}
Allowed types: {self.valid_types}
Leafs and chains: {json.dumps(batch, indent=2)}"""
        
    def init_votes(self):
        """
        Reset votes and tracked targets for this classification level.
        """
        self.vote_counter: Dict[str, Counter] = {}
        self.run_votes: Dict[str, str] = {}
        self.target_ids = set()
        self.batch_ids = set()
        self.completed_runs = 0

    def add_votes(self, votes: Any):
        """
        Collect valid classifications for the current batch.
        """
        if not isinstance(votes, dict) or not isinstance(votes.get("classifications"), dict):
            raise ValueError("Invalid model response: expected a dictionary under 'classifications'")
        for target, entry in votes["classifications"].items():
            if target not in self.batch_ids:
                print(f"[UNKNOWN TARGET DROPPED] Model returned untracked ID: '{target}'")
                continue
            assigned_type = entry.get("type") if isinstance(entry, dict) else None
            if not isinstance(assigned_type, str) or assigned_type not in self.valid_types:
                print(f"[INVALID CATEGORY DROPPED] Target '{target}' assigned type: '{assigned_type}'")
                continue
            self.run_votes[target] = assigned_type

    def update_votes(self, candidates: List[Any]):
        """Finalize votes after all batches in a run have been processed."""
        candidate_ids = {target for target, _ in candidates}
        for target, assigned_type in self.run_votes.items():
            if target in candidate_ids:
                self.vote_counter.setdefault(target, Counter()).update([assigned_type])
        self.run_votes.clear()
        self.completed_runs += 1

    def update_candidates(self, candidates: List[Any]):
        """
        Remove targets whose majority is settled or no longer attainable.
        """
        threshold = self.nb_runs // 2 + 1
        remaining_runs = self.nb_runs - self.completed_runs
        remaining = []
        for candidate in candidates:
            target, _ = candidate
            counts = self.vote_counter.get(target, Counter())
            highest = max(counts.values(), default=0)
            if highest < threshold and highest + remaining_runs >= threshold:
                remaining.append(candidate)
        candidates[:] = remaining

    def get_results(self) -> Dict[str, str]:
        """
        Return majority classifications, falling back to the current parent.
        """
        threshold = self.nb_runs // 2 + 1
        results = {}
        for target in self.target_ids:
            counts = self.vote_counter.get(target, Counter())
            if counts:
                winner, count = counts.most_common(1)[0]
                if count >= threshold:
                    results[target] = winner
                    continue
            print(f"[CONSENSUS SPLIT] Target '{target}' has no majority; keeping '{self.parent_context}'")
            results[target] = self.parent_context
        return results

    def _camel_case_keyword(self, keyword) -> str:
        words = keyword.split("_")
        new_words = [word.capitalize() for word in words]
        return "".join(new_words)

    # def interpret(self, output: dict) -> List[Tuple[str, str]]:
    #     results: List[Tuple[str, str]] = []
        
    #     if not isinstance(output, dict):
    #         return results
            
    #     items_dict = output.get("classifications", {})
    #     if not isinstance(items_dict, dict):
    #         print("[PARSE ERROR] 'classifications' key missing or is not a valid JSON dictionary.")
    #         return results

    #     processed_canonical_keys = set()

    #     for raw_item_id, entry_dict in items_dict.items():
    #         if not isinstance(entry_dict, dict):
    #             continue
                
    #         assigned_type = entry_dict.get("type")
            
    #         if not raw_item_id or not assigned_type:
    #             continue

    #         canonical_id = self.key_aliases.get(raw_item_id)

    #         if canonical_id and canonical_id in self.initial_chains:
    #             if canonical_id in processed_canonical_keys:
    #                 continue  
                    
    #             if assigned_type in self.valid_types:
    #                 results.append((canonical_id, assigned_type))
    #                 processed_canonical_keys.add(canonical_id)
    #             else:
    #                 print(f"[INVALID CATEGORY DROPPED] Target '{raw_item_id}' (resolved as '{canonical_id}') assigned out-of-bounds type: '{assigned_type}'")
    #         else:
    #             print(f"[UNKNOWN TARGET DROPPED] Model returned classification for untracked ID: '{raw_item_id}'")
                
    #     print(f"Interpreted {len(results)} verified {self.keyword} classifications.")
    #     return results

    # def aggregate(self, votes: List[List[Tuple[str, str]]]) -> Dict[str, str]:
    #     per_link_votes = defaultdict(list)

    #     for model_run_votes in votes:
    #         for link, assigned_type in model_run_votes:
    #             per_link_votes[link].append(assigned_type)
                
    #     final_consensus: Dict[str, str] = {}
    #     majority_threshold = (len(votes) // 2) + 1 if len(votes) > 1 else 1

    #     # Ensure all items present in the input batch are aggregated (even if missing from responses)
    #     all_target_keys = set(self.current_batch_input_keys) | set(per_link_votes.keys())

    #     for link in all_target_keys:
    #         types = per_link_votes.get(link, [])
    #         most_common_data = Counter(types).most_common(1)
            
    #         if not most_common_data:
    #             final_consensus[link] = self.parent_context
    #             continue
                
    #         most_common, count = most_common_data[0]
            
    #         if count >= majority_threshold:
    #             final_consensus[link] = most_common
    #         else:
    #             fallback_type = self.parent_context
    #             print(f"[CONSENSUS SPLIT] Target '{link}' had unstable votes: {dict(Counter(types))}. Falling back to '{fallback_type}'")
    #             final_consensus[link] = fallback_type
        
    #     print(f"Validated {len(final_consensus)} finalized {self.keyword} classifications via voting.")
    #     return final_consensus