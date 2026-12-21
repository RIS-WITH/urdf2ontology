from urdf2ontology_V2.tasks.VotingTask import VotingTask

from typing import Dict, Any, List
from collections import Counter
import json

class MountingPointDetectionTask(VotingTask):

    def __init__(self, nb_runs: int, keyword: str):
        super().__init__(nb_runs, keyword)

        self.initial_chains: Dict[str, List[str]] = {}
        self.batch_chains: Dict[str, List[str]] = {}
        self.vote_counter: Dict[str, Counter[str]] = {}
        self.run_votes: Dict[str, str] = {}
        self.completed_runs = 0

        self.json_format = """
{
    "mounting_links": {
    "a_leaf_link": {
        "attachment_root": "string",
        "justification": "string"
    },
    "another_leaf_link": {
        "attachment_root": "string",
        "justification": "string"
        }
    }
}
"""

        self.category_instructions = {
            "body_part": (
                    "1. External Parent Exclusion: Select the link directly superior to the limb's root joint that is strictly OUTSIDE the limb assembly.\n"
                    "2. Inclusion of Base Links: Ensure structural housings belong INSIDE the limb's sub-chain; do not select them as the root."
                ),
                "sensor": (
                    "1. External Host Rule: Select the non-sensor structural link that the sensor package attaches to.\n"
                    "2. Include Mounting Hardware: The physical sensor bracket, housing, or adapter plate must remain INSIDE the sensor component sub-tree; the attachment root must be the parent link connected to the robot body above that bracket."
                ),
                "end_effector": (
                    "1. Flange Boundary Rule: Select the terminal link of the manipulator arm as the external attachment root.\n"
                    "2. Adapter Inclusion: Any tool adapter, base plate, or gripper housing must be grouped INSIDE the end-effector component."
                ),
                "locomotion": (
                    "1. Chassis Isolation Rule: Select the central body or chassis link superior to the propulsion/locomotion assembly as the attachment root.\n"
                    "2. Suspension & Mount Inclusion: All suspension arms, steering knuckles, and motor mount housings must be grouped INSIDE the locomotion component sub-tree, NOT chosen as the root."
                    "2. Propulsion & Articulation Inclusion: All intermediate structural mounts and functional sub-components must be grouped INSIDE the locomotion component sub-tree, NOT chosen as the attachment root."
                )
        }

        current_instruction = self.category_instructions.get(keyword)

        self.system_prompt_str = f"""You are an expert in robot kinematics and URDF-to-Ontology abstraction.
 
Task: Identify the single "Attachment Root" link for the {self.keyword} components provided in the input data.

Input Data Layout:
Each item in the input data represents a targeted component accompanied by its full kinematic chain sequence, ordered sequentially from the robot's primary root link (index 0) down to the functional leaf link (last index).

Definition:
The Attachment Root is the host link on the main structural morphology of the robot to which the entire {self.keyword} component assembly attaches. 

Strict Rules for Selection:
1. It MUST be a link belonging to the main body/structure of the robot that remains after removing the {self.keyword}.
2. It CANNOT be any link internal to the {self.keyword} assembly itself (including its own mounting plate, housing, or leaf links).
3. Think of it as the "parent node" in the URDF tree where you would unbolt or detach the entire {self.keyword} module from the robot.

Strict Boundary Elimination Rules:
{current_instruction}
3. The "Unscrew" Test: If you physically unbolted or detached this entire functional {self.keyword} assembly (including its brackets and housings) from the robot, which structural link remains intact on the main body? That link is your Attachment Root.
4. The Assembly Housing Exclusion: The Attachment Root MUST NOT be an internal sub-frame that is functionally part of the component assembly itself, or the last link before the core robot structure still belonging to that {self.keyword} component. 
5. Traversal Direction & Chassis Edge-Case: Do not fall into lexical naming traps. Trace leftward (towards index 0) until you exit the component's internal tree.
6. Primary Root Fallback: If the component is mounted directly to the robot's primary root (index 0), then index 0 itself is the Attachment Root.

Kinematic Chains Input Format:
Each kinematic chain is an ordered list of contiguous elements in a textual form such as: 
"[parent_link, parent_child_joint_name:fixed, child_link, ..., leaf_link]".

Output Format:
Respond strictly in JSON following this structure: {self.json_format}
For each justification attribute, provide a single, self-sufficient, clear sentence explaining the reason for your choice.
Do not include any extra text or markdown formatting.
"""
                            
    def system_prompt(self) -> str:
        return self.system_prompt_str

    def user_prompt(self, chains: List) -> str:
        self.batch_chains = {}
        for candidate in chains:
            chain_id, chain = self._split_candidate(candidate)
            if chain_id is not None:
                self.batch_chains[chain_id] = chain

        self.initial_chains.update(self.batch_chains)
        chains_str = "".join(
            f"{chain_id}: {json.dumps(chain)}\n"
            for chain_id, chain in self.batch_chains.items()
        )
    
        new_message = f"""
Below are the identified {self.keyword} target links and their full kinematic chains from the robot root link to each leaf link.

Input data: 
{chains_str}
"""
        return new_message

    @staticmethod
    def _split_candidate(candidate: Any):
        if isinstance(candidate, tuple) and len(candidate) == 2:
            chain_id, chain = candidate
            if isinstance(chain_id, str) and isinstance(chain, list):
                return chain_id, chain

        if isinstance(candidate, dict):
            for chain_id_key in ("chain_id", "leaf_link", "component_id"):
                chain_id = candidate.get(chain_id_key)
                chain = candidate.get("chain") or candidate.get("kinematic_chain")
                if isinstance(chain_id, str) and isinstance(chain, list):
                    return chain_id, chain

        if isinstance(candidate, list) and candidate:
            chain_id = candidate[-1]
            if isinstance(chain_id, str):
                return chain_id, candidate

        return None, None

    def init_votes(self):
        """
        Reset the votes and completed run count.
        """
        self.initial_chains = {}
        self.batch_chains = {}
        self.vote_counter = {}
        self.run_votes = {}
        self.completed_runs = 0

    def add_votes(self, votes: Any):
        """
        Collect valid attachment-root votes for the current batch.
        """
        if not isinstance(votes, dict) or not isinstance(votes.get("mounting_links"), dict):
            raise ValueError("Invalid model response: expected a dictionary under 'mounting_links'")

        for chain_id, entry in votes["mounting_links"].items():
            if not isinstance(entry, dict):
                continue

            root_link = entry.get("attachment_root")
            chain = self.batch_chains.get(chain_id)
            if chain is None:
                print(f"[UNKNOWN TARGET] Model provided out-of-bounds component identity: '{chain_id}'")
            elif (
                not isinstance(root_link, str)
                or ":" in root_link
                or root_link not in chain
            ):
                print(f"[ERROR DROPPED] '{root_link}' does not exist on kinematic trace for '{chain_id}'")
            else:
                self.run_votes[chain_id] = root_link

    def update_votes(self, candites: List[Any]):
        """Finalize votes after all batches in a run have been processed."""
        candidate_ids = {
            self._split_candidate(candidate)[0]
            for candidate in candites
        }
        candidate_ids.discard(None)

        for chain_id in candidate_ids:
            root_link = self.run_votes.get(chain_id)
            if root_link is not None:
                self.vote_counter.setdefault(chain_id, Counter()).update([root_link])

        self.run_votes = {}
        self.completed_runs += 1

    def update_candidates(self, candidates: List[Any]):
        """
        Remove candidates that have reached or cannot reach consensus.
        """
        majority_threshold = (self.nb_runs // 2) + 1
        remaining_runs = self.nb_runs - self.completed_runs
        remaining_candidates = []

        for candidate in candidates:
            chain_id, _ = self._split_candidate(candidate)
            counter = self.vote_counter.get(chain_id, Counter())
            winner_count = counter.most_common(1)[0][1] if counter else 0

            if winner_count < majority_threshold and winner_count + remaining_runs >= majority_threshold:
                remaining_candidates.append(candidate)

        candidates[:] = remaining_candidates

    def get_results(self) -> Any:
        """
        Get attachment roots that reached majority consensus.
        """
        majority_threshold = (self.nb_runs // 2) + 1
        final_consensus: Dict[str, str] = {}

        for chain_id, counter in self.vote_counter.items():
            if not counter:
                continue
            winner, count = counter.most_common(1)[0]
            if count >= majority_threshold:
                final_consensus[chain_id] = winner
            else:
                print(
                    f"[CONSENSUS WARNING] Weak agreement for component '{chain_id}'. "
                    f"Plurality winner: '{winner}' ({count}/{self.completed_runs} votes)"
                )

        print(f"Validated {len(final_consensus)} finalized {self.keyword} chain roots.")
        return final_consensus
    
    # def interpret(self, output: dict) -> List[Tuple[str, str]]:
    #     results: List[Tuple[str, str]] = []

    #     if not isinstance(output, dict):
    #         return results

    #     mounting_links = output.get("mounting_links", {})
    #     if not isinstance(mounting_links, dict):
    #         print(f"[PARSE ERROR] 'mounting_links' missing or malformed for task: {self.keyword}")
    #         return results
        
    #     for chain_id, entry in mounting_links.items():
    #         if not isinstance(entry, dict):
    #             continue
                
    #         root_link = entry.get("attachment_root")
    #         justification = entry.get("justification")
            
    #         if not chain_id or not root_link:
    #             continue

    #         if chain_id in self.initial_chains:
    #             if root_link in self.initial_chains[chain_id]:
    #                 results.append((chain_id, root_link))
    #             else:
    #                 print(f"[ERROR DROPPED] '{root_link}' does not exist on kinematic trace for '{chain_id}'")
    #         else:
    #             print(f"[UNKNOWN TARGET] Model provided out-of-bounds component identity: '{chain_id}'")
                    
    #     print(f"Interpreted {len(results)} valid {self.keyword} mounting links.")
    #     return results
    
    # def aggregate(self, votes: List[List[Tuple[str, str]]]) -> Dict[str, str]:
    #     per_chain_votes: Dict[str, List[str]] = defaultdict(list)
    #     final_consensus: Dict[str, str] = {}

    #     for model_run in votes:
    #         for chain_id, root_link in model_run:
    #             per_chain_votes[chain_id].append(root_link)

    #     # Categorical Selection (Which node is the anchor?)
    #     majority_threshold = (len(votes) // 2) + 1 if len(votes) > 1 else 1

    #     for chain_id, vote_list in per_chain_votes.items():
    #         most_common_data = Counter(vote_list).most_common(1)
    #         if not most_common_data:
    #             continue
                
    #         winner, count = most_common_data[0]
    #         final_consensus[chain_id] = winner
            
    #         if count < majority_threshold:
    #             print(f"[CONSENSUS WARNING] Weak agreement for component '{chain_id}'. Plurality winner: '{winner}' ({count}/{len(votes)} votes)")

    #     print(f"Validated {len(final_consensus)} finalized {self.keyword} chain roots.")
    #     return final_consensus