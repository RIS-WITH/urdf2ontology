from urdf2ontology_V2.tasks.VotingTask import VotingTask
from urdf2ontology_V2.AbstractedRobot import RobotComponent

from collections import defaultdict, Counter
from typing import List, Dict, Any, Set, Tuple
import json
        

class ComponentLinkGroupingTask(VotingTask):
    def __init__(self, nb_runs : int, keyword : str):
        super().__init__(nb_runs, keyword)
        if nb_runs < 1:
            raise ValueError("Grouping requires at least one voting run")
        self.init_votes()

        self.json_format = """
{
    "groups": {
        "group_0": {
            "links": ["leaf_link_a", "leaf_link_b"],
            "justification": "Clear single-sentence justification explaining why these links form a physical/functional group."
            }
    }
}"""

        task_domain = "distinct functional groups" if self.keyword in ["body_part", "locomotion"] else "distinct physical device assemblies"

        self.system_prompt_str = f"""You are an expert in robot kinematics and URDF-to-Ontology abstraction.

Task: Cluster the provided target leaf {self.keyword} links into {task_domain} based on their kinematic subchains, attachment roots, and semantic device identities. As each clustered group will be used to create a typed individual representing a single {self.keyword} unit, keep distinct physical devices separate, UNLESS they form a unified, coordinated functional system.

Grouping Logic:
1. Shared Device Assembly (Merge): 
    - Merge elements if they form parts, sub-components, or reference frames of the same distinct device assembly.
2. Special Rule for Locomotion Systems: If keyword is 'locomotion', do NOT separate individual parts into isolated groups if they collectively form a single mobility modality.
3. Functional & Semantic Separation: Separate, distinct physical hardware devices MUST remain in separate groups, even if attached to the same structural parent.
4. Conservatism Constraint: Do NOT merge two completely separate physical devices together. However, sub-frames, optical frames, and reference links belonging to the same physical unit MUST be merged with that unit.
5. Absolute Requirement: Every single target element provided in the input must be assigned to exactly one group inside your response.

Input Data Format:
A JSON object keyed by target leaf link names. Each value contains the component
type, attachment_point (empty if unknown), and kinematic_chain. Only the keys
are target leaf links; chain links are context and must not appear in groups
unless they are also target keys. Components with different attachment points
may belong to the same group.

Output Format:
Respond strictly in JSON following this structure: {self.json_format}
For each justification attribute, provide a single, self-sufficient, clear sentence explaining the reason for your choice.
Do not include any extra text or markdown formatting.
"""

    def system_prompt(self) -> str:
        return self.system_prompt_str
    
    def user_prompt(self, components: list) -> str:
        input_data = {}
        for leaf, component in components:
            if not isinstance(leaf, str) or not leaf or not isinstance(component, RobotComponent):
                raise ValueError("Each component must have a leaf-link ID and RobotComponent")
            if leaf != component.id or leaf in input_data:
                raise ValueError(f"Invalid or duplicate component leaf link: '{leaf}'")
            if not isinstance(component.attachment_point, str):
                raise ValueError(f"Invalid attachment point for '{leaf}'")
            if not isinstance(component.kinematic_chain, list):
                raise ValueError(f"Invalid kinematic chain for '{leaf}'")
            input_data[leaf] = {
                "type": component.type,
                "attachment_point": component.attachment_point,
                "kinematic_chain": component.kinematic_chain,
            }
        self.batch_links = set(input_data)
        self.all_links.update(self.batch_links)
         
        return f"""
Below are the identified target {self.keyword} elements requiring grouping evaluation:

Input data: {json.dumps(input_data, indent=2)}"""

    def init_votes(self):
        """
        Reset grouping votes and finalized groups.
        """
        self.vote_counter: Counter = Counter()
        self.run_votes: Set[Tuple[str, ...]] = set()
        self.batch_links: Set[str] = set()
        self.all_links: Set[str] = set()
        self.finalized_groups: List[Tuple[str, ...]] = []
        self.finalized_links: Set[str] = set()
        self.completed_runs = 0

    def add_votes(self, votes: Any):
        """
        Collect unambiguous groups from the current batch.
        """
        if not isinstance(votes, dict) or not isinstance(votes.get("groups"), dict):
            print(f"\033[31m[WARNING] Invalid grouping response: 'groups' must be a dictionary; ignoring batch votes.\033[0m")
            return

        occurrences: Counter = Counter()
        groups: List[Tuple[str, ...]] = []
        for group_id, group in votes["groups"].items():
            if not isinstance(group, dict) or not isinstance(group.get("links"), list):
                print(f"\033[31m[WARNING] Group '{group_id}' has no valid links list; ignoring it.\033[0m")
                continue
            links = group["links"]
            known_links = {
                link for link in links if isinstance(link, str) and link in self.batch_links
            }
            occurrences.update(known_links)
            if not links or any(not isinstance(link, str) for link in links):
                print(f"\033[31m[WARNING] Group '{group_id}' has invalid links; ignoring it.\033[0m")
                continue
            if len(set(links)) != len(links):
                print(f"\033[31m[WARNING] Group '{group_id}' repeats a leaf link; ignoring it.\033[0m")
                continue
            if not set(links).issubset(self.batch_links):
                print(f"\033[31m[WARNING] Group '{group_id}' contains links outside the current batch; ignoring it.\033[0m")
                continue
            groups.append(tuple(sorted(links)))

        duplicates = {leaf for leaf, count in occurrences.items() if count > 1}
        if duplicates:
            print(f"\033[31m[WARNING] Leaf links appear in multiple groups: {sorted(duplicates)}; ignoring conflicting groups.\033[0m")
        accepted = [group for group in groups if not duplicates.intersection(group)]
        voted = {leaf for group in accepted for leaf in group}
        if self.batch_links - voted:
            print(f"\033[31m[WARNING] No valid grouping vote for leaf links: {sorted(self.batch_links - voted)}\033[0m")
        self.run_votes.update(accepted)

    def update_votes(self, candidates: List[Any]):
        """Finalize votes after all batches in a run have been processed."""
        self.all_links.update(leaf for leaf, _ in candidates)
        self.vote_counter.update(self.run_votes)
        self.run_votes.clear()
        self.completed_runs += 1

    def update_candidates(self, candidates: List[Any]):
        """
        Finalize multi-link groups that reached a strict majority.
        """
        threshold = self.nb_runs // 2 + 1
        for group, count in self.vote_counter.items():
            if len(group) > 1 and count >= threshold and not self.finalized_links.intersection(group):
                self.finalized_groups.append(group)
                self.finalized_links.update(group)
        candidates[:] = [
            candidate for candidate in candidates if candidate[0] not in self.finalized_links
        ]

    def get_results(self) -> List[List[str]]:
        """
        Select nonoverlapping groups by vote count, preferring smaller ties.
        """
        groups = list(self.finalized_groups)
        claimed = set(self.finalized_links)
        ranked = sorted(
            self.vote_counter.items(),
            key=lambda item: (-item[1], len(item[0]), item[0]),
        )
        for group, _ in ranked:
            if not claimed.intersection(group):
                groups.append(group)
                claimed.update(group)
        for leaf in sorted(self.all_links - claimed):
            print(f"\033[31m[WARNING] No nonoverlapping grouping vote for '{leaf}'; keeping it separate.\033[0m")
            groups.append((leaf,))
        return [list(group) for group in sorted(groups)]

    def create_batches(self, candidates: List[Any], batch_size: int) -> List[List[Any]]:
        """Keep known attachment cohorts intact and rotate them between runs."""
        if batch_size <= 0:
            raise ValueError("batch_size must be positive")
        cohorts: Dict[Tuple[str, str], List[Any]] = defaultdict(list)
        seen: Set[str] = set()
        for leaf, component in candidates:
            if not isinstance(leaf, str) or not leaf or not isinstance(component, RobotComponent):
                raise ValueError("Each component must have a leaf-link ID and RobotComponent")
            if leaf != component.id or leaf in seen:
                raise ValueError(f"Invalid or duplicate component leaf link: '{leaf}'")
            if not isinstance(component.attachment_point, str):
                raise ValueError(f"Invalid attachment point for '{leaf}'")
            seen.add(leaf)
            key = ("mount", component.attachment_point) if component.attachment_point else ("unknown", leaf)
            cohorts[key].append((leaf, component))

        ordered = list(cohorts.values())
        if not ordered:
            return []
        offset = self.completed_runs % len(ordered)
        ordered = ordered[offset:] + ordered[:offset]
        batches: List[List[Any]] = []
        current: List[Any] = []
        for cohort in ordered:
            if current and len(current) + len(cohort) > batch_size:
                batches.append(current)
                current = []
            current.extend(cohort)
        if current:
            batches.append(current)
        return batches
    