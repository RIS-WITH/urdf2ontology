from urdf2ontology_V2.UrdfTree import URDFTree

from typing import List
from dataclasses import field

class RobotComponent:
    def __init__(self, id: str):
        self.id = id
        self.kinematic_chain: List[str] = field(default_factory=list)
        self.type = ""

class AbstractedRobot:
    def __init__(self, urdf_tree: URDFTree):
        self.urdf_tree = urdf_tree
        self.components = {}

    def add_components(self, components_str):
        for component_id in components_str:
            self.components[component_id] = RobotComponent(id=component_id)
            self.components[component_id].kinematic_chain = self.urdf_tree.get_chain_from_leaf(component_id)

    def get_kinematic_chains(self, component_ids: List[str] = None) -> dict:
        if component_ids is None:
            component_ids = self.components.keys()

        return {
            component_id: self.components[component_id].kinematic_chain
            for component_id in component_ids
            if component_id in self.components
        }