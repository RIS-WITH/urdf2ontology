from urdf2ontology_V2.UrdfTree import URDFTree

from typing import List
from dataclasses import field

class RobotComponent:
    def __init__(self, id: str):
        self.id = id # corresponds to the leaf link name in the URDF tree
        self.kinematic_chain: List[str] = field(default_factory=list)
        self.type = ""
        self.attachment_point = ""

class AbstractedRobot:
    def __init__(self, urdf_tree: URDFTree):
        self.urdf_tree = urdf_tree
        self.components = {}

    def add_components(self, components_str):
        for component_id in components_str:
            self.components[component_id] = RobotComponent(id=component_id)
            self.components[component_id].kinematic_chain = self.urdf_tree.get_chain_from_leaf(component_id)

    def get_components(self):
        return self.components

    def add_attachment_points(self, attachment_points_dict):
        for component_id, attachment_point in attachment_points_dict.items():
            if component_id in self.components:
                # trim the comopnent's kinematic chain from the attachment point to the leaf link
                if attachment_point in self.components[component_id].kinematic_chain:
                    index = self.components[component_id].kinematic_chain.index(attachment_point)
                    index += 2  # +2 to exclude the attachment point and the related joint in the chain
                    self.components[component_id].kinematic_chain = self.components[component_id].kinematic_chain[index:]
                    self.components[component_id].attachment_point = attachment_point
                else:
                    print(f"[WARNING] Attachment point {attachment_point} not found in component {component_id}'s kinematic chain.")
            else:
                print(f"[WARNING] Component {component_id} not found in abstracted robot. Cannot add attachment point.")

    def add_components_types(self, components_types_dict):
        for component_id, component_type in components_types_dict.items():
            if component_id in self.components:
                self.components[component_id].type = component_type
            else:
                print(f"[WARNING] Component {component_id} not found in abstracted robot. Cannot add type.")

    def get_kinematic_chains(self, component_ids: List[str] = None) -> dict:
        if component_ids is None:
            component_ids = self.components.keys()

        return {
            component_id: self.components[component_id].kinematic_chain
            for component_id in component_ids
            if component_id in self.components
        }