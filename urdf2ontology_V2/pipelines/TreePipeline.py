from urdf2ontology_V2.UrdfTree import URDFTree
from ontopy import OntologyManipulator
from typing import Optional

from urdf2ontology_V2.pipelines.PipelineBase import PipelineBase
from urdf2ontology_V2.tasks.ComponentLinkIdentificationTask import ComponentLinkIdentificationTask
from urdf2ontology_V2.tasks.MountingPointDetectionTask import MountingPointDetectionTask
from urdf2ontology_V2.tasks.ComponentLinkClassificationTask import ComponentLinkClassificationTask
from urdf2ontology_V2.tasks.ComponentLinkGroupingTask import ComponentLinkGroupingTask

class TreePipeline(PipelineBase):
    CHECKPOINT_STAGES = ("identification", "attachment_root", "classification", "grouping")

    def __init__(self, urdf_tree: URDFTree, ontology_handler: OntologyManipulator, keyword: str, paths=None):
        super().__init__(urdf_tree, keyword, ontology_handler, paths)

    def _run_stage(self, stage, inputs, execute, load):
        return self.run_or_load_task_result(
            stage, inputs, execute, load,
            validate=lambda result: self._validate_stage_result(stage, inputs, result),
        )

    @staticmethod
    def _validate_stage_result(stage, inputs, result):
        valid = False
        if stage == "identification":
            valid = (
                isinstance(result, list)
                and all(isinstance(leaf, str) for leaf in result)
                and len(set(result)) == len(result)
                and set(result).issubset(inputs)
            )
        elif stage == "attachment_root":
            valid = (
                isinstance(result, dict)
                and all(
                    leaf in inputs and isinstance(root, str) and root in inputs[leaf]
                    for leaf, root in result.items()
                )
            )
        elif stage == "classification":
            valid = (
                isinstance(result, dict)
                and set(result) == set(inputs)
                and all(isinstance(value, str) and value for value in result.values())
            )
        elif stage == "grouping":
            if isinstance(result, list) and all(
                isinstance(group, list) and group
                and all(isinstance(leaf, str) for leaf in group)
                for group in result
            ):
                leaves = [leaf for group in result for leaf in group]
                valid = len(leaves) == len(set(leaves)) and set(leaves) == set(inputs)
        if not valid:
            raise ValueError(f"Invalid {stage} result for current inputs")

    def run(self, verbose: bool = True, load_until: Optional[str] = None):
        if load_until is not None and load_until not in self.CHECKPOINT_STAGES:
            raise ValueError(f"Invalid load_until: {load_until!r}; expected one of {self.CHECKPOINT_STAGES}")
        if self.paths is not None or load_until is not None:
            self._checkpoint_path("identification")
        load_count = self.CHECKPOINT_STAGES.index(load_until) + 1 if load_until is not None else 0
        loaded_stages = set(self.CHECKPOINT_STAGES[:load_count])

        if verbose:
            print(f"\033[34mRunning TreePipeline\033[0m")

        leaf_links = self.urdf_tree.get_leaf_links()
        if len(leaf_links) == 0:
            print(f"\033[31mWarning: No leaf links found in the URDF tree for robot '{self.urdf_tree.robot_name}'\033[0m")
            return

        self._run_identification_task(leaf_links, load="identification" in loaded_stages)
        if(len(self.abstracted_robot.components) == 0):
            print(f"\033[31mWarning: No {self.keyword} identified for robot '{self.urdf_tree.robot_name}'\033[0m")
            return

        self._run_attachement_root_task(load="attachment_root" in loaded_stages)
        self._run_link_classification_task(load="classification" in loaded_stages)
        self._run_link_grouping_task(load="grouping" in loaded_stages)

    def _run_identification_task(self, links, load=False):
        print(f"<==== 1. IDENTIFICATION TASK ====>")

        identification_task = ComponentLinkIdentificationTask(nb_runs=5, keyword=self.keyword)
        run_results = self._run_stage(
            "identification", [link.name for link in links],
            lambda: self.run_task(identification_task, links, batch_size=20, verbose=True),
            load,
        )
        #run_results = ['eye_left_link', 'base_front_laser_link', 'base_imu_link', 'eye_right_link', 'base_rear_laser_link', 'head_front_camera_color_eye_frame', 'virtual_base_laser_link', 'base_antenna_left_link', 'base_antenna_right_link']

        print(f"\033[34mResults for {self.keyword} identification task:\033[0m")
        print(run_results)

        self.abstracted_robot.components.clear()
        self.abstracted_robot.add_components(run_results)

    def _run_attachement_root_task(self, load=False):
        print(f"<==== 2. ATTACHMENT ROOT DETECTION TASK ====>")
        mounting_point_task = MountingPointDetectionTask(nb_runs=5, keyword=self.keyword)

        chains = self.abstracted_robot.get_kinematic_chains()

        run_results = self._run_stage(
            "attachment_root", chains,
            lambda: self.run_task(mounting_point_task, chains, batch_size=5, verbose=True),
            load,
        )
        #run_results = {'base_imu_link': 'base_link', 'head_front_camera_color_eye_frame': 'head_2_link', 'base_antenna_right_link': 'base_link', 'base_antenna_left_link': 'base_link', 'base_rear_laser_link': 'base_link', 'eye_left_link': 'sellion_link', 'virtual_base_laser_link': 'base_link', 'eye_right_link': 'sellion_link', 'base_front_laser_link': 'base_link'}

        print(f"\033[34mResults for {self.keyword} mounting point detection task:\033[0m")
        print(run_results)

        self.abstracted_robot.add_attachment_points(run_results)

    def _run_link_classification_task(self, load=False):
        print(f"<==== 3. LINK CLASSIFICATION TASK ====>")
        classification_task = ComponentLinkClassificationTask(nb_runs=3, keyword=self.keyword)

        chains = self.abstracted_robot.get_kinematic_chains()

        run_results = self._run_stage(
            "classification", chains,
            lambda: self.run_classification_task(classification_task, chains, batch_size=5, verbose=True),
            load,
        )
        #run_results = {'eye_left_link': 'VisualSensor', 'base_front_laser_link': 'RangingSensor', 'base_imu_link': 'IMU', 'eye_right_link': 'VisualSensor', 'base_rear_laser_link': 'RangingSensor', 'head_front_camera_color_eye_frame': 'MonocularCamera', 'virtual_base_laser_link': 'RangingSensor', 'base_antenna_left_link': 'Sensor', 'base_antenna_right_link': 'Sensor'}

        print(f"\033[34mResults for {self.keyword} link classification task:\033[0m")
        print(run_results)

        self.abstracted_robot.add_components_types(run_results)

    def _run_link_grouping_task(self, load=False):
        print(f"<==== 4. LINK GROUPING TASK ====>")
        grouping_task = ComponentLinkGroupingTask(nb_runs=5, keyword=self.keyword)

        components = self.abstracted_robot.get_components()

        checkpoint_inputs = {
            leaf: {
                "type": component.type,
                "attachment_point": component.attachment_point,
                "kinematic_chain": component.kinematic_chain,
            }
            for leaf, component in components.items()
        }
        run_results = self._run_stage(
            "grouping", checkpoint_inputs,
            lambda: self.run_task(grouping_task, components, batch_size=20, verbose=True),
            load,
        )

        print(f"\033[34mResults for {self.keyword} link grouping task:\033[0m")
        print(run_results)
