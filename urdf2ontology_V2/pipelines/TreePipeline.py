from urdf2ontology_V2.UrdfTree import URDFTree
from ontopy import OntologyManipulator

from urdf2ontology_V2.pipelines.PipelineBase import PipelineBase
from urdf2ontology_V2.tasks.ComponentLinkIdentificationTask import ComponentLinkIdentificationTask
from urdf2ontology_V2.tasks.MountingPointDetectionTask import MountingPointDetectionTask
from urdf2ontology_V2.tasks.ComponentLinkClassificationTask import ComponentLinkClassificationTask

class TreePipeline(PipelineBase):
    def __init__(self, urdf_tree: URDFTree, ontology_handler: OntologyManipulator, keyword: str):
        super().__init__(urdf_tree, keyword, ontology_handler, paths=None)  # Assuming paths are not needed for this pipeline

    def run(self, verbose: bool = True):
        if verbose:
            print(f"\033[34mRunning TreePipeline\033[0m")

        leaf_links = self.urdf_tree.get_leaf_links()
        if len(leaf_links) == 0:
            print(f"\033[31mWarning: No leaf links found in the URDF tree for robot '{self.urdf_tree.robot_name}'\033[0m")
            return

        # TODO intermediat loading option

        self._run_identification_task(leaf_links)
        if(len(self.abstracted_robot.components) == 0):
            print(f"\033[31mWarning: No {self.keyword} identified for robot '{self.urdf_tree.robot_name}'\033[0m")
            return

        self._run_attachement_root_task()
        self._run_link_classification_task()
        self._run_link_grouping_task()

    def _run_identification_task(self, links):
        print(f"<==== 1. IDENTIFICATION TASK ====>")

        identification_task = ComponentLinkIdentificationTask(nb_runs=5, keyword=self.keyword)
        run_results = self.run_task(identification_task, links, batch_size=20, verbose=True)
        #run_results = ['eye_left_link', 'base_front_laser_link', 'base_imu_link', 'eye_right_link', 'base_rear_laser_link', 'head_front_camera_color_eye_frame', 'virtual_base_laser_link', 'base_antenna_left_link', 'base_antenna_right_link']

        print(f"\033[34mResults for {self.keyword} identification task:\033[0m")
        print(run_results)

        self.abstracted_robot.add_components(run_results)

    def _run_attachement_root_task(self):
        print(f"<==== 2. ATTACHMENT ROOT DETECTION TASK ====>")
        mounting_point_task = MountingPointDetectionTask(nb_runs=5, keyword=self.keyword)

        chains = self.abstracted_robot.get_kinematic_chains()

        run_results = self.run_task(mounting_point_task, chains, batch_size=5, verbose=True)
        #run_results = {'base_imu_link': 'base_link', 'head_front_camera_color_eye_frame': 'head_2_link', 'base_antenna_right_link': 'base_link', 'base_antenna_left_link': 'base_link', 'base_rear_laser_link': 'base_link', 'eye_left_link': 'sellion_link', 'virtual_base_laser_link': 'base_link', 'eye_right_link': 'sellion_link', 'base_front_laser_link': 'base_link'}
        
        print(f"\033[34mResults for {self.keyword} mounting point detection task:\033[0m")
        print(run_results)

        self.abstracted_robot.add_attachement_points(run_results)

    def _run_link_classification_task(self):
        print(f"<==== 3. LINK CLASSIFICATION TASK ====>")
        classification_task = ComponentLinkClassificationTask(nb_runs=3, keyword=self.keyword)

        chains = self.abstracted_robot.get_kinematic_chains()

        run_results = self.run_classification_task(classification_task, chains, batch_size=5, verbose=True)
        #run_results = {'eye_left_link': 'VisualSensor', 'base_front_laser_link': 'RangingSensor', 'base_imu_link': 'IMU', 'eye_right_link': 'VisualSensor', 'base_rear_laser_link': 'RangingSensor', 'head_front_camera_color_eye_frame': 'MonocularCamera', 'virtual_base_laser_link': 'RangingSensor', 'base_antenna_left_link': 'Sensor', 'base_antenna_right_link': 'Sensor'}

        print(f"\033[34mResults for {self.keyword} link classification task:\033[0m")
        print(run_results)

        self.abstracted_robot.add_components_types(run_results)

    def _run_link_grouping_task(self):
        print(f"<==== 4. LINK GROUPING TASK ====>")
        grouping_task = ComponentLinkGroupingTask(nb_runs=5, keyword=self.keyword)

        components = self.abstracted_robot.get_components()

        run_results = self.run_task(grouping_task, components, batch_size=20, verbose=True)

        print(f"\033[34mResults for {self.keyword} link grouping task:\033[0m")
        print(run_results)
