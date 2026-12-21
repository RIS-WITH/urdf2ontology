from urdf2ontology_V2.UrdfTree import URDFTree
from ontopy import OntologyManipulator

from urdf2ontology_V2.pipelines.PipelineBase import PipelineBase
from urdf2ontology_V2.tasks.ComponentLinkIdentificationTask import ComponentLinkIdentificationTask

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

    def _run_identification_task(self, links):
        print(f"<==== 1. IDENTIFICATION TASK ====>")

        identification_task = ComponentLinkIdentificationTask(nb_runs=5, keyword=self.keyword)
        run_results = self.run_task(identification_task, links, batch_size=20, verbose=True)
        #run_results = ['eye_left_link', 'base_front_laser_link', 'base_imu_link', 'eye_right_link', 'base_rear_laser_link', 'head_front_camera_color_eye_frame', 'virtual_base_laser_link', 'base_antenna_left_link', 'base_antenna_right_link']

        print(f"\033[34mResults for {self.keyword} identification task:\033[0m")
        print(run_results)

        self.abstracted_robot.add_components(run_results)
