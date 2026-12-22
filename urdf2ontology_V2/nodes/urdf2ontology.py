import rclpy
from urdf2ontology_V2.UrdfTree import URDFTree
from urdf2ontology_V2.pipelines.ConversionPipeline import convertUrdf2Ontology

import os

from ontopy import OntologyManipulator

project_root = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", ".."))
paths = {
    "evaluation": os.path.join(project_root, "new_evaluation"),
    "ontology": os.path.join(project_root, "ontology"),
    "urdf": os.path.join(project_root, "urdf_models")
}

# Set to identification, attachment_root, classification, or grouping to reuse
# that checkpoint and all earlier stages. None reruns and saves every stage.
load_until = None

def loadOntology(ontology_files):
    ontology_handler = OntologyManipulator()

    for f in ontology_files:
        path = paths["ontology"] + "/" + f
        print(f"Loading ontology file: {path}")
        ontology_handler.actions.fadd(path)
    ontology_handler.close()
    print("")

    return ontology_handler

def loadRobots(robots_names):
    robots = []
    for robot_name in robots_names:
        print(f"\033[32mLoading robot: {robot_name}\033[0m")
        robot_path = paths["urdf"] + "/" + robot_name + ".urdf"
        if os.path.exists(robot_path):
            robots.append(URDFTree(robot_name, robot_path))
            print(f"\033[32m-> Successfully loaded robot: {robot_name}\033[0m")
            print(f"{robots[-1]}")
        else:
            print(f"\033[31m-> Error: URDF file for robot '{robot_name}' not found at path: {robot_path}")

    print(f"\nLoaded {len(robots)} robots.\n")
    return robots

def main():
    rclpy.init()
    try:
        ontology_handler = loadOntology(["component_ontology.owl"])
        robots = loadRobots(["pr2_standard"])

        for robot in robots:
            convertUrdf2Ontology(robot, ontology_handler, paths=paths, load_until=load_until)
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()