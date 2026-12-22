from urdf2ontology_V2.UrdfTree import URDFTree
from urdf2ontology_V2.pipelines.TreePipeline import TreePipeline

from ontopy import OntologyManipulator

def convertUrdf2Ontology(robot: URDFTree, ontology_handler: OntologyManipulator, paths=None, load_until=None):
    print(f"\033[34m================ Analyzing robot: {robot.robot_name} ================\033[0m")
    print(f"Robot details: {robot}")
    print(f"Total links: {len(robot.links)}")
    
    print(f"\n================ [SENSOR PASS] ================")
    print(f"Leaf links: {[link.name for link in robot.leaf_links]}")
    sensor_pipeline = TreePipeline(urdf_tree=robot, ontology_handler=ontology_handler, keyword="sensor", paths=paths)
    sensor_pipeline.run(verbose=True, load_until=load_until)

    print("")