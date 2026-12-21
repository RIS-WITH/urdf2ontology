import xml.etree.ElementTree as ET
from xml.dom import minidom
from typing import Dict, List, Optional, Set, Any

class URDFLink:
    def __init__(self, name: str):
        self.name = name
        self.parent: Optional['URDFLink'] = None
        self.children: List['URDFLink'] = []
        self.joint_to_parent_type: Optional[str] = None
        self.joint_name: Optional[str] = None

    def add_child(self, child: 'URDFLink'):
        """Add a child link to this link"""
        child.parent = self
        self.children.append(child)

    def __str__(self):
        return self.name

    def __repr__(self):
        return self.name

    def detailed_repr(self):
        return f"Link(name='{self.name}', parent='{self.parent.name if self.parent else None}', " \
                f"children={[c.name for c in self.children]}, joint='{self.joint_name}', " \
                f"joint_type='{self.joint_to_parent_type}'"

class URDFTree:
    def __init__(self, name:str ,  urdf_path: str):
        self.robot_name = name
        self.urdf_path = urdf_path
        self.links: Dict[str, URDFLink] = {}
        self.root: Optional[URDFLink] = None
        self.leaf_links: List[URDFLink] = []
        #self.sensor_links: List[URDFLink] = []
        #self.actuator_links: List[URDFLink] = []
        #self.end_effector_links: List[URDFLink] = []
        #self.body_part_links: List[URDFLink] = []
        self._parse_urdf()

    def get_link(self, name: str) -> Optional[URDFLink]:
        """Get a link by name"""
        return self.links.get(name)
        
    def get_all_links(self) -> List[URDFLink]:
        """Get all links in the tree"""
        return list(self.links.values())
        
    def get_root(self) -> Optional[URDFLink]:
        """Get the root link"""
        return self.root
        
    def get_leaf_links(self) -> List[URDFLink]:
        """Get all leaf links"""
        return self.leaf_links

    def get_chain_from_leaf(self, leaf_name: str, include_joints: bool = True) -> List[str]:
        """Get the kinematic chain from the root to a given leaf link"""
        chain = []
        current_link = self.get_link(leaf_name)
        while current_link:
            chain.append(current_link.name)
            if include_joints and current_link.joint_name and current_link.joint_to_parent_type:
                chain.append(current_link.joint_name + ":" + current_link.joint_to_parent_type)
            current_link = current_link.parent
        return list(reversed(chain))  # Reverse to get from root to leaf

    def _parse_urdf(self):
        """Parse the URDF file and build the tree structure"""
        tree = ET.parse(self.urdf_path)
        root_element = tree.getroot()
        
        # Parse all links first
        for link_element in root_element.findall('link'):
            link_name = link_element.get('name')
            if link_name:
                link = URDFLink(link_name)
                self.links[link_name] = link
        
        # Parse all joints and build connections
        for joint_element in root_element.findall('joint'):
            joint_name = joint_element.get('name')
            joint_type = joint_element.get('type')
            
            # Get parent and child links
            parent_link = joint_element.find('parent')
            child_link = joint_element.find('child')
            
            if parent_link is not None and child_link is not None:
                parent_name = parent_link.get('link')
                child_name = child_link.get('link')
                
                if parent_name in self.links and child_name in self.links:
                    parent = self.links[parent_name]
                    child = self.links[child_name]
                    
                    # Set joint info on child link
                    child.joint_name = joint_name
                    child.joint_to_parent_type = joint_type
                    
                    # Build tree structure (parent adds child)
                    parent.add_child(child)
                
        # Find root and leaf nodes
        self._find_root_and_leaves()

    def _find_root_and_leaves(self):
        """Identify root and leaf links in the tree"""
        all_parents = set()
        all_children = set()
        
        # Collect all parent-child relationships
        for link in self.links.values():
            if link.parent:
                all_parents.add(link.parent.name)
            for child in link.children:
                all_children.add(child.name)
        
        # Root links have no parent (are in all_links but not in all_children)
        root_names = set(self.links.keys()) - all_children
        if root_names:
            self.root = self.links[list(root_names)[0]]  # Pick first root
            
        # Leaf links have no children (are in all_links but not in all_parents)
        self.leaf_links = [link for link in self.links.values() if not link.children]

    def __repr__(self):
        return f"URDFTree(robot_name='{self.robot_name}', root='{self.root.name if self.root else None}', " \
               f"total_links={len(self.links)}, total_leaf_links={len(self.leaf_links)})"