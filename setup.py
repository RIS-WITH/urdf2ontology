from setuptools import find_packages, setup

package_name = 'urdf2ontology'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LAAS-CNRS',
    maintainer_email='firstname.surname@gmail.com',
    description='TODO: Package description',
    license='BSD-2-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'test_script = urdf2ontology.main:main',
            'ollama_node = urdf2ontology.ollama_node:main',
            'urdf2ontology = urdf2ontology_V2.nodes.urdf2ontology:main'
        ],
    },
)
