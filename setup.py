from glob import glob

from setuptools import find_packages, setup

package_name = 'treasure_hunter'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/example_hunts', glob('config/example_hunts/*.yaml')),
        ('share/' + package_name + '/pddl', glob('pddl/*.pddl')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Richard Albert K M',
    maintainer_email='141661132+albertrichard080@users.noreply.github.com',
    description='Treasure hunt planned with PlanSys2 (Experimental Robotics Lab, assignment 2)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hunt_actions = treasure_hunter.hunt_actions:main',
            'mission_controller = treasure_hunter.mission_controller:main',
        ],
    },
)
