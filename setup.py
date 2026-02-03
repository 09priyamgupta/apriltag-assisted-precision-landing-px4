from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'apriltag_precision_landing'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='priyam22',
    maintainer_email='u1999097@campus.udg.edu',
    description='AprilTag-based precision landing for PX4 using vision feedback',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'landing_node = apriltag_precision_landing.landing_node:main',
            'offboard_experiment_manager = apriltag_precision_landing.offboard_experiment_manager:main',
            'apriltag_relative_pose = apriltag_precision_landing.apriltag_relative_pose:main',
            'tf_state_logger = apriltag_precision_landing.tf_state_logger:main',
            'tag_rviz_markers = apriltag_precision_landing.tag_rviz_markers:main',
        ],
    },
)
