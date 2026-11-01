from glob import glob

from setuptools import setup

package_name = 'cube_perception'

setup(
    name=package_name,
    version='0.0.1',
    # cube_detector는 ROS에 의존하지 않는 검출 코어, cube_perception은 ROS 노드다.
    packages=['cube_detector', 'cube_perception'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='syt83',
    maintainer_email='youngtak34@gmail.com',
    description='빨간 큐브 인지 노드',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cube_node = cube_perception.cube_node:main',
            'approach_node = cube_perception.approach_node:main',
            'mission2_node = cube_perception.mission2_node:main',
            'mission2_bt_experiment_node = cube_perception.mission2_bt_experiment_node:main',
            'gripper_node = cube_perception.gripper_node:main',
        ],
    },
)
