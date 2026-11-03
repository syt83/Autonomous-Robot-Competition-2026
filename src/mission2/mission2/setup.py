from glob import glob

from setuptools import setup

package_name = 'mission2'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='syt83',
    maintainer_email='syt83@users.noreply.github.com',
    description='임무 2 경기 노드, 판단 로직, 설정, 시뮬레이션',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission2_node = mission2.node:main',
            'mission2_starter = mission2.starter:main',
        ],
    },
)
