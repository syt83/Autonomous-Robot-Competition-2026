from glob import glob

from setuptools import setup

package_name = 'mission1'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='syt83',
    maintainer_email='syt83@users.noreply.github.com',
    description='임무 1 격자 주행과 시뮬레이션',
    license='TODO',
    tests_require=['pytest'],
)
