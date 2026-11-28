from glob import glob
from setuptools import find_packages, setup

package_name = 'rov_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/scenarios', glob('scenarios/*.scn')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.parm')),
        ('share/' + package_name + '/data/meshes', glob('data/meshes/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='divy',
    maintainer_email='divyeshsaraff@gmail.com',
    description='Catfish v1.2 ROV: Stonefish physics sim bridged to ArduSub SITL, ROS 2 high-level teleop only.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ardusub_bridge_node = rov_sim.ardusub_bridge_node:main',
            'teleop_relay_node = rov_sim.teleop_relay_node:main',
            'cli_teleop = rov_sim.cli_teleop:main',
        ],
    },
)
