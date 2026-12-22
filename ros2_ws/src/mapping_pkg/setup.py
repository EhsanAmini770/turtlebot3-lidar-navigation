import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mapping_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        # Install config files
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.json') + glob('config/*.py')),
        # Install rviz files
        (os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'slam_utils'],
    zip_safe=True,
    maintainer='Robot Navigation team',
    maintainer_email='robot-navigation@example.org',
    description='FastSLAM implementation for TurtleBot3 mapping',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'grid_fastslam = mapping_pkg.grid_fast_slam_node:main',
            'delta_publisher = mapping_pkg.delta_publisher:main',
            'map_dump = mapping_pkg.map_dump:main',
        ],
    },
)
