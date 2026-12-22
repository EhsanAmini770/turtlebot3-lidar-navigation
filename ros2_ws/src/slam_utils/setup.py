from setuptools import setup


package_name = 'slam_utils'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'ament_index_python'],
    zip_safe=True,
    maintainer='Robot Navigation team',
    maintainer_email='robot-navigation@example.org',
    description='Shared utilities for SLAM/navigation packages (logging, config helpers).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={},
)
