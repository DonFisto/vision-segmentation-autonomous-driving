from setuptools import find_packages, setup

package_name = 'local_trajectory_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='danielmartinez',
    maintainer_email='daniel.mcvg@gmail.com',
    description='Graph-based local trajectory planning for autonomous driving',
    license='MIT',
    entry_points={
        'console_scripts': [
            'local_trajectory_planner_node = local_trajectory_planner.local_trajectory_planner_node:main',
        ],
    },
)
