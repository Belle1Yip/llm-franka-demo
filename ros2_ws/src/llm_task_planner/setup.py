from setuptools import find_packages, setup

package_name = 'llm_task_planner'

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
    maintainer='Project Contributor',
    maintainer_email='maintainer@example.com',
    description='ROS2 task planner for the language-driven Franka grasping case.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'task_planner_node = llm_task_planner.task_planner_node:main',
        ],
    },
)
