from setuptools import find_packages, setup


package_name = 'agv_planning'


setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            [f'resource/{package_name}'],
        ),
        (f'share/{package_name}', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hai',
    maintainer_email='hai372002@gmail.com',
    description='Global and local A* path planning for the AGV.',
    license='Apache License 2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'astar_planner = agv_planning.astar_planner:main',
            'local_path_planner = agv_planning.local_path_planner:main',
        ],
    },
)
