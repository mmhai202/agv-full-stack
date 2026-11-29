from setuptools import find_packages, setup


package_name = 'agv_control'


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
    description='Teleoperation and MPC path tracking nodes for the AGV.',
    license='Apache License 2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'keyboard_teleop = agv_control.keyboard_teleop:main',
            'mpc_path_follower = agv_control.mpc_path_follower:main',
        ],
    },
)
