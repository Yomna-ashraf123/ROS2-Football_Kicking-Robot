from setuptools import find_packages, setup

package_name = 'football_robot_controller'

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
    maintainer='maria-magdy',
    maintainer_email='mariamagdy.f@gmail.com',
    description='Football robot movement controller',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
    'kick_demo = football_robot_controller.kick_demo:main',
    'ik_controller = football_robot_controller.ik_controller:main',
    'foot_trajectory = football_robot_controller.foot_trajectory:main',
    'legs_motion = football_robot_controller.legs_motion:main',
    'football_motion = football_robot_controller.football_motion:main',
        ],
    },
)
