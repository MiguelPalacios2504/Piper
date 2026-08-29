from setuptools import find_packages, setup
import os

package_name = 'piper_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), ['launch/piper_teleop_cartesian.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mi',
    maintainer_email='a20203884@pucp.edu.pe',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'teleop_piper_cartesian = piper_teleop.teleop_piper_cartesian:main',
        'teleop_piper_joints = piper_teleop.teleop_piper_joints:main',
        'joy_to_point = piper_teleop.joy_to_point:main',
        'piper_gamepad_teleop = piper_teleop.piper_gamepad_teleop:main',
        'piper_teleop_final = piper_teleop.piper_teleop_final:main',
        'gamepad_publisher = piper_teleop.gamepad_publisher:main',
    ],
},
)
