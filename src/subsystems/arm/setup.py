import os

from setuptools import find_packages, setup

package_name = 'arm'
packages = find_packages(where='src', exclude=['test'])
package_dir = {
    package: os.path.join('src', *package.split('.')) for package in packages
}

setup(
    name=package_name,
    version='0.0.0',
    packages=packages,
    package_dir=package_dir,
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['launch/' + package_name + '_launch.xml',
                                   'launch/pdo_sweep_launch.xml']),
        ('share/' + package_name + '/config', ['config/gravity_model.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='Arm control nodes for the SPEX rover.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_camera_node = arm_camera.arm_camera_node:main',
            'arm_teleop_node = arm_teleop.arm_teleop_node:main',
            'arm_typing_node = arm_typing.arm_typing_node:main',
            'arm_route_planner_node = '
            'arm_route_planner.arm_route_planner_node:main',
            'arm_safety_limits_node = '
            'arm_safety_limits.arm_safety_limits_node:main',
            'arm_action_driver_node = '
            'arm_action_driver.arm_action_driver_node:main',
            'arm_master_node = arm_master.arm_master_node:main',
            'arm_end_effector_node = '
            'arm_end_effector.arm_end_effector_node:main',
            'arm_hardware_node = arm_hardware.arm_hardware_node:main',
            'pdo_sweep_node = arm_hardware.pdo_sweep_node:main',
            'arm_simulated_teensy_node = '
            'arm_hardware.arm_simulated_teensy_node:main',
            'arm_sniffer_node = arm_sniffer.arm_sniffer_node:main',
            'arm_cobot_node = arm_cobot.arm_cobot_node:main',
            'arm_calibration_node = '
            'arm_calibration.arm_calibration_node:main',
        ],
    },
)
