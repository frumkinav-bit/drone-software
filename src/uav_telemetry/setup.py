from setuptools import find_packages, setup

package_name = 'uav_telemetry'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vasilisa Frumkina',
    maintainer_email='frumkinav-bit@users.noreply.github.com',
    description='Сбор и запись телеметрии БПЛА',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'telemetry_node = uav_telemetry.telemetry_node:main',
            'telemetry_logger = uav_telemetry.telemetry_logger:main',
            'diagnostics_node = uav_telemetry.diagnostics_node:main',
            'check_telemetry_log = uav_telemetry.telemetry_log_check:main',
            'mission_monitor = uav_telemetry.mission_monitor:main',
            'event_logger = uav_telemetry.event_logger:main',
            'check_mission_log = uav_telemetry.mission_log_tools:check_main',
            'export_pose_enu = uav_telemetry.mission_log_tools:export_main',
        ],
    },
)
