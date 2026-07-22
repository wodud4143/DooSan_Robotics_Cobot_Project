from setuptools import find_packages, setup

package_name = 'rokey'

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
    maintainer='kimdooyong',
    maintainer_email='kimdooyong@todo.todo',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'simple_move = rokey.move:main',
            'plate_monitor = rokey.plate_monitor:main',
            'F_3_drl_sun_gear = rokey.F_3_drl_sun_gear:main',
            'plate_monitor_v2 = rokey.plate_monitor_v2:main',
            'plate_monitor_v3 = rokey.plate_monitor_v3:main',
            'plate_balance_controller = rokey.plate_balance_controller:main',
            'plate_move = rokey.plate_move:main',
            'control_GUI = rokey.control_GUI:main',
            'plate_pose_gui = rokey.plate_pose_invariant_gui:main',
        ],
    },
)
