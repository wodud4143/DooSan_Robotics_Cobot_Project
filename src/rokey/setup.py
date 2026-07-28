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
    maintainer='rokey',
    maintainer_email='rokey@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'F_3_drl_sun_gear = rokey.F_3_drl_sun_gear:main',
            'plate_monitor = rokey.plate_monitor:main',
            'plate_monitor_v2 = rokey.plate_monitor_v2:main',
            'plate_balance_single_fixed = rokey.plate_balance_single_fixed:main',
            'ball_balancer_gui = rokey.ball_balancer_gui:main',
            'ball_balance_node = rokey.ball_balance_node:main',
            'plate_outline = rokey.plate_outline:main',
            'web_ui = rokey.web_ui:main',
            'coffee_system = rokey.coffee_system:main',
            'coffee_system_single_tilt_v2 = rokey.coffee_system_single_tilt_v2:main',
            'button = rokey.button:main',
            'test_grinder = rokey.test_grinder:main',
            'outline = rokey.outline:main',

        ],
    },
)
