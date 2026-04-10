from setuptools import find_packages, setup

package_name = 'pump_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/sfa_pump.launch.py',
            'launch/sr_pump.launch.py',
            'launch/sys_running.launch.py',
            'launch/all_pumps.launch.py',
        ]),
    ],
    install_requires=['setuptools', 'numpy', 'matplotlib'],
    zip_safe=True,
    maintainer='joseph',
    maintainer_email='joseph@todo.todo',
    description='Pump control node for ESP32 motor via micro-ROS',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'characterisation = pump_control.characterisation:main',
            'sfa_pump = pump_control.sfa_pump:main',
            'sr_pump = pump_control.sr_pump:main',
            'sr_gui = pump_control.sr_gui:main',
            'characterisation_plots = pump_control.characterisation_plots:main',
            'pv_model = pump_control.pv_model:main',
            'plot_pv_model = pump_control.plot_pv_model:main',
            'force_estimator = pump_control.force_estimator:main',
            'sfa_gui = pump_control.sfa_gui:main',
            'running = pump_control.running:main',
            'running_gui = pump_control.running_gui:main',
            'tmcm6214_motor_sinusoidal = pump_control.tmcm6214_motor_sinusoidal:main',
            'tmcm6214_homing_modes = pump_control.tmcm6214_homing_modes:main',
            'sr_inflation = pump_control.sr_inflation:main',
            'stabilisation_plots = pump_control.stabilisation_plots:main',
        ],
    },
)
