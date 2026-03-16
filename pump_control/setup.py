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
            'pump = pump_control.pump:main',
            'characterisation_plots = pump_control.characterisation_plots:main',
            'pv_model = pump_control.pv_model:main',
            'force_estimator = pump_control.force_estimator:main',
            'gui = pump_control.gui:main',
        ],
    },
)
