from setuptools import setup

setup(
    name='twolink_servo',
    version='0.1.0',
    packages=['twolink_servo'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/twolink_servo']),
        ('share/twolink_servo', ['package.xml']),
        ('share/twolink_servo/launch', ['launch/demo.launch.py']),
    ],
    entry_points={'console_scripts': [
        'controller = twolink_servo.controller:main',
        'virtual_robot = twolink_servo.virtual_robot:main',
    ]},
)
