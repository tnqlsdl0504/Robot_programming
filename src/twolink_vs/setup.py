from setuptools import find_packages, setup

package_name = 'twolink_vs'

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
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Two-link robot ArUco visual servoing package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vs_aruco = twolink_vs.vs_aruco_node:main',
            'vs_controller = twolink_vs.vs_controller_node:main',
        ],
    },
)
