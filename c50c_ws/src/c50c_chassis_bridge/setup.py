from setuptools import setup

package_name = 'c50c_chassis_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/bridge.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='NX operator',
    maintainer_email='operator@example.invalid',
    description='ROS 2 /cmd_vel to C50C v1.2 USART3 serial bridge with safety feedback',
    license='Proprietary',
    entry_points={
        'console_scripts': ['c50c_bridge = c50c_chassis_bridge.bridge_node:main'],
    },
)
