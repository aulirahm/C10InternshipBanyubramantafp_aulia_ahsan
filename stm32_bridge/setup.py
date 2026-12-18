from setuptools import find_packages, setup

package_name = 'stm32_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/bridge.launch.py', 'launch/teleop.launch.py']),
        ('share/' + package_name + '/config', ['config/teleop.yaml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='Nama Anda',
    maintainer_email='nama@example.com',
    description='Jembatan serial STM32 ke ROS2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = stm32_bridge.bridge_node:main',
            'joystick_teleop = stm32_bridge.joystick_teleop:main',
            'joy_probe = stm32_bridge.joy_probe:main',
        ],
    },
)
