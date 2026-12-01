from setuptools import setup


package_name = 'teleoperation_websocket'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/websocket.yaml', 'config/camera_webrtc.yaml']),
        ('share/' + package_name + '/launch', ['launch/websocket.launch.py']),
    ],
    install_requires=['setuptools', 'websockets>=9.1,<11', 'teleoperation_hmi_backend'],
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hmi_websocket = teleoperation_websocket.node:main',
        ],
    },
)
