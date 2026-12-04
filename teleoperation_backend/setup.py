from setuptools import setup

package_name = 'teleoperation_backend'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.robots'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/backend.yaml']),
        ('share/' + package_name + '/launch', [
            'launch/teleoperation_backend.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'teleoperation_backend = teleoperation_backend.teleoperation_backend:main',
            'wait_for_teleoperation = teleoperation_backend.wait_for_teleoperation:main',
        ],
    },
)
