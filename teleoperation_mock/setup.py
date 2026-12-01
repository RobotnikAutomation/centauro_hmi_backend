from glob import glob

from setuptools import setup


package_name = 'teleoperation_mock'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/media.yaml', 'config/arm.yaml', 'config/base.yaml',
            'config/placeholders.yaml', 'config/description.yaml',
        ]),
        ('share/' + package_name + '/launch', [
            'launch/mock.launch.py', 'launch/mock_visualization.launch.py',
        ]),
        ('share/' + package_name + '/urdf', ['urdf/arm.urdf']),
        ('share/' + package_name + '/rviz', ['rviz/arm.rviz']),
        ('share/' + package_name + '/meshes', glob('meshes/*.stl')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'media_replay = teleoperation_mock.media_replay:main',
            'arm = teleoperation_mock.arm:main',
            'base = teleoperation_mock.base:main',
            'placeholders = teleoperation_mock.placeholders:main',
            'description = teleoperation_mock.description:main',
        ],
    },
)
