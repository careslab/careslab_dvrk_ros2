from glob import glob

from setuptools import setup

package_name = 'dvrk_autocamera'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    py_modules=[
        '__common_imports__',
        'arm',
        'autocamera_algorithm',
        'autocamera_control_node',
        'camera_info_publisher',
        'urdf_kdl_utils',
    ],
    package_dir={'': 'scripts'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/model', glob('model/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Abhilash',
    maintainer_email='apandya@wayne.edu',
    description='ROS 2 dVRK autocamera package',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'autocamera_control_node = autocamera_control_node:main',
            'camera_info_pub = camera_info_publisher:main',
        ],
    },
)
