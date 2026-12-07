from glob import glob

from setuptools import setup

package_name = 'dvrk_assistant_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    py_modules=['bridge_node_py'],
    package_dir={'': 'scripts'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/scripts', glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maysara',
    maintainer_email='maysara@todo.todo',
    description='dVRK assistant bridge package',
    license='TODO',
    entry_points={
        'console_scripts': [
            'bridge = bridge_node_py:main',
        ],
    },
)
