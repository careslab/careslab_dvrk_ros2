from glob import glob

from setuptools import find_packages, setup

package_name = 'dvrk_cares_rqt_plugin'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    py_modules=['mainuiRun'],
    package_dir={'': 'scripts'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'plugin.xml']),
        ('share/' + package_name + '/resource', ['resource/MyPlugin.ui']),
        ('share/' + package_name + '/scripts', glob('scripts/*.py')),
        ('share/' + package_name + '/src', glob('src/*.py')),
    ],
    install_requires=['setuptools'],
    entry_points={
        'console_scripts': [
            'mainui = mainuiRun:main',
        ],
    },
    zip_safe=False,
    maintainer='maysara',
    maintainer_email='maysara@todo.todo',
    description='CARES Lab rqt plugin for dVRK assistant controls',
    license='TODO',
    tests_require=['pytest'],
)
