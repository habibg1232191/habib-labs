from glob import glob

from setuptools import find_packages, setup

package_name = 'waterstrider_pid_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'pid_node = waterstrider_pid_control.pid_node:main',
        'hexagon_node = waterstrider_pid_control.hexagon_node:main',
        'plot_results = waterstrider_pid_control.plot_results:main',
    ]},
)
