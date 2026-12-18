from setuptools import find_packages, setup

package_name = 'turtle_auto_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/lab6.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='Autonomous drawing of a house outline in turtlesim.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'auto_controller = turtle_auto_control.scripts.auto_controller:main',
        ],
    },
)
