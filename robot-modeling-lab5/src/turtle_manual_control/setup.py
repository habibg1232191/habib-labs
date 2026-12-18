from setuptools import find_packages, setup

package_name = 'turtle_manual_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/lab5.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='Manual Tkinter control of a turtlesim turtle.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    package_data={'turtle_manual_control': ['scripts/*.py']},
    entry_points={
        'console_scripts': [
            'manual_controller = turtle_manual_control.scripts.manual_controller:main',
        ],
    },
)
