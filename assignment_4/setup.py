from setuptools import find_packages, setup

package_name = 'assignment_4'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/move_robot.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='estark',
    maintainer_email='elliot_stark@student.uml.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_navigation = assignment_4.navigate:main',
            'one_id = assignment_4.one_id:main',
            'simple_abot_interface = simple_abot_interface.simple_abot_interface:main',
        ],
    },
)
