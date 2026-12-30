
from setuptools import find_packages, setup

package_name = 'smart_wheelchair'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Arifa Lutfiah',
    maintainer_email='arifa.123430107@student.itera.ac.id',
    description='Smart Wheelchair Simulation using ROS 2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheelchair_controller = smart_wheelchair.wheelchair_controller:main',
            'wheelchair_simulator = smart_wheelchair.wheelchair_simulator:main',
        ],
    },
)
