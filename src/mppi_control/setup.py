from glob import glob

from setuptools import find_packages, setup

package_name = 'mppi_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wontothree',
    maintainer_email='prepared7913@gmail.com',
    description='Sampling-based MPC (MPPI, SVG-MPPI, DIAL-MPC) for path following',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'mppi_node = mppi_control.node:main',
        'buttons = mppi_control.buttons:main',
    ]},
)
