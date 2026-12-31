from glob import glob

from setuptools import find_packages, setup

name = 'a1_visualization'
setup(
    name=name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={name: ['mission_board/*', 'viewer/*']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=False,
    maintainer='sewonkim',
    maintainer_email='prepared7913@gmail.com',
    description='Standalone A1 RViz and Viser dashboards',
    license='Apache-2.0',
)
