from glob import glob
import os
from pathlib import Path

from setuptools import find_packages, setup

package_name = 'namuhx_a1_gazebo'


def files_in(pattern):
    """Return only regular files, since data_files cannot copy folders."""
    return [f for f in glob(pattern) if os.path.isfile(f)]


def small_house_files():
    """Share the portable archive's allowlist with the ROS installer."""
    data = []
    resources = {}
    entries = Path('small_house/deploy/source-files.txt').read_text().splitlines()
    for name in entries:
        name = name.strip()
        if not name:
            continue
        path = Path(name)
        if path.parts[0] == package_name:
            if path.suffix != '.py' or name.endswith('.launch.py'):
                data.append(path.relative_to(package_name).as_posix())
        elif path.parts[0] == 'small_house':
            destination = str(Path('share') / package_name / path.parent)
            resources.setdefault(destination, []).append(name)
    return data, sorted(resources.items())


def track_files():
    """Install the track generators, source definitions and generated assets together."""
    groups = {}
    for pattern in ('*.py', '*/track.yaml', '*/worlds/*', '*/maps/*', '*/paths/*'):
        for name in sorted(files_in('tracks/' + pattern)):
            destination = str(Path('share') / package_name / Path(name).parent)
            groups.setdefault(destination, []).append(name)
    return sorted(groups.items())


package_files, support_files = small_house_files()

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: package_files},
    data_files=[
        *support_files,
        *track_files(),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), files_in('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='sewonkim',
    maintainer_email='prepared7913@gmail.com',
    description='Gazebo simulation environment for the Namuh X A1 robot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            f'gz_spawner = {package_name}.gz_spawner:main',
            f'actor_collision = {package_name}.actor_collision:main',
            f'train = {package_name}.train:main',
            f'test = {package_name}.test:main',
            f'nav2 = {package_name}.nav2:main',
            f'debug = {package_name}.debug:main',
        ],
    },
)
