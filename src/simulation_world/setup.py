import os

from setuptools import find_packages, setup

package_name = 'simulation_world'


def tree(folder):
    """Install a folder and all its sub-folders under share/."""
    return [(os.path.join('share', package_name, root), [os.path.join(root, f) for f in files])
            for root, _, files in os.walk(folder) if files]


setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + tree('data') + tree('worlds') + tree('launch') + tree('rviz'),
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},          # tells colcon to run the tests with pytest
    zip_safe=False,
    maintainer='Aadit',
    maintainer_email='user@example.com',
    description='See package.xml',
    license='MIT',
    entry_points={'console_scripts': ['environment_node = simulation_world.environment_node:main']},
)
